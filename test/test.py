"""Tiny Tapeout CI test.

Loads each bundled example over the real host SPI port, runs it, records the
protocol pins, and checks the result with the independent protocol decoders.
The same test runs on the RTL and on the hardened gate-level netlist.
"""

from __future__ import annotations

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from wirespec import compiler, monitor  # noqa: E402
from wirespec.decoders import (  # noqa: E402
    Waveform,
    decode_i2c,
    decode_spi,
    decode_uart,
)
from wirespec.model import Machine  # noqa: E402

CLK_NS = 20  # 50 MHz

CTRL = 0x6
RD_STATUS = 0x8 << 20
SET_IMEM = 0x1 << 20
SET_RULE = 0x3 << 20

EXAMPLES = ROOT / "examples"
CASES = ["uart_tx.ws", "spi_mode0.ws", "i2c_start_stop.ws", "i2c_glitch.ws"]


def idle_external(comp) -> int:
    ext = 0
    for pin in comp.pins:
        if pin.mode in ("in", "io"):
            ext |= (pin.idle & 1) << pin.index
    return ext


def rule_words(comp):
    packed = monitor.pack_rules(comp.rules)
    out = []
    for i in range(0, len(packed), 4):
        out.extend(reversed(packed[i:i + 4]))
    return out


def build_commands(comp):
    words = list(comp.program.words)
    rules = rule_words(comp)
    cmds = [
        CTRL << 20 | 0x2 | 0x4 | 0x8,       # reset core, monitor and trace
        SET_IMEM | (len(words) << 7),
        *[w & 0xFFFFFF for w in words],
        SET_RULE | (len(rules) << 5),
        *[w & 0xFFFFFF for w in rules],
    ]
    return cmds


def pin_index(comp, name: str) -> int:
    for pin in comp.pins:
        if pin.name == name:
            return pin.index
    raise KeyError(name)


async def drive(dut, *, sclk=0, mosi=0, cs_n=1):
    dut.ui_in.value = (cs_n << 2) | (mosi << 1) | sclk


async def spi_xfer(dut, cmd: int) -> int:
    """One 48-bit mode-0 transaction: 24 command bits, then 24 response bits."""
    await drive(dut, cs_n=0)
    await ClockCycles(dut.clk, 4)

    for k in range(23, -1, -1):
        bit = (cmd >> k) & 1
        await drive(dut, sclk=1, mosi=bit, cs_n=0)
        await ClockCycles(dut.clk, 4)
        await drive(dut, sclk=0, mosi=bit, cs_n=0)
        await ClockCycles(dut.clk, 4)

    resp = 0
    for _ in range(24):
        await drive(dut, sclk=1, cs_n=0)
        await Timer(1, unit="ns")  # let combinational MISO settle
        resp = (resp << 1) | (int(dut.uo_out.value) & 1)
        await ClockCycles(dut.clk, 4)
        await drive(dut, sclk=0, cs_n=0)
        await ClockCycles(dut.clk, 4)

    await drive(dut, cs_n=1)
    await ClockCycles(dut.clk, 6)
    return resp


async def reset_dut(dut, external: int):
    dut.ena.value = 1
    dut.external.value = external
    await drive(dut, cs_n=1)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


def pin_wave(edges, index: int, idle: int) -> Waveform:
    return Waveform([(c, (pads >> index) & 1) for c, pads in edges], idle)


@cocotb.test()
async def test_protocols(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1

    for name in CASES:
        path = EXAMPLES / name
        comp = compiler.compile_file(str(path))
        ext = idle_external(comp)
        mdl = Machine(comp.program, list(comp.pins), list(comp.rules)).run(
            20000, external=ext
        )
        assert mdl.halted, f"{name}: model did not halt"

        await reset_dut(dut, ext)
        for cmd in build_commands(comp):
            await spi_xfer(dut, cmd)

        edges = []
        state = {"on": True}

        async def record():
            prev = None
            cycle = 0
            while state["on"]:
                await RisingEdge(dut.clk)
                try:
                    pads = int(dut.uio_in.value)
                except ValueError:
                    pads = None
                if pads is not None and pads != prev:
                    edges.append((cycle, pads))
                    prev = pads
                cycle += 1

        rec = cocotb.start_soon(record())
        await spi_xfer(dut, CTRL << 20 | 0x1)  # run
        await ClockCycles(dut.clk, mdl.cycles + 500)
        state["on"] = False
        await rec

        status = await spi_xfer(dut, RD_STATUS)
        fault = (status >> 16) & 0xFF
        halted = (status >> 15) & 1
        assert halted, f"{name}: core did not halt (status 0x{status:06x})"

        if name == "uart_tx.ws":
            bit = int(comp.device.params["BIT"])
            data = int(comp.device.params["DATA"])
            frames = decode_uart(pin_wave(edges, pin_index(comp, "tx"), 1), bit)
            assert frames, f"{name}: no UART frame"
            assert frames[0].byte == data, f"{name}: 0x{frames[0].byte:02x} != 0x{data:02x}"
            assert frames[0].stop_ok, f"{name}: bad stop bit"
            assert fault == 0, f"{name}: unexpected fault 0x{fault:02x}"
        elif name == "spi_mode0.ws":
            data = int(comp.device.params["DATA"])
            transfers = decode_spi(
                pin_wave(edges, pin_index(comp, "sclk"), 0),
                pin_wave(edges, pin_index(comp, "mosi"), 0),
                pin_wave(edges, pin_index(comp, "cs_n"), 1),
            )
            words = [w for t in transfers for w in t.words]
            assert data in words, f"{name}: 0x{data:02x} not in {words}"
            assert fault == 0, f"{name}: unexpected fault 0x{fault:02x}"
        elif name == "i2c_start_stop.ws":
            items = decode_i2c(
                pin_wave(edges, pin_index(comp, "sda"), 1),
                pin_wave(edges, pin_index(comp, "scl"), 1),
            )
            kinds = [i.kind for i in items]
            assert kinds == ["start", "stop"], f"{name}: {kinds}"
            assert fault == 0, f"{name}: unexpected fault 0x{fault:02x}"
        else:  # i2c_glitch.ws
            items = decode_i2c(
                pin_wave(edges, pin_index(comp, "sda"), 1),
                pin_wave(edges, pin_index(comp, "scl"), 1),
            )
            assert "start" in [i.kind for i in items], f"{name}: no START recovered"
            assert fault & 0x4, f"{name}: monitor did not flag the glitch"
