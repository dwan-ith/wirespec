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
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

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
        CTRL << 20 | 0x2 | 0x4,             # reset core and monitor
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


# ---------------------------------------------------------------- replay
# The replay record, end to end through the chip's ports.  A program that
# branches and delays on what it reads runs against stimulus the test
# drives independently; the host reads the record back over SPI, rebuilds
# every cycle, and the rebuilt output pin must match what the chip (RTL or
# gate-level netlist) actually drove, change for change.

REPLAY_PROGRAM = """
        setm 0x01
        li r3, 12
        li r5, 0x10
loop:   in r1             # stimulus on pins 4..7
        shr r1, 4
        andi r1, 7
        shl r1, 4
        addi r1, 8
        dlyr r1           # input-dependent delay
        tog1 0x01
        waitp r5, r5, 150 # pin 4 high, or time out
        tog1 0x01
        addi r3, -1
        jnz loop
        host r4
        andi r4, 0x3f
        addi r4, 1
        dlyr r4           # mailbox-dependent delay
        tog1 0x01
        halt
"""


@cocotb.test()
async def test_replay_record(dut):
    from wirespec import host, isa
    from wirespec.timetravel import Timeline

    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    prog = isa.assemble(REPLAY_PROGRAM, "replay")
    await reset_dut(dut, 0x00)
    for cmd in host.load_commands(prog.words):
        await spi_xfer(dut, cmd)
    await spi_xfer(dut, host.cmd(host.WR_DATA, 0x0123))

    state = {"on": True}
    seen = []

    async def stimulus():
        x = 0x2D
        while state["on"]:
            x = (x * 1103515245 + 12345) & 0x7FFFFFFF
            dut.external.value = (x >> 8) & 0xF0
            await ClockCycles(dut.clk, 37 + (x >> 20) % 61)

    async def watch():
        prev, cycle = None, 0
        while state["on"]:
            await RisingEdge(dut.clk)
            try:
                v = (int(dut.uio_oe.value) & 1, int(dut.uio_out.value) & 1)
            except ValueError:
                v = None
            if v is not None and v != prev:
                seen.append((cycle, *v))
                prev = v
            cycle += 1

    stim = cocotb.start_soon(stimulus())
    mon = cocotb.start_soon(watch())
    await spi_xfer(dut, host.cmd(host.CTRL, host.CTRL_RUN))
    for _ in range(200):
        st = host.parse_status(await spi_xfer(dut, host.cmd(host.RD_STATUS)))
        if st["halted"]:
            break
    state["on"] = False
    await stim
    await mon
    assert st["halted"], "core did not halt"

    info = host.parse_rec_stat(await spi_xfer(dut, host.cmd(host.RD_REC_STAT)))
    assert info["stopped"] and not info["full"], info
    words = []
    for i in range(info["count"]):
        lo = await spi_xfer(dut, host.cmd(host.RD_REC, i))
        hi = await spi_xfer(dut, host.cmd(host.RD_REC, (1 << 15) | i))
        words.append(((hi & 0xFFFF) << 16) | (lo & 0xFFFF))

    tl = Timeline.from_record(prog, words)
    assert tl.result.stopped
    rebuilt, prev = [], None
    for s in range(tl.end):
        v = (tl.at(s).oe & 1, tl.at(s).out_shadow & 1)
        if v != prev:
            rebuilt.append((s, *v))
            prev = v
    seen_after_reset = [e for e in seen if e[1]]          # from setm onwards
    assert len(rebuilt) == len(seen_after_reset) > 20, (rebuilt, seen)
    offset = seen_after_reset[0][0] - rebuilt[0][0]
    assert [(c - offset, oe, o) for c, oe, o in seen_after_reset] == rebuilt
    dut._log.info("replay: %d packets rebuilt %d cycles; %d output changes match "
                  "the chip", len(words), tl.end, len(rebuilt))


# ------------------------------------------------------- low-speed USB
# Firmware written after the hardware freeze (tools/demo_usb.py): the chip
# answers an IN token with a DATA0 packet.  The host's waveform is applied at
# the pads and the reply is decoded from them by wirespec/usb.py.

@cocotb.test()
async def test_usb_endpoint(dut):
    sys.path.insert(0, str(ROOT / "tools"))
    import demo_usb as demo
    from wirespec import host, isa, usb

    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    prog = isa.assemble(demo.firmware())
    await reset_dut(dut, usb.J)
    for cmd in host.load_commands(prog.words):
        await spi_xfer(dut, cmd)
    await spi_xfer(dut, host.cmd(host.CTRL, host.CTRL_RUN))

    bus = demo.host()
    events, pads = dict(bus["changes"]), []
    for t in range(bus["marks"]["end"]):
        await FallingEdge(dut.clk)
        if t in events:
            dut.external.value = events[t]
        await Timer(1, unit="ns")
        v = int(dut.uio_in.value) & 3
        if not pads or pads[-1][1] != v:
            pads.append((t, v))
    got, turnaround = demo.reply(pads, bus["marks"])
    assert got["pid"] == "DATA0" and got["data"] == demo.REPORT, got
    assert 2 <= turnaround <= 6.5, turnaround
    dut._log.info("usb: %s %s, CRC16 good, %.2f bit times after the token",
                  got["pid"], got["data"].hex(" "), turnaround)


# ----------------------------------------------------------------- USB mouse
#
# The full device (tools/demo_usb_mouse.py): bus reset, a control read with a
# SETUP packet, SET_ADDRESS, and a report from the new address.  The host's
# waveform comes from its run against the model; the pads must then match the
# model's edge for edge.

@cocotb.test()
async def test_usb_mouse(dut):
    sys.path.insert(0, str(ROOT / "tools"))
    import demo_usb_mouse as demo
    from wirespec import host, usb

    bus = demo.Bus()
    report = demo.first_contact(bus)

    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    await reset_dut(dut, usb.J)
    for cmd in host.load_commands(bus.program.words):
        await spi_xfer(dut, cmd)
    await spi_xfer(dut, host.cmd(host.WR_DATA, demo.MOTION))
    await spi_xfer(dut, host.cmd(host.CTRL, host.CTRL_RUN))

    events, pads = dict(bus.changes), []
    for t in range(bus.m.cycle):
        await FallingEdge(dut.clk)
        if t in events:
            dut.external.value = events[t]
        await Timer(1, unit="ns")
        v = int(dut.uio_in.value) & 3
        if not pads or pads[-1][1] != v:
            pads.append((t, v))
    # The run command reaches the core a few clocks before t = 0, so allow a
    # small constant offset in what the chip drives.
    model = bus.pads
    assert [v for _, v in pads] == [v for _, v in model], "different bus states"
    worst = max(abs(a - b) for (a, _), (b, _) in zip(pads, model))
    assert worst <= 8, worst
    sent = [p for who, p in bus.packets if who == "device"]
    dut._log.info("usb mouse: %d packets sent, %d bus changes match the model within %d cycles; report %s",
                  len(sent), len(pads), worst, report.hex(" "))


# ------------------------------------------- shifters, data memory, stream
# Both shifters run at once while the program keeps the words in data memory,
# and the record leaves the chip live on uo_out.  It holds more packets than
# the buffer, and the pins rebuilt from it must match the chip's.

STREAM_PROGRAM = """
.equ COUNT 300
        setm 0x0C
        li r1, 9
        li r5, 0x11F      # clear 32 words of data memory
        li r4, 0
clear:  stw r4, r5
        addi r5, -1
        mov r3, r5
        andi r3, 0x100
        jnz clear
        tcfg r1, 2, diff  # TX on pins 2 and 3, 9 cycles a bit
        li r2, 11
        rcfg r2, 4, 8     # RX: 8 samples of pin 4, 11 cycles apart
        li r6, COUNT
        li r5, 0x100
loop:   rx r3
        ldw r4, r5        # mix with what is stored there
        xor r3, r4
        stw r3, r5
        addi r5, 1
        andi r5, 0x1F
        ori r5, 0x100
        tx r3, 8
        addi r6, -1
        jnz loop
        tx r3, 0          # until the last bit is out
        halt
"""


@cocotb.test()
async def test_stream(dut):
    from wirespec import host, isa, replay

    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    code = isa.assemble(STREAM_PROGRAM, "stream")         # what the chip is given
    prog = isa.assemble(STREAM_PROGRAM + f"\n.space {288 - len(code.words)}\n", "stream")
    await reset_dut(dut, 0x00)
    for cmd in host.load_commands(code.words):
        await spi_xfer(dut, cmd)

    state = {"on": True}
    seen, nibbles = [], []

    async def stimulus():
        x = 0x5A
        while state["on"]:
            x = (x * 1103515245 + 12345) & 0x7FFFFFFF
            dut.external.value = (x >> 8) & 0x10
            await ClockCycles(dut.clk, 5 + (x >> 20) % 41)

    async def watch():
        prev, cycle, strobe = None, 0, 1
        while state["on"]:
            await FallingEdge(dut.clk)
            uo = int(dut.uo_out.value)
            if uo >> 2 & 1 and not strobe:
                nibbles.append(uo >> 4)
            strobe = uo >> 2 & 1
            v = (int(dut.uio_oe.value) & 0x0C, int(dut.uio_out.value) & 0x0C)
            if v != prev:
                seen.append((cycle, *v))
                prev = v
            cycle += 1

    stim = cocotb.start_soon(stimulus())
    # Stream first, without running, so the heartbeat is off the strobe pin.
    await spi_xfer(dut, host.cmd(host.CTRL, host.CTRL_STREAM))
    mon = cocotb.start_soon(watch())
    await spi_xfer(dut, host.cmd(host.CTRL, host.CTRL_STREAM | host.CTRL_RUN))
    for _ in range(200):
        st = host.parse_status(await spi_xfer(dut, host.cmd(host.RD_STATUS)))
        if st["halted"]:
            break
    await ClockCycles(dut.clk, 100)                       # the last packets
    state["on"] = False
    await stim
    await mon
    assert st["halted"] and not st["fault"], st
    info = host.parse_rec_stat(await spi_xfer(dut, host.cmd(host.RD_REC_STAT)))
    assert info["stopped"] and not info["full"] and info["count"] == 0, info

    assert len(nibbles) % 8 == 0
    packets = [int("".join(f"{n:x}" for n in nibbles[i:i + 8]), 16) for i in range(0, len(nibbles), 8)]
    assert len(packets) == 301                            # 300 words and STOP
    states = replay.replay(prog, replay.decode(packets)).states
    rebuilt, prev = [], None
    for s, m in enumerate(states):
        v = (m.oe & 0x0C, m.out_shadow & 0x0C)
        if v != prev:
            rebuilt.append((s, *v))
            prev = v
    after = [e for e in seen if e[1]]
    rebuilt = [e for e in rebuilt if e[1]]
    assert len(after) == len(rebuilt) > 500, (len(after), len(rebuilt))
    offset = after[0][0] - rebuilt[0][0]
    assert [(c - offset, oe, o) for c, oe, o in after] == rebuilt
    dut._log.info("stream: %d packets rebuilt %d cycles; %d output changes match the chip",
                  len(packets), len(states), len(rebuilt))
