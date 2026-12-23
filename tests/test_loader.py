"""The RP2350 loader, run under CPython against a fake chip.

The fake decodes the loader's pin wiggles bit by bit the way src/ws_host.v
does (command on the rising SCLK edges, response shifted out on MISO), and
answers from the reference model.  This checks the loader's SPI framing and
its use of the shared command stream; it is not a hardware test.
"""

from __future__ import annotations

import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "rp2350"))

import pytest  # noqa: E402
import wirespec_loader as wl  # noqa: E402
from wirespec import host, isa, replay  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402
from wirespec.timetravel import Timeline  # noqa: E402

BLINK = ROOT / "examples" / "asm" / "blink.s"


class FakeChip:
    def __init__(self, pins=0x00):
        self.pins = pins
        self.ui = wl.CS_N
        self.bit = 0
        self.shreg = 0
        self.resp = 0
        self.imem = [0] * host.IMEM_WORDS
        self.imem_left = 0
        self.imem_ptr = 0
        self.mailbox = 0
        self.machine = None
        self.record = []
        self.transactions = 0

    # the two calls the loader makes
    def write(self, value):
        old, self.ui = self.ui, value
        if value & wl.CS_N:
            self.bit = 0
            return
        if not (old & wl.SCLK) and value & wl.SCLK:      # rising edge
            if self.bit < 24:
                self.shreg = ((self.shreg << 1) | (1 if value & wl.MOSI else 0)) & 0xFFFFFF
                if self.bit == 23:
                    self.resp = self._command(self.shreg)
            self.bit += 1

    def read(self):
        if 24 <= self.bit < 48:
            return (self.resp >> (47 - self.bit)) & 1
        return 0

    def _command(self, word):
        self.transactions += 1
        if self.imem_left:
            self.imem[self.imem_ptr] = word
            self.imem_ptr += 1
            self.imem_left -= 1
            return 0
        op, arg = word >> 20, word & 0xFFFFF
        if op == host.SET_IMEM:
            self.imem_ptr, self.imem_left = arg & 0x7F, arg >> 7
        elif op == host.WR_DATA:
            self.mailbox = arg & 0xFFFF
        elif op == host.CTRL and arg & host.CTRL_RUN:
            n = max(i + 1 for i, w in enumerate(self.imem) if w) if any(self.imem) else 0
            prog = isa.Program(words=self.imem[:n])
            m = Machine(prog, [Pin(f"p{i}", "io", index=i) for i in range(8)], [])
            m.set_external(self.pins)
            m.host_data = self.mailbox
            while not m.halted and m.cycle < 1_000_000:
                m.step()
            self.machine = m
            self.record = replay.encode(replay.model_record(m))
        elif op == host.RD_STATUS:
            m = self.machine
            return 0 if m is None else (m.fault << 16) | (int(m.halted) << 15)
        elif op == host.RD_REC_STAT:
            return (1 << 23) | len(self.record)
        elif op == host.RD_REC:
            i = arg & 0x3FF
            w = self.record[i] if i < len(self.record) else 0
            return (w >> 16) & 0xFFFF if arg & (1 << 15) else w & 0xFFFF
        return 0


def test_loader_runs_a_program_and_reads_back_a_replayable_record():
    prog = isa.assemble(BLINK.read_text())
    chip = FakeChip()
    words, info = wl.Link(chip).run(prog.words)
    assert info["status"]["halted"] and info["status"]["fault"] == 0
    assert chip.imem[: len(prog.words)] == prog.words
    assert words == chip.record and info["stopped"]
    tl = Timeline.from_record(prog, words)
    assert tl.result.stopped and tl.end == chip.machine.cycle


def test_loader_records_input_reads():
    prog = isa.assemble(["in r1", "host r2", "halt"])
    chip = FakeChip(pins=0xA5)
    words, info = wl.Link(chip).run(prog.words, mailbox=0x0BEE)
    tl = Timeline.from_record(prog, words)
    values = [(i.kind, i.value) for i in tl.inputs()]
    assert ("in", 0xA5) in values and ("host", 0x0BEE) in values


# ---- the live stream's receiver

def pio_program():
    """The receiver's instructions, noted down as MicroPython would assemble them."""
    prog = []
    wl.wait = lambda level, src, n: prog.append(("wait", level, n))
    wl.in_ = lambda src, n: prog.append(("in", n, None))
    wl.pin = wl.pins = "pin"
    try:
        wl._pio_receive()
    finally:
        del wl.wait, wl.in_, wl.pin, wl.pins
    return prog


def chip_pins(packets, gaps):
    """uo_out per chip clock, as formal/recorder.v proves it: the nibble comes
    a clock before the strobe rises and stays for one after."""
    out = [0x00] * 9
    data = 0
    for p, gap in zip(packets, gaps):
        out += [data << 4]
        for age in range(1, 18):
            if age <= 16:
                data = p >> (28 - 4 * ((age - 1) // 2)) & 15
            out.append(data << 4 | (0 < age < 17 and age % 2 == 0) << 2 | 0x0A)
        out += [data << 4 | 0x0A] * gap
    return out + [data << 4] * 9


def run_pio(prog, uo, per_clock, phase):
    """One state machine at ``per_clock`` cycles per chip clock.  Pins pass a
    two-flop synchroniser; IN_BASE is GPIO 37, seen from GPIO base 16."""
    gpio = [(v << (wl.Stream.UO_OUT0 - 16)) for v in uo]
    in_base = wl.Stream.UO_OUT0 + 4 - 16
    pc, isr, bits, fifo, sync = 0, 0, 0, [], [0, 0]
    for t in range(int((len(gpio) - 1) * per_clock)):
        seen = sync.pop(0)
        sync.append(gpio[int((t + phase) / per_clock)])
        op, x, n = prog[pc]
        if op == "wait":
            if seen >> ((in_base + n) % 32) & 1 != x:
                continue
        else:
            isr, bits = isr << x | seen >> in_base & (1 << x) - 1, bits + x
            if bits == 32:
                fifo.append(isr)
                isr = bits = 0
        pc = (pc + 1) % len(prog)
    assert bits == 0
    return fifo


@pytest.mark.parametrize("per_clock", [2, 2.5, 3, 4])
def test_stream_receiver_keeps_up(per_clock):
    """At 100 to 200 MHz, at any phase between the two clocks."""
    rng = random.Random(3)
    packets = [rng.getrandbits(32) for _ in range(60)] + [0, 0xFFFFFFFF, 0x0F0F0F0F]
    uo = chip_pins(packets, [rng.choice([0, 0, 1, 30]) for _ in packets])
    for phase in (0, 0.25, 0.5, 0.75, 1, 1.5):
        assert run_pio(pio_program(), uo, per_clock, phase) == packets


def test_stream_starts_before_the_program():
    """The strobe pin is a heartbeat until the host switches it over."""
    sent = []

    class Port(FakeChip):
        def _command(self, word):
            sent.append(word)
            return super()._command(word)

    class Capture:
        def start(self):
            sent.append("start")

        def stop(self):
            sent.append("stop")
            return [1, 2, 3]

    words, info = wl.Link(Port()).run(isa.assemble(["halt"]).words, capture=Capture())
    i = sent.index("start")
    assert sent[i - 1] == host.cmd(host.CTRL, host.CTRL_STREAM)
    assert sent[i + 1] == host.cmd(host.CTRL, host.CTRL_STREAM | host.CTRL_RUN)
    assert words == [1, 2, 3] and info["count"] == 3 and sent[-1] == "stop"
