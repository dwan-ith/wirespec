"""The RP2350 loader, run under CPython against a fake chip.

The fake decodes the loader's pin wiggles bit by bit the way src/ws_host.v
does (command on the rising SCLK edges, response shifted out on MISO), and
answers from the reference model.  This checks the loader's SPI framing and
its use of the shared command stream; it is not a hardware test.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "rp2350"))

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
