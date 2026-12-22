"""Deterministic replay of an on-chip execution record.

The WS-24 core is deterministic: given the program, every cycle is a pure
function of the values the core reads from outside the chip.  The recorder
(``src/ws_rec.v``) writes exactly those values -- ``IN`` samples, ``HOST``
mailbox reads, and the cycle on which each ``WAITP`` finished -- as 32-bit
packets.  This module decodes the packets and drives the reference model with
them instead of with pins, which rebuilds the full architectural state
(PC, registers, flags, pins, delay/wait state) for every cycle that ran.

Every packet also carries the cycle it happened on and, for ``IN`` and
``WAITP``, the PC.  Replay checks both: if the rebuilt execution reaches an
input on a different cycle or at a different PC than the chip did, the model
and the silicon disagree, and :class:`Divergence` reports where.

Packet format (32 bits)::

    [31:29] kind     1 IN, 2 HOST, 3 WAIT, 4 RX, 6 TIME, 7 STOP
    [28:16] dt       core cycles since the previous packet
    [15:0]  payload  IN {pc, value}; HOST data; RX word; WAIT {pc, matched}; STOP {pc, fault}
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, Sequence

from . import isa
from .model import Machine, Pin, RecPacket

KIND_IN = 1
KIND_HOST = 2
KIND_WAIT = 3
KIND_RX = 4
KIND_TIME = 6
KIND_STOP = 7
DT_MAX = 0x1FFF

KIND_CODES = {"in": KIND_IN, "host": KIND_HOST, "wait": KIND_WAIT, "rx": KIND_RX, "stop": KIND_STOP}
KIND_NAMES = {v: k for k, v in KIND_CODES.items()} | {KIND_TIME: "time"}


class Divergence(Exception):
    """Replay and record disagree: the model and the chip did different things."""


class EndOfRecord(Exception):
    """Replay needs an input the record does not contain (the buffer filled)."""


# --------------------------------------------------------------------- codec
def encode(packets: Sequence[RecPacket]) -> list[int]:
    """Encode absolute-cycle packets exactly as ``ws_rec.v`` writes them."""
    words: list[int] = []
    prev = 0
    for pkt in packets:
        while pkt.step - prev > DT_MAX:
            words.append((KIND_TIME << 29) | (DT_MAX << 16))
            prev += DT_MAX
        dt = pkt.step - prev
        if dt < 0:
            raise ValueError("packets out of order")
        words.append((KIND_CODES[pkt.kind] << 29) | (dt << 16) | (pkt.payload & 0xFFFF))
        prev = pkt.step
    return words


def decode(words: Iterable[int]) -> list[RecPacket]:
    """Decode recorder words into absolute-cycle packets (TIME packets dropped)."""
    out: list[RecPacket] = []
    step = 0
    for word in words:
        kind = (word >> 29) & 0x7
        dt = (word >> 16) & DT_MAX
        payload = word & 0xFFFF
        step += dt
        if kind == KIND_TIME:
            continue
        if kind not in KIND_NAMES:
            raise ValueError(f"bad packet kind {kind} in word {word:08x}")
        out.append(RecPacket(step, KIND_NAMES[kind], payload))
    return out


def model_record(machine: Machine) -> list[RecPacket]:
    """The record a machine produced, with the STOP packet the chip appends."""
    rec = list(machine.record)
    if machine.halted:
        rec.append(RecPacket(machine.cycle, "stop", (machine.pc << 8) | (machine.fault & 0xFF)))
    return rec


# -------------------------------------------------------------------- replay
@dataclass
class CycleState:
    """Architectural state after a cycle; mirrors the testbench ``ST`` line."""

    cycle: int
    pc: int
    regs: tuple[int, ...]
    z: int
    c: int
    out_shadow: int
    oe: int
    od: int
    fault: int
    halted: int
    delay_left: int
    waiting: int
    tx_full: int = 0            # shifters: word waiting, on, word ready,
    rx_on: int = 0              # bits to come, steps left of this bit
    rx_full: int = 0
    tx_left: int = 0
    rx_left: int = 0
    tx_cnt: int = 0
    rx_cnt: int = 0

    def as_tuple(self) -> tuple:
        return (self.cycle, self.pc, self.regs, self.z, self.c, self.out_shadow,
                self.oe, self.od, self.fault, self.halted, self.delay_left, self.waiting,
                self.tx_full, self.rx_on, self.rx_full, self.tx_left, self.rx_left,
                self.tx_cnt, self.rx_cnt)


def snapshot(m: Machine) -> CycleState:
    sh = m.shifter
    return CycleState(
        cycle=m.cycle, pc=m.pc, regs=tuple(r & 0xFFFF for r in m.regs),
        z=int(m.z), c=int(m.c), out_shadow=m.out_shadow, oe=m.oe, od=m.od,
        fault=m.fault & 0xFF, halted=int(m.halted), delay_left=m.delay_left,
        waiting=int(m.waiting),
        tx_full=int(sh.tx_hold is not None), rx_on=int(sh.rx_period != 0), rx_full=int(sh.rx_full),
        tx_left=sh.tx_left, rx_left=sh.rx_left, tx_cnt=sh.tx_cnt, rx_cnt=sh.rx_cnt,
    )


class ReplayMachine(Machine):
    """The reference model, fed from a record instead of from pins."""

    def __init__(self, program: isa.Program | Sequence[int], packets: Sequence[RecPacket]):
        super().__init__(program, [Pin(f"p{i}", "in") for i in range(8)], [])
        self.packets = list(packets)
        self.pos = 0

    # The machine's pins are never read during replay; every input comes from
    # the record and is checked against the cycle and PC it was taken at.
    def _next(self, kind: str) -> RecPacket | None:
        if self.pos >= len(self.packets):
            return None
        pkt = self.packets[self.pos]
        if pkt.step != self.cycle or pkt.kind != kind:
            return None
        return pkt

    def _take(self, kind: str, *, pc_check: bool) -> RecPacket:
        if self.pos >= len(self.packets):
            raise EndOfRecord(f"cycle {self.cycle}: record ends before this {kind}")
        pkt = self.packets[self.pos]
        if pkt.kind == "stop":
            raise Divergence(
                f"cycle {self.cycle} pc {self.pc}: model wants {kind} but the chip "
                f"stopped at cycle {pkt.step}")
        if pkt.step != self.cycle or pkt.kind != kind:
            raise Divergence(
                f"cycle {self.cycle} pc {self.pc}: model wants {kind}, record has "
                f"{pkt.kind} at cycle {pkt.step}")
        if kind == "wait" and pkt.payload & 0xFE:
            raise Divergence(f"cycle {self.cycle}: WAIT packet has reserved bits set "
                             f"({pkt.payload:#06x})")
        if pc_check and (pkt.payload >> 8) != self.pc:
            raise Divergence(
                f"cycle {self.cycle}: model at pc {self.pc}, chip at pc {pkt.payload >> 8}")
        self.pos += 1
        return pkt

    def _read_in(self) -> int:
        return self._take("in", pc_check=True).payload & 0xFF

    def _read_host(self) -> int:
        return self._take("host", pc_check=False).payload

    def _read_rx(self) -> int:
        return self._take("rx", pc_check=False).payload

    def _wait_initial(self) -> bool:
        pkt = self._next("wait")
        if pkt is None:
            return False
        self._take("wait", pc_check=True)
        if not pkt.payload & 1:
            raise Divergence(f"cycle {self.cycle}: WAITP timed out on its first cycle")
        return True

    def _wait_poll(self) -> str | None:
        pkt = self._next("wait")
        if pkt is not None:
            self._take("wait", pc_check=True)
            return "match" if pkt.payload & 1 else "timeout"
        if self.wait_timeout and self.wait_count >= self.wait_timeout:
            raise Divergence(
                f"cycle {self.cycle}: model's WAITP timed out but the record shows no "
                f"outcome here")
        if self.pos >= len(self.packets):
            raise EndOfRecord(f"cycle {self.cycle}: record ends during a WAITP")
        return None

    def _rec(self, kind: str, payload: int) -> None:  # replay does not re-record
        pass


@dataclass
class ReplayResult:
    states: list[CycleState] = field(default_factory=list)
    stopped: bool = False          # reached the chip's STOP packet
    truncated: bool = False        # the record ended first (buffer full)
    consumed: int = 0
    message: str = ""


def replay(program: isa.Program | Sequence[int], packets: Sequence[RecPacket],
           *, max_cycles: int = 1_000_000) -> ReplayResult:
    """Rebuild every cycle the chip executed.

    Raises :class:`Divergence` if the record is inconsistent with the program.
    """
    m = ReplayMachine(program, packets)
    stop = next((p for p in packets if p.kind == "stop"), None)
    res = ReplayResult()
    try:
        for _ in range(max_cycles):
            if stop is not None and m.cycle == stop.step:
                if m.pos < len(packets) and packets[m.pos] is not stop:
                    raise Divergence(
                        f"cycle {m.cycle}: chip stopped with unconsumed "
                        f"{packets[m.pos].kind} at cycle {packets[m.pos].step}")
                if (stop.payload >> 8) != m.pc:
                    raise Divergence(
                        f"stop: model pc {m.pc}, chip pc {stop.payload >> 8}")
                core_fault = m.fault & ~0x4 & 0xFF
                if (stop.payload & 0xFF) & ~0x4 != core_fault:
                    raise Divergence(
                        f"stop: model fault {core_fault:#x}, chip fault "
                        f"{stop.payload & 0xFF:#x}")
                res.stopped = True
                m.pos += 1
                break
            if m.halted:
                if stop is None:
                    break
                raise Divergence(
                    f"model halted at cycle {m.cycle}, chip ran to {stop.step}")
            m.step()
            res.states.append(snapshot(m))
    except EndOfRecord as exc:
        res.truncated = True
        res.message = str(exc)
    res.consumed = m.pos
    return res
