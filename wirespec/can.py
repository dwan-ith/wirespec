"""CAN 2.0A frames for the demos and tests: the other nodes on the bus.

Independent of the firmware: the CRC is computed over whole bit strings, and
the node below has its own clock and bit timing.
"""

from __future__ import annotations

from dataclasses import dataclass


def crc15(bits: list[int]) -> list[int]:
    """Remainder of bits * x^15 by the CAN polynomial, most significant first."""
    n = int("".join(map(str, bits)) + "0" * 15, 2)
    poly = 0xC599                                    # x^15 included
    for i in range(len(bits) - 1, -1, -1):
        if n >> (i + 15) & 1:
            n ^= poly << i
    return [n >> i & 1 for i in range(14, -1, -1)]


def _bits(value: int, n: int) -> list[int]:
    return [value >> i & 1 for i in range(n - 1, -1, -1)]


@dataclass(frozen=True)
class Frame:
    id: int
    data: bytes = b""
    rtr: bool = False
    dlc: int = -1

    def __post_init__(self):
        if not 0 <= self.id < 0x7F0:             # CAN 2.0A, 3.1.1: the top seven bits
            raise ValueError(f"identifier {self.id:#x} is not allowed")      # are never all 1

    def body(self) -> list[int]:
        """SOF to the end of the CRC, before stuffing."""
        dlc = len(self.data) if self.dlc < 0 else self.dlc
        bits = [0] + _bits(self.id, 11) + [int(self.rtr), 0, 0] + _bits(dlc, 4)
        for b in self.data:
            bits += _bits(b, 8)
        return bits + crc15(bits)

    def wire(self) -> list[int]:
        """SOF to the last bit of end-of-frame; the ACK slot is recessive."""
        return stuff(self.body()) + [1, 1, 1] + [1] * 7


def stuff(bits: list[int]) -> list[int]:
    out: list[int] = []
    for b in bits:
        out.append(b)
        if len(out) >= 5 and len(set(out[-5:])) == 1:
            out.append(1 - b)
    # A stuff bit counts towards the next five.
    return out


class Decoder:
    """Follows the bus one sampled bit at a time.  ``events`` collects frames
    as ("frame", Frame, acknowledged) and faults as ("error", reason)."""

    def __init__(self):
        self.events: list[tuple] = []
        self.ones, self.state = 0, "wait"
        self.raw: list[int] = []

    def bit(self, b: int) -> None:
        self.ones = self.ones + 1 if b else 0
        if self.state == "wait":                     # for eleven recessive bits
            if self.ones >= 11:
                self.state = "idle"
        elif self.state == "idle":
            if not b:
                self.raw, self.state = [0], "frame"
        elif self.state == "frame":
            self.raw.append(b)
            self._frame()

    def _fail(self, why: str) -> None:
        self.events.append(("error", why))
        self.state = "wait"

    def _frame(self) -> None:
        bits, run = [], 0
        end = None
        need = 19
        i = 0
        raw = self.raw
        while i < len(raw):
            bits.append(raw[i])
            run = run + 1 if i and raw[i] == last else 1
            last = raw[i]
            i += 1
            if run == 5:
                if i == len(raw):
                    return
                if raw[i] == last:
                    return self._fail("stuff")
                last, run = raw[i], 1
                i += 1
            if len(bits) == 19:
                dlc = min(int("".join(map(str, bits[15:19])), 2), 8)
                need = 19 + (0 if bits[12] else 8 * dlc) + 15
            if len(bits) >= 34 and len(bits) == need:
                end = i
                break
        if end is None:
            return
        tail = raw[end:]
        if tail and tail[0] == 0:
            return self._fail("CRC delimiter")
        if len(tail) >= 3 and tail[2] == 0:
            return self._fail("ACK delimiter")
        if 0 in tail[3:9]:
            return self._fail("end of frame")
        if len(tail) >= 9:                           # the last bit may be anything
            body, crc = bits[:-15], bits[-15:]
            if crc15(body) != crc:
                return self._fail("CRC")
            data = body[19:]
            self.events.append(("frame", Frame(
                int("".join(map(str, body[1:12])), 2),
                bytes(int("".join(map(str, data[k:k + 8])), 2) for k in range(0, len(data), 8)),
                bool(body[12]), int("".join(map(str, body[15:19])), 2)), tail[1] == 0))
            self.state, self.ones = "wait", 7        # one more, then the intermission


class Node:
    """A CAN controller with its own clock, one bit at a time in core cycles.

    ``bus(t)`` levels come in through step(); it returns the level this node
    puts out.  It sends ``queue`` in order, arbitrates, retries, acknowledges
    good frames, and signals errors with six dominant bits."""

    def __init__(self, bit: float, *, start: float = 0.0, listen_only: bool = False):
        self.bit, self.t0 = bit, start
        self.next_edge, self.next_sample = start + bit, start + 0.8 * bit
        self.out = 1
        self.dec = Decoder()
        self.queue: list[Frame] = []
        self.sending: list[int] | None = None
        self.sent = 0
        self.log: list[tuple] = []
        self.plan: list[int] = []                    # levels for the next bits (ACK, error flag)
        self.prev = 1
        self.last_sample = 1
        self.synced = False
        self.quiet = listen_only
        self.corrupt: int | None = None              # send this bit wrong, once
        self.not_before = 0.0

    def step(self, t: int, bus: int) -> int:
        if self.prev and not bus and self.last_sample:        # recessive to dominant
            if self.dec.state == "idle" and self.sending is None:
                self.next_sample, self.next_edge = t + 0.8 * self.bit, t + self.bit
                if self._ready(t):                            # join in: arbitration will decide
                    self._start()
            elif self.out:                                    # resynchronise, up to 2 of 10 quanta
                early = self.next_edge - t                    # just before a bit starts
                late = t - (self.next_edge - self.bit)
                e = late if late < early else -early
                e = max(-0.2 * self.bit, min(0.2 * self.bit, e))
                self.next_sample += e if self.next_sample > t else 0
                self.next_edge += e
        self.prev = bus
        if t >= self.next_sample:
            self.next_sample += self.bit
            self._sample(bus, t)
        if t >= self.next_edge:
            self.next_edge += self.bit
            self.next_sample = self.next_edge - 0.2 * self.bit
            self._drive(t)
        return self.out

    def _drive(self, t: int) -> None:
        self.out = 1
        if self.plan:
            self.out = self.plan.pop(0)
        elif self.sending is not None:
            self.out = self.sending[self.sent]
        elif self.dec.state == "idle" and self._ready(t):
            self._start()

    def _ready(self, t: int) -> bool:
        return bool(self.queue) and t >= self.not_before and not self.quiet

    def _start(self) -> None:
        self.sending, self.sent, self.out = self.queue[0].wire(), 0, 0
        if self.corrupt is not None:
            self.sending[self.corrupt] ^= 1
            self.corrupt = None

    def _sample(self, bus: int, t: int) -> None:
        self.last_sample = bus
        before = len(self.dec.events)
        self.dec.bit(bus)
        if self.sending is not None and not self.plan:
            i, wire = self.sent, self.sending
            self.sent += 1
            slot = len(wire) - 9
            if wire[i] != bus and i != slot:
                self.sending = None
                if i < 13 + 3 and wire[i] == 1:
                    self.log.append(("lost arbitration", self.queue[0].id))
                else:
                    self._error("bit")
            elif i == slot and bus:
                self.sending = None
                self._error("no acknowledge")
            elif self.sent == len(wire):
                self.sending = None
                self.log.append(("sent", self.queue.pop(0)))
        for e in self.dec.events[before:]:
            if e[0] == "error":
                self.sending = None
                self._error(e[1])
            elif self.sending is None:
                self.log.append(("received", e[1]))
        if self.sending is None and not self.plan and self.dec.state == "frame" and not self.quiet:
            self._acknowledge()

    def _error(self, why: str) -> None:
        self.log.append(("error", why))
        self.dec.state, self.dec.ones = "wait", 0
        self.corrupt = None
        if not self.quiet:
            self.plan = [0] * 6

    def _acknowledge(self) -> None:
        """After the CRC delimiter of a good frame, drive the next bit low."""
        raw = self.dec.raw
        if raw[-1] == 1 and len(raw) >= 35:
            bits = destuff(raw[:-1])
            if bits is not None and len(bits) >= 34:
                dlc = min(int("".join(map(str, bits[15:19])), 2), 8)
                if len(bits) == 34 + (0 if bits[12] else 8 * dlc) and crc15(bits[:-15]) == bits[-15:]:
                    self.plan = [0]


def destuff(raw: list[int]) -> list[int] | None:
    """The bits without stuffing; None if the last one is a stuff bit still due."""
    out, run, last, i = [], 0, None, 0
    while i < len(raw):
        out.append(raw[i])
        run = run + 1 if raw[i] == last else 1
        last = raw[i]
        i += 1
        if run == 5:
            if i == len(raw) or raw[i] == last:
                return None
            last, run = raw[i], 1
            i += 1
    return out
