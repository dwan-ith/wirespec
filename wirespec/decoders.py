"""Independent protocol decoders.

These are the third verification layer.  They consume only a pin waveform (a
list of ``(cycle, level)`` transitions plus the idle level) and know nothing
about the compiler, the ISA, or the monitor.  If compiled firmware and an
independent decoder agree on the byte, the wire really carried it -- the
compiler cannot make the check pass by agreeing with itself.
"""

from __future__ import annotations

from bisect import bisect_right
from dataclasses import dataclass, field

__all__ = [
    "Waveform",
    "UartFrame",
    "SpiTransfer",
    "I2cItem",
    "decode_uart",
    "decode_spi",
    "decode_i2c",
]


class Waveform:
    """A single pin's level over time.

    A transition ``(cycle, level)`` means the pin holds ``level`` from ``cycle``
    onward, until the next transition (or forever).  Cycles before the first
    transition hold ``initial``.
    """

    def __init__(self, edges=(), initial: int = 1):
        self.initial = int(initial) & 1
        self.edges: list[tuple[int, int]] = sorted(
            (int(c), int(level) & 1) for c, level in edges
        )
        self._cycles = [c for c, _ in self.edges]

    def level(self, t: int) -> int:
        i = bisect_right(self._cycles, t) - 1
        return self.edges[i][1] if i >= 0 else self.initial

    def transitions(self) -> list[tuple[int, int]]:
        return list(self.edges)

    @classmethod
    def from_result(cls, result, pin: int, idle: int = 1) -> "Waveform":
        """Build a waveform for ``pin`` from a :class:`wirespec.model.SimResult`."""
        return cls(result.tx_edges(pin), idle)


@dataclass
class UartFrame:
    byte: int
    start: int
    stop_ok: bool
    parity_ok: bool | None = None


def decode_uart(
    wave: Waveform,
    bit_cycles: int,
    *,
    data_bits: int = 8,
    parity: str | None = None,
    stop_bits: int = 1,
    lsb_first: bool = True,
) -> list[UartFrame]:
    """Decode asynchronous 8N1-style frames from an idle-high ``wave``.

    ``bit_cycles`` is the number of clock cycles per bit (e.g. 434 for 115200
    baud at 50 MHz).  Samples are taken at bit centres, so small timing error is
    tolerated.  Decoding restarts only after a full frame, so a data edge can
    never be mistaken for a start bit.
    """
    if bit_cycles <= 0:
        raise ValueError("bit_cycles must be positive")
    frames: list[UartFrame] = []
    frame_bits = 1 + data_bits + (1 if parity else 0) + stop_bits
    next_start = -(1 << 62)
    for start, level in wave.transitions():
        if level != 0 or start < next_start:
            continue
        if wave.level(start - 1) != 1:
            continue

        bits = [
            wave.level(start + int((1 + k + 0.5) * bit_cycles))
            for k in range(data_bits)
        ]
        if lsb_first:
            value = sum(b << k for k, b in enumerate(bits))
        else:
            value = 0
            for b in bits:
                value = (value << 1) | b

        idx = 1 + data_bits
        parity_ok: bool | None = None
        if parity:
            pbit = wave.level(start + int((idx + 0.5) * bit_cycles))
            want = 0 if parity == "even" else 1
            parity_ok = (sum(bits) + pbit) % 2 == want
            idx += 1

        stop_ok = all(
            wave.level(start + int((idx + s + 0.5) * bit_cycles)) == 1
            for s in range(stop_bits)
        )
        frames.append(UartFrame(value, start, stop_ok, parity_ok))
        next_start = start + frame_bits * bit_cycles
    return frames


@dataclass
class SpiTransfer:
    words: list[int] = field(default_factory=list)
    start: int = 0
    end: int = 0


def _low_intervals(wave: Waveform) -> list[tuple[int, int]]:
    """Half-open intervals ``[a, b)`` during which an active-low line is low."""
    out: list[tuple[int, int]] = []
    level = wave.initial
    opened = 0 if level == 0 else None
    for cycle, new in wave.transitions():
        if level == 1 and new == 0:
            opened = cycle
        elif level == 0 and new == 1 and opened is not None:
            out.append((opened, cycle))
            opened = None
        level = new
    if opened is not None:
        out.append((opened, 1 << 62))
    return out


def decode_spi(
    sclk: Waveform,
    mosi: Waveform,
    cs_n: Waveform,
    *,
    bits_per_word: int = 8,
    cpol: int = 0,
    cpha: int = 0,
) -> list[SpiTransfer]:
    """Decode SPI master traffic (MSB first) from a clock, data and CS line."""
    sample_level = 1 if cpol == cpha else 0
    transfers: list[SpiTransfer] = []
    for a, b in _low_intervals(cs_n):
        bits = [
            mosi.level(cycle)
            for cycle, level in sclk.transitions()
            if a <= cycle < b and level == sample_level
        ]
        words: list[int] = []
        for i in range(0, len(bits) - bits_per_word + 1, bits_per_word):
            value = 0
            for bit in bits[i : i + bits_per_word]:
                value = (value << 1) | bit
            words.append(value)
        transfers.append(SpiTransfer(words, a, b))
    return transfers


@dataclass
class I2cItem:
    kind: str  # "start", "stop" or "byte"
    value: int = 0
    ack: int = 2  # 2 = not applicable
    cycle: int = 0


def decode_i2c(sda: Waveform, scl: Waveform) -> list[I2cItem]:
    """Decode I2C START/STOP conditions and 8-bit bytes with ACK bits.

    START is a falling SDA edge while SCL is high; STOP is a rising SDA edge
    while SCL is high.  Data is sampled on each SCL rising edge, MSB first, with
    the ninth sampled bit being the ACK slot.
    """
    items: list[I2cItem] = []
    merged = [(c, 0, lvl) for c, lvl in sda.transitions()]
    merged += [(c, 1, lvl) for c, lvl in scl.transitions()]
    merged.sort(key=lambda e: (e[0], e[1]))

    sda_l = sda.initial
    scl_l = scl.initial
    bits: list[int] = []
    for cycle, source, level in merged:
        if source == 0:
            prev, sda_l = sda_l, level
            if scl_l == 1:
                if prev == 1 and level == 0:
                    items.append(I2cItem("start", cycle=cycle))
                    bits = []
                elif prev == 0 and level == 1:
                    items.append(I2cItem("stop", cycle=cycle))
                    bits = []
        else:
            prev, scl_l = scl_l, level
            if prev == 0 and level == 1:
                bits.append(sda_l)
                if len(bits) == 9:
                    value = 0
                    for bit in bits[:8]:
                        value = (value << 1) | bit
                    items.append(I2cItem("byte", value=value, ack=bits[8], cycle=cycle))
                    bits = []
    return items
