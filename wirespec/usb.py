"""Low-speed USB 1.1 line coding: packets to bus states and back.

Used by the demo's host side and by its checker.  The firmware shares only the
two constants tables that ``token_transitions`` and ``data_packet`` produce.
Bits are in the order they appear on the wire.
"""

from __future__ import annotations

J, K, SE0 = 0b01, 0b10, 0b00          # pin 0 = D-, pin 1 = D+ (low speed: J is D- high)
SYNC = [0, 0, 0, 0, 0, 0, 0, 1]
PID = {"OUT": 0x1, "IN": 0x9, "SETUP": 0xD, "DATA0": 0x3, "DATA1": 0xB, "ACK": 0x2, "NAK": 0xA,
       "STALL": 0xE}


def lsb_first(value: int, n: int) -> list[int]:
    return [(value >> i) & 1 for i in range(n)]


def pid_bits(name: str) -> list[int]:
    p = PID[name]
    return lsb_first(p | (~p & 0xF) << 4, 8)


def _crc(bits: list[int], width: int, poly: int) -> list[int]:
    mask = (1 << width) - 1
    crc = mask
    for b in bits:
        top = (crc >> (width - 1)) & 1
        crc = (crc << 1) & mask
        if top ^ b:
            crc ^= poly
    crc ^= mask
    return [(crc >> i) & 1 for i in range(width - 1, -1, -1)]


def crc5(bits: list[int]) -> list[int]:
    return _crc(bits, 5, 0x05)


def crc16(bits: list[int]) -> list[int]:
    return _crc(bits, 16, 0x8005)


def token(name: str, addr: int, endp: int) -> list[int]:
    """Token packet bits after SYNC."""
    body = lsb_first(addr, 7) + lsb_first(endp, 4)
    return pid_bits(name) + body + crc5(body)


def data_packet(name: str, data: bytes) -> list[int]:
    body = [b for byte in data for b in lsb_first(byte, 8)]
    return pid_bits(name) + body + crc16(body)


def stuff(bits: list[int]) -> list[int]:
    """Insert a 0 after every six 1s."""
    out, ones = [], 0
    for b in bits:
        out.append(b)
        ones = ones + 1 if b else 0
        if ones == 6:
            out.append(0)
            ones = 0
    return out


def transitions(bits: list[int]) -> list[int]:
    """NRZI: a 0 is a change of level, a 1 is none.  Returns 1 for a change."""
    return [1 - b for b in bits]


def line_states(packet: list[int]) -> list[int]:
    """One bus state per bit time: SYNC, stuffed NRZI packet, SE0 SE0 J."""
    level, out = J, []
    for change in transitions(stuff(SYNC + packet)):
        if change:
            level = J if level == K else K
        out.append(level)
    return out + [SE0, SE0, J]


class UsbError(ValueError):
    pass


def decode(changes: list[tuple[int, int]], bit: float) -> dict:
    """Decode one packet from (time, state) changes, starting at its first K.

    Works from run lengths, unlike the firmware, which samples mid-bit.
    Raises UsbError on bad SYNC, stuffing, PID complement, CRC or EOP.
    """
    if not changes or changes[0][1] != K:
        raise UsbError("packet does not start with K")
    bits, worst = [], 0.0
    end = None
    for i, (t, state) in enumerate(changes[:-1]):
        length = (changes[i + 1][0] - t) / bit
        n = round(length)
        if state == SE0:
            end = i
            if n != 2 or changes[i + 1][1] != J:
                raise UsbError(f"bad EOP: SE0 for {length:.2f} bits")
            break
        if n < 1:
            raise UsbError(f"glitch at {t}")
        bits += [0] + [1] * (n - 1)
        edge = (changes[i + 1][0] - changes[0][0]) / bit
        worst = max(worst, abs(edge - round(edge)))
    if end is None:
        raise UsbError("no EOP")
    if bits[:8] != SYNC:
        raise UsbError(f"bad SYNC {bits[:8]}")
    raw, ones, skip = [], 0, False
    for b in bits:
        if skip:
            if b:
                raise UsbError("seven 1s in a row")
            skip = False
            ones = 0
            continue
        raw.append(b)
        ones = ones + 1 if b else 0
        skip = ones == 6
    raw = raw[8:]
    pid = sum(b << i for i, b in enumerate(raw[:8]))
    if (pid & 0xF) ^ (pid >> 4) != 0xF:
        raise UsbError(f"bad PID {pid:#04x}")
    name = {v: k for k, v in PID.items()}.get(pid & 0xF, hex(pid & 0xF))
    out = {"pid": name, "worst_edge": worst, "bits": len(bits), "time": changes[0][0],
           "eop": changes[end][0]}
    if name.startswith("DATA"):
        body, crc = raw[8:-16], raw[-16:]
        if len(body) % 8 or crc16(body) != crc:
            raise UsbError("bad CRC16 or length")
        out["data"] = bytes(sum(b << i for i, b in enumerate(body[k:k + 8])) for k in range(0, len(body), 8))
    return out
