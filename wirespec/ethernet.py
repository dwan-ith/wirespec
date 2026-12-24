"""10BASE-T framing for the demos and tests: the other end of the wire.

Independent of the firmware: the CRC is zlib's, and the receiver works from
edge times rather than from samples.  Times are in nanoseconds.
"""

from __future__ import annotations

import random
import zlib

HALF = 50.0                              # half a bit
PREAMBLE = bytes([0x55] * 7 + [0xD5])


class EthernetError(Exception):
    pass


def frame(dst: bytes, src: bytes, kind: int, payload: bytes) -> bytes:
    """A frame from destination address to FCS, padded to 64 bytes."""
    body = (dst + src + kind.to_bytes(2, "big") + payload).ljust(60, b"\0")
    return body + zlib.crc32(body).to_bytes(4, "little")


def line(data: bytes, *, ppm: float = 0.0, jitter: float = 0.0, seed: int = 0) -> list[tuple[float, int]]:
    """Edges (time, level) of preamble, frame and the end-of-frame pulse.

    ``jitter`` moves every edge by up to that much either way.  The line is
    low before the first edge and after the last."""
    rng = random.Random(seed)
    halves = []
    for byte in PREAMBLE + data:
        for i in range(8):
            bit = byte >> i & 1
            halves += [1 - bit, bit]             # a 1 is low, then high
    halves += [1] * 6 + [0]                      # 300 ns high, then idle
    out, level = [], 0
    for i, h in enumerate(halves):
        if h != level:
            out.append((i * HALF / (1 + ppm * 1e-6) + rng.uniform(-jitter, jitter), h))
            level = h
    return out


def receive(edges: list[tuple[float, int]]) -> dict:
    """Decode one frame from the edges of the positive output.

    Returns the frame without its FCS, and the worst distance of an edge of
    its bits from the ideal place, in ns.  Raises EthernetError on anything out of order."""
    if not edges or edges[0][1] != 1:
        raise EthernetError("no rising edge")
    start = edges[0][0]
    levels, worst = [], 0.0
    for (t, v), (after, _) in zip(edges, edges[1:]):
        n = (after - start) / HALF
        if after != edges[-1][0]:                # the end pulse may be longer
            worst = max(worst, abs(n - round(n)) * HALF)
        levels += [v] * (round(n) - len(levels))
    tail = len(levels) - len("".join(map(str, levels)).rstrip("1"))
    # The first bit is a 1: its low half is the idle line before the edge.
    levels = [0] + levels
    bits = []
    for a, b in zip(levels[::2], levels[1::2]):
        if a == b:
            break                                # the end-of-frame pulse
        bits.append(b)
    if not 5 <= tail <= 9:
        raise EthernetError(f"end of frame is {tail} half bits high")
    data = bytes(sum(b << i for i, b in enumerate(bits[k:k + 8])) for k in range(0, len(bits) - 7, 8))
    if len(bits) % 8 or data[:8] != PREAMBLE:
        raise EthernetError(f"bad preamble or length: {len(bits)} bits, {data[:8].hex()}")
    body, fcs = data[8:-4], data[-4:]
    if len(body) < 60:
        raise EthernetError("runt")
    if zlib.crc32(body) != int.from_bytes(fcs, "little"):
        raise EthernetError("bad FCS")
    return {"body": body, "fcs": fcs, "worst_edge": worst}


# ---- just enough of the protocols above it

def checksum(data: bytes) -> int:
    total = sum(int.from_bytes(data[i:i + 2].ljust(2, b"\0"), "big") for i in range(0, len(data), 2))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total ^ 0xFFFF


def arp(op: int, mac: bytes, ip: bytes, to_mac: bytes, to_ip: bytes) -> bytes:
    return bytes([0, 1, 8, 0, 6, 4, 0, op]) + mac + ip + to_mac + to_ip


def ping(src: bytes, dst: bytes, payload: bytes, *, kind: int = 8, ident: int = 0x1234, seq: int = 1) -> bytes:
    """An IPv4 packet with an ICMP echo request (8) or reply (0)."""
    icmp = bytes([kind, 0, 0, 0]) + ident.to_bytes(2, "big") + seq.to_bytes(2, "big") + payload
    icmp = icmp[:2] + checksum(icmp).to_bytes(2, "big") + icmp[4:]
    head = bytes([0x45, 0]) + (20 + len(icmp)).to_bytes(2, "big") + bytes([0x1C, 0x46, 0x40, 0, 64, 1, 0, 0]) + src + dst
    return head[:10] + checksum(head).to_bytes(2, "big") + head[12:] + icmp
