"""10BASE-T firmware (tools/demo_ethernet.py) on the reference model."""

import sys
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_ethernet as d  # noqa: E402
from wirespec import ethernet as eth  # noqa: E402

ARP = eth.frame(b"\xff" * 6, d.PC_MAC, 0x0806, eth.arp(1, d.PC_MAC, d.PC_IP, bytes(6), d.IP))


def ping(payload=b"abcdefghijklmnopqrstuvwabcdefghi", mac=d.MAC, ip=d.IP):
    return eth.frame(mac, d.PC_MAC, 0x0800, eth.ping(d.PC_IP, ip, payload))


def test_peer_agrees_with_itself_and_zlib():
    got = eth.receive([(t, v) for t, v in eth.line(ARP, jitter=10, seed=3)])
    assert got["body"] + zlib.crc32(got["body"]).to_bytes(4, "little") == ARP
    bad = bytearray(ARP)
    bad[20] ^= 4
    with pytest.raises(eth.EthernetError):
        eth.receive(eth.line(bytes(bad)))
    head = eth.ping(d.PC_IP, d.IP, b"abc")
    assert eth.checksum(head[:20]) == 0 and eth.checksum(head[20:]) == 0


def test_answers_arp_then_ping():
    arp, echo = d.talk(d.Station())
    assert arp["worst_edge"] < 0.01 and echo["worst_edge"] < 0.01     # 2 cycles exactly


@pytest.mark.parametrize("ppm,jitter", [(-200, 5), (200, 5), (0, 10)])
def test_receives_with_clock_error_and_jitter(ppm, jitter):
    """Both clocks at their limits, 200 ppm apart.  A few frames in a hundred
    may be lost, never answered wrongly (see docs/protocols.md)."""
    pc = d.Station(ppm=ppm, jitter=jitter)
    pc.run(500)
    answered = 0
    for i in range(8):
        pc.send(ARP, phase=i / 8)
        got = pc.receive(70_000)
        if got:
            assert got["body"][:12] == d.PC_MAC + d.MAC
            answered += 1
    assert answered >= 7


@pytest.mark.parametrize("size", [0, 1, 17, 31])
def test_payload_sizes(size):
    """Padding, and odd lengths, where the CRC does not start on a word."""
    pc = d.Station()
    pc.run(500)
    payload = bytes(range(100, 100 + size))
    pc.send(ping(payload))
    got = pc.receive()
    assert got["body"] == eth.frame(d.PC_MAC, d.MAC, 0x0800, eth.ping(d.IP, d.PC_IP, payload, kind=0))[:-4]


def test_checksum_carry():
    """The reply's ICMP checksum is the request's plus 8, end around."""
    for n in range(65536):
        payload = n.to_bytes(2, "big")
        icmp = eth.ping(d.PC_IP, d.IP, payload)[20:]
        if icmp[2] >= 0xF8:
            break
    pc = d.Station()
    pc.run(500)
    pc.send(ping(payload))
    assert pc.receive()["body"][34:44] == eth.ping(d.IP, d.PC_IP, payload, kind=0)[20:30]


def test_ignores_what_is_not_for_it_and_carries_on():
    broken = bytearray(ping())
    broken[40] ^= 0x10
    pc = d.Station()
    pc.run(500)
    for bad in (bytes(broken), ping(mac=d.PC_MAC), ping(ip=d.PC_IP), ping(b"x" * 400)):
        pc.send(bad)
        assert pc.receive(70_000) is None
    d.talk(pc)


def test_link_pulses():
    pc = d.Station(link=2)
    pc.run(30_000)
    rises = [t for t, p in pc.pads if p == 4]
    widths = [b[0] - a[0] for a, b in zip(pc.pads, pc.pads[1:]) if a[1] == 4]
    assert len(rises) >= 3 and set(widths) == {4}                     # 100 ns
    assert d.firmware().count("li r3, 160")
    assert 8e-3 < 160 * (rises[2] - rises[1]) / 2 / d.CLOCK < 24e-3   # every 16 +- 8 ms
