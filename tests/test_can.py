"""CAN node firmware (tools/demo_can.py) on the reference model, on a bus with
independent nodes (wirespec/can.py)."""

import random
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_can as d  # noqa: E402
from wirespec.can import Decoder, Frame, crc15, destuff, stuff  # noqa: E402


def key(f):
    return f.id, f.data, f.rtr


def got(node, kind="received"):
    return [key(e[1]) for e in node.log if e[0] == kind]


def errors(node):
    return [e[1] for e in node.log if e[0] == "error"]


def test_frame_format():
    rng = random.Random(1)
    for _ in range(300):
        f = Frame(rng.randrange(0x7F0), rng.randbytes(rng.randrange(9)), dlc=-1)
        body = f.body()
        assert crc15(body) == [0] * 15                      # a frame with its CRC divides
        wire = stuff(body)
        assert all(len(set(wire[i:i + 6])) == 2 for i in range(len(wire) - 5))
        dec = Decoder()
        for b in [1] * 11 + f.wire() + [1] * 3:
            dec.bit(b)
        [(kind, seen, acked)] = dec.events
        assert kind == "frame" and key(seen) == key(f) and not acked


@pytest.mark.parametrize("data", [b"", b"\x00" * 8, b"\xff" * 8, b"\xaa\x55", b"WireSpec"])
@pytest.mark.parametrize("ident", [0x000, 0x7EE, 0x123])
def test_answers_every_frame(ident, data):
    bench, (a, b) = d.network([Frame(ident, data)], [])
    bench.run(70_000)
    assert got(a, "sent") == [(ident, data, False)]
    assert got(a) == [(ident + 1, data, False)]
    assert not errors(a) and not errors(b) and not bench.m.fault


def test_repeats_until_acknowledged():
    """The only other node hears the answer but does not acknowledge it."""
    bench, (a,) = d.network([Frame(0x55, b"x")], ppm=(0,))
    bench.run(34_000, until=lambda _: not a.queue)           # the chip acknowledged this one
    a.quiet = True
    bench.run(60_000)
    tries = [e[2] for e in a.dec.events if e[0] == "frame" and e[1].id == 0x56]
    assert len(tries) >= 3 and not any(tries)
    a.quiet = False
    bench.run(60_000)
    assert [e[2] for e in a.dec.events if e[0] == "frame" and e[1].id == 0x56][-1]
    assert bench.m.pc and not bench.m.fault


def test_loses_arbitration_and_still_receives():
    """The answer (0x201) starts together with 0x200 and 0x100 of others."""
    bench, (a, b) = d.network([Frame(0x200, b"ask")], [])
    bench.run(29_000)
    a.queue += [Frame(0x7E0, b"low"), Frame(0x010, b"hi")]
    b.queue += [Frame(0x011, b"first"), Frame(0x200, b"tie")]
    bench.run(250_000)
    everything = got(a) + got(a, "sent")
    assert (0x201, b"ask", False) in everything
    assert (0x011, b"first", False) in got(a) and not a.queue and not b.queue
    assert not errors(a) and not errors(b)


@pytest.mark.parametrize("where", [5, 17, 25, 40, 50])
def test_signals_errors(where):
    """A sender that puts one bit wrong gets an error flag and sends again."""
    bench, (a,) = d.network([Frame(0x0F3, b"\x12\x34")], ppm=(0,))
    a.corrupt = where
    bench.run(120_000)
    assert len(errors(a)) >= 1
    assert got(a, "sent") == [(0x0F3, b"\x12\x34", False)]
    assert got(a) == [(0x0F4, b"\x12\x34", False)]


def test_remote_frame_is_acknowledged_not_answered():
    bench, (a,) = d.network([Frame(0x20, b"", True, 4), Frame(0x30, b"z")], ppm=(0,))
    bench.run(90_000)
    assert got(a, "sent") == [(0x20, b"", True), (0x30, b"z", False)]
    assert got(a) == [(0x31, b"z", False)]


@pytest.mark.parametrize("ppm", [(-4000, 4000), (4000, -4000), (3000, 3000)])
def test_clock_tolerance(ppm):
    """Long runs without edges, from nodes 0.4% fast and slow."""
    ask = [Frame(0x7DF - 16 * i, bytes([0xF0, 0x0F] * 4)) for i in range(3)]
    bench, (a, b) = d.network(ask, [], ppm=ppm)
    bench.run(200_000)
    assert len(got(a, "sent")) == 3 and not errors(a) and not errors(b)
    assert got(a) and not bench.m.fault


def test_random_traffic():
    rng = random.Random(7)
    ask = [Frame(rng.randrange(0, 0x7EF), rng.randbytes(rng.randrange(9))) for _ in range(6)]
    bench, (a, b) = d.network(ask[:3], ask[3:], ppm=(1000, -2000))
    bench.run(500_000)
    assert sorted(got(a, "sent") + got(b, "sent")) == sorted(map(key, ask))
    answers = set(got(a)) & set(got(b))                      # from the chip, heard by both
    assert answers and answers <= {(f.id + 1, f.data, False) for f in ask}
    assert not bench.m.fault


def test_hears_every_frame_back_to_back():
    """Remote frames with only the 11 recessive bits between them.  The chip is
    the only one to acknowledge, so any frame it misses is an error."""
    ask = [Frame(0x7E0 - 2 * i, b"", True, i) for i in range(8)]
    bench, (a,) = d.network(ask, ppm=(900,))
    bench.run(110_000, until=lambda _: not a.queue)
    assert got(a, "sent") == [key(f) for f in ask]
    assert not errors(a) and not bench.m.fault


def test_really_competes_for_the_bus():
    """In the scenario that also runs on the RTL, the chip starts within a
    quarter bit of a stronger identifier, stops when it loses, and then
    acknowledges the frame that won."""
    bench, _ = d.scenario()
    bus = bench.devices[0].log
    txd = [(t, p >> 1 & 1) for t, p in bench.pads]
    falls = [t for (_, a), (t, b) in zip(txd, txd[1:]) if a and not b]
    starts = [t for (t0, _), (t, level) in zip(bus, bus[1:]) if not level and t - t0 > 10 * 10 * d.TQ]
    lost = [s for s in starts[1:-1] if any(abs(t - s) < 50 for t in falls)]
    assert lost
    for s in lost:
        end = starts[starts.index(s) + 1]
        assert any(s + 5000 < t < end - 1000 for t in falls)
