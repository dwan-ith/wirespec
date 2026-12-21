"""Low-speed USB endpoint, model leg, and the USB line coding it is judged by.

The RTL leg is in test_cosim.py and the gate-level leg in test/test.py.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_usb as demo  # noqa: E402
from wirespec import isa, usb  # noqa: E402


def to_bytes(bits):
    return bytes(sum(b << i for i, b in enumerate(bits[k:k + 8])) for k in range(0, len(bits), 8))


def test_line_coding_matches_known_packets():
    """The opening of every USB enumeration, as seen in any bus capture."""
    assert to_bytes(usb.token("SETUP", 0, 0)) == bytes.fromhex("2d0010")
    assert to_bytes(usb.data_packet("DATA0", bytes.fromhex("8006000100004000"))) == \
        bytes.fromhex("c38006000100004000dd94")
    assert usb.stuff([1] * 7) == [1] * 6 + [0, 1]


def changes(states):
    out, prev = [], usb.J
    for i, s in enumerate(states):
        if s != prev:
            out.append((i * 100, s))
            prev = s
    return out


def test_decoder_round_trip_and_rejections():
    good = usb.data_packet("DATA0", bytes([0xFF, 0xFF, 0x00]))
    assert usb.decode(changes(usb.line_states(good)), 100)["data"] == bytes([0xFF, 0xFF, 0x00])
    for i in range(len(good)):               # every single wrong bit is caught
        bad = good[:i] + [1 - good[i]] + good[i + 1:]
        try:
            assert usb.decode(changes(usb.line_states(bad)), 100).get("data") is None
        except usb.UsbError:
            pass


def check(r, addr_ok=True):
    marks = r["host"]["marks"]
    got, turnaround = demo.reply(r["pads"], marks)
    assert got["pid"] == "DATA0" and got["data"] == demo.REPORT
    assert 2 <= turnaround <= 6.5
    return got


@pytest.mark.parametrize("error", [-1.5, 0.0, 1.5])
def test_answers_in_token(error):
    r = demo.run_model(error)
    assert len(r["program"].words) <= isa.IMEM_WORDS
    assert r["machine"].fault == 0 and r["clash"] == 0
    assert len(r["words"]) <= 64
    check(r)


def test_ignores_everything_not_addressed_to_it():
    r = demo.run_model()
    marks = r["host"]["marks"]
    # no drive after the other device's token, nor after the ACK
    tl = r["timeline"]
    driving = [s for s in range(tl.end) if tl.at(s).oe & 3]
    assert driving and marks["idle"] < driving[0] and driving[-1] < marks["ack"]
    # and a chip built for another endpoint stays silent throughout
    silent = demo.run_model(endp=2)
    assert not any(silent["timeline"].at(s).oe for s in range(silent["timeline"].end))


def test_other_addresses_and_reports():
    for addr, report in ((1, b"\x00\x00\x00"), (4, b"\x07\x7f\x80")):
        prog = isa.assemble(demo.firmware(addr, 1, report))
        assert len(prog.words) <= isa.IMEM_WORDS


def test_sampling_points_from_the_record():
    r = demo.run_model()
    phases = demo.sample_phases(r["timeline"], r["program"])
    assert [len(p) for p in phases][:2] == [12, 24]
    assert all(0.3 < x < 0.7 for p in phases for x in p)
