"""The complete low-speed USB mouse (tools/demo_usb_mouse.py) on the model.

The RTL leg is in test_cosim.py and the gate-level leg in test/test.py.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_usb_mouse as demo  # noqa: E402
from wirespec import usb  # noqa: E402

REPORT = bytes([0, demo.MOTION & 0xFF, demo.MOTION >> 8])


def healthy(bus):
    assert not bus.m.halted and bus.m.fault & ~1 == 0      # bit 0: a WAITP timed out, by design
    assert bus.clash == 0                                  # never both ends driving
    assert 2 <= min(bus.turnaround) and max(bus.turnaround) <= 6.5
    assert bus.worst_edge < 0.001                          # of a bit, against a steady clock


@pytest.mark.parametrize("error", [-1.5, 0.0, 1.5])
def test_enumerates(error):
    """1.5% is the most a low-speed host's clock may be off."""
    bus = demo.Bus(error)
    got = demo.enumerate_mouse(bus)
    assert got["device8"] == demo.DEVICE[:8] and got["device"] == demo.DEVICE
    assert got["config9"] == demo.CONFIG[:9] and got["config"] == demo.CONFIG
    assert got["report_desc"] == demo.REPORT_DESC
    assert got["reports"] == [REPORT, REPORT]
    healthy(bus)


@pytest.mark.parametrize("addr", [1, 2, 42, 63, 64, 127])
def test_any_address(addr):
    """The chip works out the CRC5 of its own tokens; 63 and 127 also make the
    host stuff bits into them."""
    bus = demo.Bus()
    assert demo.first_contact(bus, addr) == REPORT
    bus.token("IN", addr ^ 1, 1)
    assert bus.receive() is None
    bus.token("IN", 0, 0)                                  # its old address
    assert bus.receive() is None
    healthy(bus)


def test_repeats_a_packet_whose_ack_was_lost():
    bus = demo.Bus()
    bus.reset()
    assert bus.control_read(0, demo.setup(0x80, 6, 0x0100, 0, 18), lose_ack=True) == demo.DEVICE
    healthy(bus)


def test_every_corrupted_setup_bit_is_ignored_until_repeated():
    good = usb.data_packet("DATA0", demo.GET_DEVICE_8)
    for bit in range(8, len(good), 5):
        bus = demo.Bus()
        bus.reset()
        assert bus.write("SETUP", 0, demo.GET_DEVICE_8, 0, spoil=bit) == 2, bit
        assert bus.read(0, 0, 1) == demo.DEVICE[:8]


def test_nak_stall_and_short_reads():
    bus = demo.Bus(motion=0)
    bus.reset()
    assert bus.read(0, 1, 0) == "NAK"                      # the mouse is not moving
    bus.m.host_data = demo.MOTION
    assert bus.read(0, 1, 0) == REPORT
    assert bus.control_read(0, demo.setup(0x80, 6, 0x0300, 0, 255)) == "STALL"   # no strings
    assert bus.control_read(0, demo.setup(0x80, 0, 0, 0, 2)) == b"\0\0"          # and it recovers
    # a host that allows more than there is, and one that wants an odd amount
    assert bus.control_read(0, demo.setup(0x80, 6, 0x0200, 0, 0x1000)) == demo.CONFIG
    assert bus.control_read(0, demo.setup(0x80, 6, 0x0200, 0, 11)) == demo.CONFIG[:11]
    healthy(bus)


def test_bus_reset_returns_it_to_address_0_every_time():
    bus = demo.Bus()
    for _ in range(10):                                    # deeper than the call stack
        assert demo.first_contact(bus) == REPORT
    healthy(bus)
