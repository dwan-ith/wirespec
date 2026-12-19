"""I2C target demo, model leg: firmware written after the hardware freeze.

The same story as tools/demo_i2c.py, run on the reference model with the
Python twin of the testbench controller, so it needs no simulator.  The RTL
leg is in test_cosim.py.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_i2c as demo  # noqa: E402
from wirespec import isa  # noqa: E402


def test_firmware_fits():
    for fixed in (False, True):
        assert len(isa.assemble(demo.firmware(fixed)).words) <= isa.IMEM_WORDS


@pytest.mark.parametrize("fixed,value,clean", [
    (False, demo.GOOD, True),     # bit 7 clear: the bug is invisible
    (False, demo.BAD, False),     # bit 7 set: STOP inside the byte
    (True, demo.BAD, True),
    (True, demo.GOOD, True),
])
def test_read_story_on_the_model(fixed, value, clean):
    r = demo.run_model(fixed, value)
    c, tl = r["controller"], r["timeline"]
    assert len(r["words"]) <= 64, "must fit the on-chip record"
    assert r["machine"].fault == 0
    assert c.nack is None and c.byte == value, "the byte arrives either way"
    assert (c.error is None) is clean
    assert demo.address_received(tl, r["program"]) == demo.ADDR << 1 | 1
    assert [i.value for i in tl.inputs() if i.kind == "host"] == [value]


def test_wrong_address_is_not_acknowledged():
    r = demo.run_model(True, demo.BAD, addr_byte=0x48 << 1 | 1)
    assert r["controller"].nack is not None
    assert demo.drive_changes(r["timeline"]) == [], "target never touched the bus"


def test_stretch_is_measured_from_the_record():
    r = demo.run_model(True, demo.BAD)
    (a, b), = demo.stretches(r["timeline"])
    assert demo.LOOKUP < b - a < demo.LOOKUP + 20
    assert "clr1 0x01" in r["timeline"].instruction(a)


def test_reverse_step_from_bus_error_reaches_the_release():
    r = demo.run_model(False, demo.BAD)
    tl, c = r["timeline"], r["controller"]
    rel, mv = demo.sda_moves_after_release(tl)
    assert "set1 0x01" in tl.instruction(rel)
    assert "set1 0x02" in tl.instruction(mv)
    # the twin runs before each model step, so it sees step mv's change at t = mv + 1
    assert c.error == mv + 1, "controller and replay agree on the step"
    assert demo.sda_moves_after_release(demo.run_model(True, demo.BAD)["timeline"]) is None
