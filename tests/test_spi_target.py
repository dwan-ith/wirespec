"""SPI peripheral demo, model leg: firmware written after the hardware freeze.

The same story as tools/demo_spi.py, run on the reference model with the
Python twin of the testbench controller.  The RTL leg is in test_cosim.py.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_spi as demo  # noqa: E402
from wirespec import isa  # noqa: E402


def test_firmware_fits():
    for fixed in (False, True):
        assert len(isa.assemble(demo.firmware(fixed)).words) <= isa.IMEM_WORDS


@pytest.mark.parametrize("fixed,half,ok", [
    (False, demo.SLOW, True),
    (False, demo.FAST, False),
    (True, demo.FAST, True),
    (True, demo.SLOW, True),
])
def test_read_id_story_on_the_model(fixed, half, ok):
    r = demo.run_model(fixed, half)
    assert len(r["words"]) <= 64, "must fit the on-chip record"
    assert r["machine"].fault == 0
    assert demo.reply_byte(r["timeline"], r["program"]) == demo.ID
    assert (r["controller"].rx == demo.ID) is ok


@pytest.mark.parametrize("cmd,want", [(demo.READ_STATUS, demo.STATUS), (0x03, 0xFF)])
def test_other_commands(cmd, want):
    """READ STATUS answers; an unknown command leaves MISO idle (high)."""
    assert demo.run_model(True, demo.SLOW, cmd)["controller"].rx == want


def test_bit_timing_from_the_record():
    def timing(fixed):
        r = demo.run_model(fixed, demo.FAST)
        return demo.bit_timing(r["timeline"], r["program"])
    buggy, fixed = timing(False), timing(True)
    assert len(buggy) == len(fixed) == 8
    # buggy: bit 7 is set 17 steps after its falling edge, past the 14-step half period;
    # the record shows the sampling edge had already come (bound, not exact)
    assert buggy[0]["latency"] == 17 and buggy[0]["latency_exact"]
    assert buggy[0]["margin"] <= 0 and not buggy[0]["margin_exact"]
    assert all(b["margin"] > 0 and b["margin_exact"] for b in buggy[1:])
    # fixed: every bit is set before its sampling edge, with an exact margin
    assert all(b["margin"] >= 3 and b["margin_exact"] for b in fixed)


def test_reverse_step_lands_on_the_late_drive():
    r = demo.run_model(False, demo.FAST)
    tl = r["timeline"]
    b = demo.bit_timing(tl, r["program"])[0]
    assert tl.instruction(b["set"]) == "clr1 0x08"
    assert b["set"] - b["fall"] > demo.FAST
