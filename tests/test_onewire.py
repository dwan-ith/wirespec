"""1-Wire demo, model leg: a protocol the chip has no hardware for.

The same story as tools/demo_onewire.py, run on the reference model with the
Python twin of the testbench device, so it needs no simulator.  The RTL leg
is in test_cosim.py.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_onewire as demo  # noqa: E402
from wirespec import isa, replay  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402
from wirespec.timetravel import Timeline  # noqa: E402


def _run(fixed: bool, hold: int) -> tuple[isa.Program, Timeline, demo.Device]:
    program = isa.assemble(demo.firmware(fixed))
    assert len(program.words) <= isa.IMEM_WORDS
    pins = [Pin(f"p{i}", "io" if i == 0 else "in", idle=1 if i == 0 else 0, index=i) for i in range(8)]
    m = Machine(program, pins, [])
    m.set_external(1)
    dev, ext = demo.Device(hold), 1
    for t in range(400_000):
        if m.halted:
            break
        master_low = bool(m.oe & m.od & 1 and not m.out_shadow & 1)
        level = dev.step(t, master_low)
        if level != ext:
            ext = level
            m.set_external(level)
        m.step()
    assert m.halted
    words = replay.encode(replay.model_record(m))
    assert len(words) <= 64, "must fit the on-chip record"
    return program, Timeline.from_record(program, words), dev


@pytest.mark.parametrize("fixed,hold,ok", [
    (False, demo.HOLD_SLOW, True),
    (False, demo.HOLD_FAST, False),
    (True, demo.HOLD_FAST, True),
    (True, demo.HOLD_SLOW, True),
])
def test_onewire_story_on_the_model(fixed, hold, ok):
    program, tl, dev = _run(fixed, hold)
    assert tl.result.stopped
    assert dev.cmd == 0x33, "device decoded Read ROM"
    presence = [i for i in tl.inputs() if i.kind == "in"][0]
    assert presence.value & 1 == 0, "presence pulse seen"
    assert (demo.received(tl, program) == demo.ROM[:demo.NBYTES]) is ok


def test_sample_point_is_measured_from_the_record_alone():
    """The master's own falling edges are part of the rebuilt state, so the
    record gives each sample's distance from its slot's edge exactly."""
    for fixed, want_us in ((False, 25), (True, 13)):
        _, tl, _ = _run(fixed, demo.HOLD_FAST)
        offs = {o for *_, o in demo.sample_offsets(tl)}
        assert len(offs) == 1
        (off,) = offs
        assert round(off / demo.US) == want_us
        assert (off / demo.US <= demo.SAMPLE_SPEC_US) is fixed


def test_reverse_step_from_bad_bit_reaches_its_slot_edge():
    program, tl, _ = _run(False, demo.HOLD_FAST)
    text = demo.received(tl, program)
    want = demo.ROM[:demo.NBYTES]
    first = next(i for i, (a, b) in enumerate(zip(text, want)) if a != b)
    diff = text[first] ^ want[first]
    bad_bit = (diff & -diff).bit_length() - 1
    culprit, edge, _ = demo.sample_offsets(tl)[8 * first + bad_bit]
    assert "in r2" in tl.instruction(culprit)
    assert "setp 0x00" in tl.instruction(edge)
    # the edge is the latest step before the read where the master pulled low
    pulled = tl.reverse_find(lambda s: (s.oe & 1) and not (s.out_shadow & 1), before=culprit)
    assert pulled is not None and pulled >= edge
