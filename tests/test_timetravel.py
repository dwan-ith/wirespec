"""Time-travel debugger over the replay record (model leg).

The same UART-receive story as tools/demo_uart_rx.py, run on the reference
model so it needs no simulator: the buggy receiver works against an exact
sender, fails against a 3% slow one, and the debugger walks back from the bad
byte to the IN that read the wrong bit.  The RTL leg is in test_cosim.py.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import demo_uart_rx as demo  # noqa: E402
from wirespec import isa, replay  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402
from wirespec.timetravel import Timeline  # noqa: E402


def _run(fixed: bool, error_pct: float) -> tuple[isa.Program, Timeline]:
    program = isa.assemble(demo.firmware(fixed, len(demo.MESSAGE)))
    _, waveform, _, _ = demo.sender(demo.MESSAGE, error_pct)
    changes = dict(waveform)
    m = Machine(program, [Pin(f"p{i}", "in", idle=1 if i == 0 else 0, index=i) for i in range(8)], [])
    m.set_external(0x01)
    for step in range(200_000):
        if m.halted:
            break
        if step in changes:
            m.set_external(changes[step])
        m.step()
    assert m.halted
    words = replay.encode(replay.model_record(m))
    return program, Timeline.from_record(program, words)


def _received(program: isa.Program, tl: Timeline) -> bytes:
    got = program.labels["got"]
    out, step = [], -1
    while (step := tl.forward_find(lambda s: s.pc == got, after=step)) is not None:
        out.append(tl.at(step).regs[1] & 0xFF)
    return bytes(out)


@pytest.mark.parametrize("fixed,error,ok", [(False, 0.0, True), (False, -3.0, False), (True, -3.0, True)])
def test_uart_story_on_the_model(fixed, error, ok):
    program, tl = _run(fixed, error)
    assert tl.result.stopped
    assert (_received(program, tl) == demo.MESSAGE) is ok


def test_reverse_queries_find_the_bad_read():
    program, tl = _run(False, -3.0)
    text = _received(program, tl)
    first = next(i for i, (a, b) in enumerate(zip(text, demo.MESSAGE)) if a != b)
    got = program.labels["got"]
    visits, step = [], -1
    while (step := tl.forward_find(lambda s: s.pc == got, after=step)) is not None:
        visits.append(step)
    end = visits[first]
    reads = [i for i in tl.inputs() if i.kind == "in" and i.cycle < end][-8:]
    assert len(reads) == 8
    diff = text[first] ^ demo.MESSAGE[first]
    bad_bit = (diff & -diff).bit_length() - 1
    culprit = reads[bad_bit]
    assert culprit.value & 1 == (text[first] >> bad_bit) & 1
    # A reverse watchpoint on r2 stops on that IN, unless the read left r2
    # unchanged (same value as before), in which case there is no write.
    changed = tl.at(culprit.cycle).regs[2] != tl.before(culprit.cycle).regs[2]
    if changed:
        assert tl.last_write(2, before=culprit.cycle + 1) == culprit.cycle
    assert "in r2" in tl.instruction(culprit.cycle)
    # reverse_find and forward_find agree on a unique state
    step = tl.reverse_find(lambda s: s.pc == got, before=tl.end)
    assert step == visits[-1]


def test_vcd_export():
    program, tl = _run(True, 0.0)
    (ROOT / "build").mkdir(exist_ok=True)
    path = ROOT / "build" / "test_timetravel.vcd"
    tl.to_vcd(str(path), extra={"rx_line": [(0, 1), (300, 0)]})
    text = path.read_text()
    assert "$enddefinitions" in text and " rx_line " in text and " r1 " in text
    assert f"#{tl.end}" in text or f"#{tl.end - 1}" in text
