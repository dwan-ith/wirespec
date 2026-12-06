from wirespec import compiler
from wirespec.model import Machine


def test_uart_frame_compiles_and_matches_contract():
    comp = compiler.compile_file("examples/uart_tx.ws")
    assert len(comp.rules) >= 4
    assert len(comp.program.words) <= 128

    machine = Machine(comp.program, comp.pins, comp.rules)
    result = machine.run(20_000)

    assert result.halted, (result.cycles, result.fault)
    assert not result.failures, result.failures
    assert not (result.fault & 0x1), "wait timeout"
    assert not (result.fault & 0x4), "monitor failure"

    changes = [(e.cycle, (e.pins >> comp.pins[0].index) & 1) for e in result.events if e.kind == "edge"]
    # The first edge is the idle setup emitted by the preamble; the monitor is
    # disabled for it.  The frame itself starts at the following fall.
    frame = changes[1:]
    assert len(frame) == 6, changes
    assert [value for _cycle, value in frame] == [0, 1, 0, 1, 0, 1]
    intervals = [b[0] - a[0] for a, b in zip(frame, frame[1:])]
    assert intervals == [434, 434, 2170, 434, 434], intervals
