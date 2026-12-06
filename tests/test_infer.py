from wirespec import compiler, infer
from wirespec.model import Machine


def _capture():
    comp = compiler.compile_file("examples/uart_tx.ws")
    machine = Machine(comp.program, comp.pins, comp.rules)
    result = machine.run(20_000)
    return comp, result


def test_trace_infers_a_contract_that_accepts_the_original():
    comp, result = _capture()
    trace = infer.trace_from_result(result, [pin.name for pin in comp.pins])
    inferred = infer.infer_from_trace(trace, tolerance=0)
    assert len(inferred.rules) == 5, [(r.name, r.trigger.edge, r.exp_pol) for r in inferred.rules]

    replay = Machine(inferred.program, inferred.pins, inferred.rules)
    replay_result = replay.run(20_000)
    assert replay_result.halted
    assert not replay_result.failures, replay_result.failures

    original = [(e.cycle, e.pins) for e in result.events if e.kind == "edge"][1:]
    replayed = [(e.cycle, e.pins) for e in replay_result.events if e.kind == "edge"][1:]
    original_intervals = [b[0] - a[0] for a, b in zip(original, original[1:])]
    replayed_intervals = [b[0] - a[0] for a, b in zip(replayed, replayed[1:])]
    assert original_intervals == replayed_intervals == [434, 434, 2170, 434, 434]


def test_inferred_monitor_rejects_a_faulty_emulator():
    comp, result = _capture()
    trace = infer.trace_from_result(result, [pin.name for pin in comp.pins])
    inferred = infer.infer_from_trace(trace, tolerance=0)

    # A different, buggy device: the long run of zeros is shortened.
    text = open("examples/uart_tx.ws", encoding="utf-8").read().replace("@ 7*BIT", "@ 7*BIT - 5")
    faulty = compiler.compile_text(text)
    machine = Machine(faulty.program, inferred.pins, inferred.rules)
    result = machine.run(20_000)
    assert result.failures, "the inferred monitor must reject the shortened bit"
