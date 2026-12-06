from wirespec import isa
from wirespec.model import Machine, Pin, Rule, Trigger


def _pins():
    return [Pin("p0", "out", 0, False, 0)]


def test_toggle_timing():
    program = isa.assemble(
        [
            "li r0, 1",
            "loop:",
            "setp 0x01",
            "setm 0x01",
            "dlyi 2",
            "setp 0x00",
            "dlyi 2",
            "jmp loop",
        ]
    )
    m = Machine(program, _pins())
    result = m.run(40, stop_when=lambda x: x.cycle >= 12)
    changes = [(e.cycle, (e.pins & 1)) for e in result.events if e.kind == "edge"]
    assert changes == [(3, 1), (6, 0), (10, 1)], changes


def test_monitor_edge_pass_and_fail():
    program = isa.assemble(
        [
            "li r0, 1",
            "setp 0x01",
            "setm 0x01",
            "dlyi 3",
            "setp 0x00",
            "dlyi 3",
            "setp 0x01",
            "setm 0x01",
            "halt",
        ]
    )
    good = Rule("fall_after_rise", Trigger(1, "rise"), 1, "fall", 2, 5)
    m = Machine(program, _pins(), [good])
    result = m.run(30)
    assert not result.failures, result.failures

    bad = Rule("too_early", Trigger(1, "rise"), 1, "fall", 5, 6)
    m = Machine(program, _pins(), [bad])
    result = m.run(30)
    assert result.failures and result.failures[0].kind == "early"


def test_monitor_hold():
    program = isa.assemble(
        [
            "setp 0x01",
            "setm 0x01",
            "dlyi 3",
            "setp 0x00",
            "dlyi 1",
            "halt",
        ]
    )
    rule = Rule("hold_high", Trigger(1, "rise"), 1, "high", 0, 2, mode="hold")
    m = Machine(program, _pins(), [rule])
    result = m.run(20)
    assert not result.failures, result.failures


def test_waitp_success():
    program = isa.assemble(
        [
            "li r1, 1",
            "li r2, 0",
            "waitp r1, r2, 20",
            "halt",
        ]
    )
    m = Machine(program, [Pin("p0", "in", 1, False, 0)])

    def drive(machine):
        if machine.cycle >= 4:
            machine.set_pin(0, 0)

    result = m.run(30, on_cycle=drive)
    assert result.halted
    assert not (result.fault & 1)


def test_waitp_timeout():
    program = isa.assemble(
        [
            "li r1, 1",
            "li r2, 0",
            "waitp r1, r2, 3",
            "halt",
        ]
    )
    m = Machine(program, [Pin("p0", "in", 1, False, 0)])
    result = m.run(30)
    assert result.halted
    assert result.fault & 1
