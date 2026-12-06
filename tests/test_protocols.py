from wirespec import compiler
from wirespec.model import Machine


def _run(path, cycles=20_000):
    comp = compiler.compile_file(path)
    machine = Machine(comp.program, comp.pins, comp.rules)
    result = machine.run(cycles)
    return comp, result


def test_i2c_start_and_stop_meet_the_contract():
    comp, result = _run("examples/i2c_start_stop.ws")
    assert result.halted
    assert not result.failures, result.failures
    assert not (result.fault & 0x4)


def test_i2c_monitor_rejects_sda_change_during_scl_high():
    comp, result = _run("examples/i2c_glitch.ws")
    assert result.failures, "the stable rule must flag the glitch"
    assert result.failures[0].kind == "changed"


def test_spi_mode0_meets_the_contract():
    comp, result = _run("examples/spi_mode0.ws")
    assert result.halted
    assert not result.failures, result.failures

    sclk = comp.pins[0].index
    edges = [(e.cycle, (e.pins >> sclk) & 1) for e in result.events if e.kind == "edge"]
    rises = [cycle for cycle, value in edges if value == 1]
    periods = [b - a for a, b in zip(rises, rises[1:])]
    assert periods and all(99 <= p <= 100 for p in periods), periods
