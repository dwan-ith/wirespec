from wirespec import compiler, isa, monitor
from wirespec.model import Machine, Rule, Trigger


def test_rule_packing_roundtrip():
    rule = Rule(
        "all_fields",
        Trigger(0x81, "fall"),
        exp_mask=0x42,
        exp_pol="rise",
        win_min=17,
        win_max=4095,
        mode="edge",
        qual_mask=0x24,
        qual_val=0x24,
        pre_mask=0x18,
        pre_val=0x10,
        pre_delay=3,
        action="halt",
        index=3,
        enabled=True,
        chain_next=True,
        handoff_only=True,
        stage=5,
    )
    words = monitor.pack_rule(rule)
    assert len(words) == 4
    out = monitor.unpack_rule(words, index=3)
    assert out.trigger.mask == 0x81
    assert out.trigger.edge == "fall"
    assert out.exp_mask == 0x42
    assert out.exp_pol == "rise"
    assert (out.win_min, out.win_max) == (17, 4095)
    assert (out.qual_mask, out.qual_val) == (0x24, 0x24)
    assert (out.pre_mask, out.pre_val, out.pre_delay) == (0x18, 0x10, 3)
    assert out.action == "halt"
    assert out.chain_next
    assert out.handoff_only
    assert out.stage == 5
    assert out.enabled


def test_unused_rule_slots_are_disabled():
    words = monitor.pack_rules([], count=8)
    assert len(words) == 32
    rules = monitor.unpack_rules(words, count=8)
    assert all(not rule.enabled for rule in rules)


def test_monitor_rejects_a_short_bit():
    text = """
device bad {
  pin tx out idle 1
  program {
    drive tx 0
    wait 10
    drive tx 1
    wait 10
    halt
  }
  contract {
    width: when fall(tx) expect rise(tx) within 100..100
  }
}
"""
    comp = compiler.compile_text(text)
    machine = Machine(comp.program, comp.pins, comp.rules)
    result = machine.run(200)
    assert result.failures, "a 10-cycle bit must not satisfy a 100-cycle contract"
    assert result.failures[0].kind == "early"


def test_monitor_accepts_the_same_bit_when_the_contract_matches():
    text = """
device good {
  pin tx out idle 1
  program {
    drive tx 0
    wait 10
    drive tx 1
    wait 10
    halt
  }
  contract {
    width: when fall(tx) expect rise(tx) within 0..20
  }
}
"""
    comp = compiler.compile_text(text)
    machine = Machine(comp.program, comp.pins, comp.rules)
    result = machine.run(200)
    assert not result.failures, result.failures


def test_monitor_chain_restarts_on_the_next_frame():
    comp = compiler.compile_file("examples/uart_tx.ws")
    machine = Machine(comp.program, comp.pins, comp.rules)
    result = machine.run(20_000)
    assert not result.failures
    assert result.halted
