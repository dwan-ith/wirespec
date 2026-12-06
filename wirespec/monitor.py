"""Packing and unpacking of Temporal Contract Monitor (TCM) rules.

Each rule is 96 bits, stored as four 24-bit words.  The layout is shared by the
Python monitor model and the RTL; ``tests/test_monitor.py`` checks a round trip
for every field.

word 0:  [23] en  [22:21] mode  [20:19] trig_edge  [18:11] trig_mask
         [10:9] action  [8:5] pre_delay  [4:0] reserved
word 1:  [23:21] exp_pol  [20:13] exp_mask  [12] qual_en  [11] qual_pol
         [10:3] qual_mask  [2:0] reserved
word 2:  [23:16] qual_val  [15:8] pre_mask  [7:0] pre_val
word 3:  [23:12] win_min  [11:0] win_max
"""

from __future__ import annotations

from typing import Sequence

from . import isa
from .model import Rule, Trigger

MODE_BITS = {"edge": 0, "hold": 1, "end": 2}
TRIG_BITS = {"change": 0, "rise": 1, "fall": 2}
EXP_BITS = {"low": 0, "high": 1, "rise": 2, "fall": 3, "change": 4, "stable": 5}
ACTION_BITS = {"flag": 0, "halt": 1, "irq": 2}
INV_MODE = {v: k for k, v in MODE_BITS.items()}
INV_TRIG = {v: k for k, v in TRIG_BITS.items()}
INV_EXP = {v: k for k, v in EXP_BITS.items()}
INV_ACTION = {v: k for k, v in ACTION_BITS.items()}


def _field(value: int, lo: int, hi: int) -> int:
    width = hi - lo + 1
    if value < 0 or value >= (1 << width):
        raise ValueError(f"value {value} does not fit bits {lo}..{hi}")
    return value << lo


def pack_rule(rule: Rule) -> tuple[int, int, int, int]:
    trig = TRIG_BITS[rule.trigger.edge]
    exp = EXP_BITS[rule.exp_pol]
    mode = MODE_BITS[rule.mode]
    action = ACTION_BITS[rule.action]
    qual_en = 1 if rule.qual_mask else 0
    qual_pol = 1 if (rule.qual_val & rule.qual_mask) == rule.qual_mask else 0
    w0 = (
        _field(1 if rule.enabled else 0, 23, 23)
        | _field(mode, 21, 22)
        | _field(trig, 19, 20)
        | _field(rule.trigger.mask & 0xFF, 11, 18)
        | _field(action, 9, 10)
        | _field(rule.pre_delay & 0xF, 5, 8)
        | _field(1 if rule.chain_next else 0, 4, 4)
        | _field(0 if rule.stage is None else 1, 3, 3)
        | _field(0 if rule.stage is None else rule.stage & 0x7, 0, 2)
    )
    w1 = (
        _field(exp, 21, 23)
        | _field(rule.exp_mask & 0xFF, 13, 20)
        | _field(qual_en, 12, 12)
        | _field(qual_pol, 11, 11)
        | _field(rule.qual_mask & 0xFF, 3, 10)
    )
    w2 = (
        _field(rule.qual_val & 0xFF, 16, 23)
        | _field(rule.pre_mask & 0xFF, 8, 15)
        | _field(rule.pre_val & 0xFF, 0, 7)
    )
    w3 = _field(rule.win_min & 0xFFF, 12, 23) | _field(rule.win_max & 0xFFF, 0, 11)
    return w0 & isa.WORD_MASK, w1 & isa.WORD_MASK, w2 & isa.WORD_MASK, w3 & isa.WORD_MASK


def unpack_rule(words: Sequence[int], index: int = 0) -> Rule:
    if len(words) != 4:
        raise ValueError("a rule is four words")
    w0, w1, w2, w3 = (w & isa.WORD_MASK for w in words)
    en = (w0 >> 23) & 1
    mode = INV_MODE[(w0 >> 21) & 0x3]
    trig = INV_TRIG[(w0 >> 19) & 0x3]
    trig_mask = (w0 >> 11) & 0xFF
    action = INV_ACTION[(w0 >> 9) & 0x3]
    pre_delay = (w0 >> 5) & 0xF
    chain_next = bool((w0 >> 4) & 1)
    stage = ((w0 >> 0) & 0x7) if ((w0 >> 3) & 1) else None
    exp = INV_EXP[(w1 >> 21) & 0x7]
    exp_mask = (w1 >> 13) & 0xFF
    qual_en = (w1 >> 12) & 1
    qual_pol = (w1 >> 11) & 1
    qual_mask = ((w1 >> 3) & 0xFF) if qual_en else 0
    qual_val = (w2 >> 16) & 0xFF if qual_en else 0
    if qual_en and qual_pol:
        qual_val |= qual_mask
    pre_mask = (w2 >> 8) & 0xFF
    pre_val = w2 & 0xFF
    win_min = (w3 >> 12) & 0xFFF
    win_max = w3 & 0xFFF
    return Rule(
        name=f"rule{index}",
        trigger=Trigger(trig_mask, trig),
        exp_mask=exp_mask,
        exp_pol=exp,
        win_min=win_min,
        win_max=win_max,
        mode=mode,
        qual_mask=qual_mask,
        qual_val=qual_val,
        pre_mask=pre_mask,
        pre_val=pre_val,
        pre_delay=pre_delay,
        action=action,
        index=index,
        enabled=bool(en),
        chain_next=chain_next,
        handoff_only=stage is not None and stage > 0,
        stage=stage,
    )


def pack_rules(rules: Sequence[Rule], count: int = isa.RULE_COUNT) -> list[int]:
    words: list[int] = []
    for index in range(count):
        if index < len(rules):
            words.extend(pack_rule(rules[index]))
        else:
            words.extend([0, 0, 0, 0])
    return words


def unpack_rules(words: Sequence[int], count: int = isa.RULE_COUNT) -> list[Rule]:
    if len(words) != 4 * count:
        raise ValueError(f"expected {4 * count} words, got {len(words)}")
    rules = [unpack_rule(words[4 * i : 4 * i + 4], i) for i in range(count)]
    return rules
