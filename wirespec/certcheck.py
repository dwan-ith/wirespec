"""Independent checker for WireSpec timing certificates.

The checker is deliberately separate from the compiler.  It consumes only

* the emitted 24-bit instruction words,
* the certificate (a list of claimed events and rules),
* the public ISA and rule layouts,

and re-derives the schedule.  For a frame it verifies the exact nine-instruction
deadline block and proves, with Z3, that the block lands on the claimed cycle.
For a free-form program it verifies that every claimed action really is the
instruction it says it is.

It is a bounded checker: it proves the frame scheduler, not arbitrary loops.
That boundary is stated in the writeup.
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from typing import Any

from . import isa

try:  # Z3 is optional at import time so the CLI can still print certificates.
    from z3 import If, Int, Solver, sat, unsat
except Exception:  # pragma: no cover - exercised only without z3 installed
    If = Int = Solver = None
    sat = unsat = None


SCHED_CONST = 8
FRAME_MIN_GAP = 10
FRAME_OFFSET = 11
BASE_REG = 7
NOW_REG = 5
DELTA_REG = 6
CONST_REG = 4


@dataclass
class CheckResult:
    errors: list[str] = field(default_factory=list)
    checks: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.errors

    def error(self, message: str) -> None:
        self.errors.append(message)

    def check(self, message: str) -> None:
        self.checks.append(message)


def _sha(words: list[int]) -> str:
    data = "\n".join(f"{w:06x}" for w in words).encode()
    return hashlib.sha256(data).hexdigest()


def _is_op(word: int, op: int) -> bool:
    return ((word >> 18) & 0x3F) == op


def _rd(word: int) -> int:
    return (word >> 15) & 0x7


def _rs(word: int) -> int:
    return (word >> 12) & 0x7


def _imm(word: int) -> int:
    return word & 0xFFF


def _imm15(word: int) -> int:
    return word & 0x7FFF


def _decode(word: int) -> tuple[int, int, int, int]:
    return isa.decode(word)


def _check_op(words: list[int], at: int, spec: tuple, what: str, result: CheckResult) -> bool:
    op, rd, rs, imm = spec
    if at < 0 or at >= len(words):
        result.error(f"{what}: pc {at} is outside the program")
        return False
    word = words[at]
    if not _is_op(word, op):
        result.error(f"{what}: pc {at} is {isa.disasm(word)}, expected opcode {op}")
        return False
    if rd is not None and _rd(word) != rd:
        result.error(f"{what}: pc {at} wrong rd")
        return False
    if rs is not None and _rs(word) != rs:
        result.error(f"{what}: pc {at} wrong rs")
        return False
    if imm is not None:
        got = _imm15(word) if op == isa.LI else _imm(word)
        if got != imm:
            result.error(f"{what}: pc {at} immediate {got}, certificate says {imm}")
            return False
    return True


def _check_sched(words: list[int], addr: int, result: CheckResult) -> bool:
    """The shared deadline routine: TIME; SUB; SUB; SUB; JC ret; JZ ret; DLYR; ret: RET."""
    ret = addr + 7
    expect = [
        (isa.TIME, NOW_REG, None, None),
        (isa.SUB, NOW_REG, BASE_REG, None),
        (isa.SUB, DELTA_REG, NOW_REG, None),
        (isa.SUB, DELTA_REG, CONST_REG, None),
        (isa.JC, None, None, ret),
        (isa.JZ, None, None, ret),
        (isa.DLYR, DELTA_REG, None, None),
        (isa.RET, None, None, None),
    ]
    for offset, spec in enumerate(expect):
        if not _check_op(words, addr + offset, spec, "scheduler", result):
            return False
    result.check(f"scheduler routine at pc {addr}..{ret} matches")
    return True


def _check_block(words: list[int], event: dict, sched: int, result: CheckResult) -> None:
    pc = event["pc"]
    if pc < 2 or pc >= len(words):
        result.error(f"event pc {pc} is outside the program")
        return
    what = f"event {event['time']}"
    if not _check_op(words, pc - 2, (isa.LI, DELTA_REG, None, event["target"]), what, result):
        return
    if not _check_op(words, pc - 1, (isa.CALL, None, None, sched), what, result):
        return
    if not _is_op(words[pc], isa.SETP):
        result.error(f"{what}: pc {pc} is not setp")
        return
    if _imm(words[pc]) != event["shadow"]:
        result.error(
            f"{what}: setp shadow 0x{_imm(words[pc]):02x}, certificate says 0x{event['shadow']:02x}"
        )
        return
    result.check(f"{what}: deadline block at pc {pc - 2}..{pc} matches")


def _z3_block(target: int, result: CheckResult) -> None:
    if Solver is None:
        result.error("z3 is not installed; cannot prove the deadline algebra")
        return
    t, base, T = Int("t"), Int("base"), Int("T")
    r6 = T - (t - base) - SCHED_CONST
    drive = If(r6 < 0, t + 6, If(r6 == 0, t + 7, t + 7 + r6))
    event_cycle = drive + 1
    solver = Solver()
    solver.add(T == target)
    solver.add(T - (t - base) >= SCHED_CONST - 1)
    solver.add(event_cycle != base + T)
    if solver.check() == unsat:
        result.check(f"z3: T={target} lands exactly at base+T")
    else:
        result.error(f"z3: deadline algebra does not hold for T={target}")


def _pin_edges(cert: dict) -> dict[str, list[tuple[int, str]]]:
    meta = {pin["name"]: pin for pin in cert["pins"]}
    current = {name: pin["idle"] for name, pin in meta.items()}
    edges: dict[str, list[tuple[int, str]]] = {name: [] for name in meta}
    for event in cert["events"]:
        for name, value in event["pins"].items():
            before = current[name]
            after = value
            if before != after:
                edges[name].append((event["time"], "rise" if after else "fall"))
                current[name] = after
    return edges


def _check_rules(cert: dict, result: CheckResult) -> None:
    edges = _pin_edges(cert)
    for rule in cert["rules"]:
        if not rule.get("enabled", True):
            continue
        trig_mask = rule["trigger_mask"]
        pins = [name for name, pin in ((p["name"], p) for p in cert["pins"]) if trig_mask & (1 << pin["index"])]
        if not pins:
            result.error(f"rule {rule['name']}: trigger mask 0x{trig_mask:02x} selects no pin")
            continue
        exp_mask = rule["exp_mask"]
        exp_pins = [name for name, pin in ((p["name"], p) for p in cert["pins"]) if exp_mask & (1 << pin["index"])]
        if not exp_pins:
            result.error(f"rule {rule['name']}: expectation mask 0x{exp_mask:02x} selects no pin")
            continue
        matched = False
        for name in pins:
            seq = edges.get(name, [])
            if rule["mode"] == "edge":
                for (t0, e0), (t1, e1) in zip(seq, seq[1:]):
                    if rule["trigger_edge"] != "change" and e0 != rule["trigger_edge"]:
                        continue
                    if rule["exp_pol"] == "change":
                        pass
                    elif e1 != rule["exp_pol"]:
                        continue
                    delta = t1 - t0
                    if rule["win_min"] <= delta <= rule["win_max"]:
                        matched = True
                        break
                if matched:
                    break
            else:
                level = 1 if rule["exp_pol"] == "high" else 0
                for t0, e0 in seq:
                    if rule["trigger_edge"] != "change" and e0 != rule["trigger_edge"]:
                        continue
                    ok = True
                    for event in cert["events"]:
                        if t0 <= event["time"] <= t0 + rule["win_max"]:
                            if name in event["pins"] and event["pins"][name] != level:
                                ok = False
                                break
                    if ok:
                        matched = True
                        break
                if matched:
                    break
        if not matched:
            if rule["mode"] == "edge":
                result.error(
                    f"rule {rule['name']}: no adjacent {rule['trigger_edge']}->{rule['exp_pol']} "
                    f"edge pair within {rule['win_min']}..{rule['win_max']}"
                )
            else:
                result.error(
                    f"rule {rule['name']}: no {rule['exp_pol']} hold of {rule['win_min']}..{rule['win_max']} after a {rule['trigger_edge']}"
                )
        else:
            result.check(f"rule {rule['name']}: satisfiable by the certified frame")


def check_certificate(cert: dict, *, use_z3: bool = True) -> CheckResult:
    result = CheckResult()
    words = [int(w) & isa.WORD_MASK for w in cert.get("words", [])]
    if not words:
        result.error("certificate has no words")
        return result
    if len(words) > isa.CODE_WORDS:
        result.error(f"program is {len(words)} words, image is {isa.CODE_WORDS}")
    if _sha(words) != cert.get("sha256"):
        result.error("sha256 does not match the words")
        return result
    result.check(f"sha256 matches {len(words)} emitted words")

    kind = cert.get("kind")
    if kind == "frame":
        scheduler = cert.get("scheduler", {})
        if scheduler.get("offset") != FRAME_OFFSET:
            result.error("certificate offset is not the checker's offset")
        if scheduler.get("min_gap") != FRAME_MIN_GAP:
            result.error("certificate min_gap is not the checker's min_gap")
        events = cert.get("events", [])
        if not events:
            result.error("frame certificate has no events")
        if scheduler.get("const") != SCHED_CONST:
            result.error("certificate const is not the checker's scheduler constant")
        # The constant register must be loaded with 8 before the first block.
        first_pc = events[0]["pc"] if events else 0
        found_const = False
        for index in range(0, max(0, first_pc - 2)):
            word = words[index]
            if _is_op(word, isa.LI) and _rd(word) == CONST_REG and _imm15(word) == SCHED_CONST:
                found_const = True
        if not found_const:
            result.error("constant register r4 is not loaded with 8 before the frame")
        else:
            result.check("r4 is loaded with the deadline constant 8")

        # Every event block calls the same routine; check it once.
        sched = None
        if events and 1 <= events[0]["pc"] - 1 < len(words) and _is_op(words[events[0]["pc"] - 1], isa.CALL):
            sched = _imm(words[events[0]["pc"] - 1])
            if sched < first_pc:
                result.error(f"scheduler routine at pc {sched} overlaps the frame")
                sched = None
            elif not _check_sched(words, sched, result):
                sched = None
        elif events:
            result.error("first event does not call the scheduler routine")

        previous_time = -1
        for i, event in enumerate(events):
            if event["time"] < 0:
                result.error(f"event {i}: negative time")
            if event["time"] - previous_time < FRAME_MIN_GAP and i > 0:
                result.error(
                    f"event {i}: gap {event['time'] - previous_time} is below {FRAME_MIN_GAP}"
                )
            if event["target"] != event["time"] + FRAME_OFFSET:
                result.error(
                    f"event {i}: target {event['target']} is not time+{FRAME_OFFSET}"
                )
            if sched is not None:
                _check_block(words, event, sched, result)
            if use_z3:
                _z3_block(event["target"], result)
            previous_time = event["time"]

        if events:
            base_pc = None
            for index, word in enumerate(words):
                if _is_op(word, isa.TIME) and _rd(word) == BASE_REG:
                    base_pc = index
                    break
            if base_pc is None:
                result.error("no TIME r7 base read")
            else:
                # Straight-line code from the base read to the first CALL, then
                # the routine's TIME one cycle later.
                call_pc = events[0]["pc"] - 1
                multi = (isa.JMP, isa.JZ, isa.JNZ, isa.JC, isa.CALL, isa.RET,
                         isa.DLYI, isa.DLYR, isa.WAITP, isa.HALT)
                ok_path = all(
                    not any(_is_op(words[k], op) for op in multi)
                    for k in range(base_pc, call_pc)
                )
                if not ok_path:
                    result.error("code between the base read and the first event is not straight-line")
                first_time = call_pc - base_pc + 1
                slack = events[0]["target"] - first_time
                if slack < SCHED_CONST - 1:
                    result.error(
                        f"first event is infeasible: target-now={slack}, need at least {SCHED_CONST - 1}"
                    )
                else:
                    result.check("first event is inside the scheduler's feasible range")
        _check_rules(cert, result)
    elif kind == "program":
        for action in cert.get("actions", []):
            pc = action["pc"]
            if pc >= len(words):
                result.error(f"action pc {pc} is outside the program")
                continue
            word = words[pc]
            op = _decode(word)[0]
            if op not in (isa.SETP, isa.SET1, isa.CLR1, isa.TOG1):
                result.error(f"action pc {pc} is not a pin-write instruction")
                continue
            name = action["pin"]
            pin = next((p for p in cert["pins"] if p["name"] == name), None)
            if pin is None:
                result.error(f"action pc {pc}: unknown pin {name}")
                continue
            bit = 1 << pin["index"]
            imm = _imm(word)
            if op in (isa.SET1, isa.CLR1, isa.TOG1) and (imm & bit) == 0:
                result.error(f"action pc {pc}: mask 0x{imm:02x} does not select {name}")
            result.check(f"action pc {pc}: pin {name} matches the emitted instruction")
    else:
        result.error(f"unknown certificate kind {kind!r}")
    return result
