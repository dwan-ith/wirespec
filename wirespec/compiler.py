"""Lower a WireSpec device to WS-24 firmware and TCM rules.

Two lowerings share one source:

* ``program`` / ``frame`` -> WS-24 instruction words;
* ``contract`` / frame -> monitor rule words.

The frame lowering is the interesting one: a timeline is scheduled with an
absolute cycle deadline, so the emitted firmware is independent of the number of
instructions on the path.  The same timeline yields interval rules for the
monitor.  A mismatch between the two is a compiler bug, not a silent pass.
"""

from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from typing import Iterable, Sequence

from . import isa
from . import lang
from .model import Pin, Rule, Trigger


# Frame scheduling.  Each event is `LI r6,T; CALL sched; SETP`, and one shared
# routine does the deadline arithmetic:
#   sched: TIME r5; SUB r5,r7; SUB r6,r5; SUB r6,r4; JC ret; JZ ret; DLYR r6
#   ret:   RET
# From TIME to SETP this is the same eight cycles (plus the delay) as the old
# inline block, so SCHED_CONST is unchanged.  The LI and CALL add two cycles
# between one SETP and the next TIME, so the minimum gap and the offset of the
# first event both grow by two.
SCHED_CONST = 8
FRAME_MIN_GAP = 10
FRAME_OFFSET = FRAME_MIN_GAP + 1


@dataclass
class Action:
    pc: int
    kind: str  # "set", "clear", "toggle"
    pin: str
    value: int
    line: int = 0

    def to_json(self) -> dict:
        return {"pc": self.pc, "kind": self.kind, "pin": self.pin, "value": self.value, "line": self.line}


@dataclass
class Compilation:
    device: lang.Device
    program: isa.Program
    pins: list[Pin]
    rules: list[Rule]
    labels: dict[str, int]
    actions: list[Action]
    oe_mask: int
    od_mask: int
    idle_shadow: int
    warnings: list[str] = field(default_factory=list)
    frame_events: list[dict] = field(default_factory=list)

    @property
    def sha256(self) -> str:
        data = "\n".join(f"{w:06x}" for w in self.program.words).encode()
        return hashlib.sha256(data).hexdigest()

    def symbols(self) -> dict[str, int]:
        return dict(self.labels)

    def manifest(self) -> dict:
        return {
            "device": self.device.name,
            "clock_hz": self.device.clock_hz,
            "sha256": self.sha256,
            "pins": [
                {"name": p.name, "index": p.index, "mode": p.mode, "idle": p.idle, "open_drain": p.open_drain}
                for p in self.pins
            ],
            "rules": [
                {
                    "index": r.index,
                    "name": r.name,
                    "trigger_mask": r.trigger.mask,
                    "trigger_edge": r.trigger.edge,
                    "exp_mask": r.exp_mask,
                    "exp_pol": r.exp_pol,
                    "mode": r.mode,
                    "window": [r.win_min, r.win_max],
                    "qual": [r.qual_mask, r.qual_val],
                    "pre": [r.pre_mask, r.pre_val, r.pre_delay],
                    "action": r.action,
                }
                for r in self.rules
            ],
            "actions": [a.to_json() for a in self.actions],
            "words": self.program.words,
        }

    def certificate(self) -> dict:
        return {
            "version": 1,
            "kind": "frame" if self.frame_events else "program",
            "device": self.device.name,
            "clock_hz": self.device.clock_hz,
            "sha256": self.sha256,
            "scheduler": {
                "base_reg": 7,
                "now_reg": 5,
                "delta_reg": 6,
                "const_reg": 4,
                "const": SCHED_CONST,
                "offset": FRAME_OFFSET,
                "min_gap": FRAME_MIN_GAP,
            },
            "pins": [
                {"name": p.name, "index": p.index, "idle": p.idle, "mode": p.mode}
                for p in self.pins
            ],
            "events": self.frame_events,
            "rules": [
                {
                    "index": r.index,
                    "name": r.name,
                    "trigger_mask": r.trigger.mask,
                    "trigger_edge": r.trigger.edge,
                    "exp_mask": r.exp_mask,
                    "exp_pol": r.exp_pol,
                    "mode": r.mode,
                    "win_min": r.win_min,
                    "win_max": r.win_max,
                    "stage": r.stage,
                    "chain_next": r.chain_next,
                    "handoff_only": r.handoff_only,
                    "enabled": r.enabled,
                    "action": r.action,
                }
                for r in self.rules
            ],
            "actions": [a.to_json() for a in self.actions],
            "words": self.program.words,
        }


class _Builder:
    def __init__(self, name: str) -> None:
        self.name = name
        self.words: list[int] = []
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, str, int]] = []
        self.actions: list[Action] = []
        self.lines: list[int] = []
        self.uid = 0

    def emit(self, op: int, rd: int = 0, rs: int = 0, imm: int = 0, line: int = 0) -> int:
        pc = len(self.words)
        self.words.append(isa.encode(op, rd=rd, rs=rs, imm=imm))
        self.lines.append(line)
        return pc

    def raw(self, word: int, line: int = 0) -> int:
        pc = len(self.words)
        self.words.append(word & isa.WORD_MASK)
        self.lines.append(line)
        return pc

    def label(self, name: str, line: int = 0) -> None:
        if name in self.labels:
            raise lang.WireSpecError(f"duplicate label {name}")
        self.labels[name] = len(self.words)

    def unique(self, stem: str) -> str:
        self.uid += 1
        return f"__{stem}_{self.uid}"

    def branch(self, op: int, target: str, line: int = 0) -> int:
        pc = self.emit(op, imm=0, line=line)
        self.fixups.append((pc, target, op))
        return pc

    def action(self, pc: int, kind: str, pin: str, value: int, line: int = 0) -> None:
        self.actions.append(Action(pc=pc, kind=kind, pin=pin, value=value, line=line))

    def finish(self) -> isa.Program:
        for pc, target, op in self.fixups:
            if target not in self.labels:
                raise lang.WireSpecError(f"undefined label {target}")
            addr = self.labels[target]
            if addr >= isa.IMEM_WORDS:
                raise lang.WireSpecError(f"label {target} is outside the instruction image")
            self.words[pc] = isa.encode(op, imm=addr)
        return isa.Program(words=list(self.words), source=self.name, labels=dict(self.labels))


def _mask(device: lang.Device, names: Iterable[str]) -> int:
    value = 0
    for name in names:
        value |= 1 << device.pin_index(name)
    return value


def _all_driven(program: Sequence[lang.Stmt]) -> set[str]:
    out: set[str] = set()
    for stmt in program:
        if isinstance(stmt, (lang.Drive, lang.BitOp)):
            out.add(stmt.pin)
        elif isinstance(stmt, (lang.Loop, lang.Forever, lang.Repeat)):
            out |= _all_driven(stmt.body)
    return out


def _emit_wait(builder: _Builder, cycles: int, line: int = 0, scratch: int = 7) -> int:
    """Emit code that consumes exactly ``cycles`` cycles.

    ``DLYI n`` consumes n cycles.  For long delays we use ``LI scratch, n-1``
    followed by ``DLYR scratch``, which consumes 1 + (n-1) = n cycles.
    """
    if cycles <= 0:
        return 0
    if cycles <= 0xFFF:
        builder.emit(isa.DLYI, imm=cycles, line=line)
    else:
        builder.emit(isa.LI, rd=scratch, imm=min(cycles - 1, 0x7FFF), line=line)
        builder.emit(isa.DLYR, rd=scratch, line=line)
    return cycles


def _emit_set_shadow(builder: _Builder, shadow: int, line: int = 0) -> None:
    builder.emit(isa.SETP, imm=shadow & 0xFF, line=line)


def _emit_preamble(
    builder: _Builder, device: lang.Device, driven: set[str]
) -> tuple[int, int, int]:
    idle = 0
    od = 0
    oe = 0
    for i, pin in enumerate(device.pins):
        if pin.idle:
            idle |= 1 << i
        if pin.open_drain:
            od |= 1 << i
        if pin.mode == "out" or (pin.mode == "io" and pin.name in driven):
            oe |= 1 << i
        if pin.name in driven and pin.mode != "in":
            oe |= 1 << i
    builder.emit(isa.MON, imm=0)
    builder.emit(isa.SETP, imm=idle)
    builder.emit(isa.SETOD, imm=od)
    builder.emit(isa.SETM, imm=oe)
    return idle, od, oe


def _compile_stmts(
    builder: _Builder,
    device: lang.Device,
    stmts: Sequence[lang.Stmt],
    *,
    oe_mask: int,
    scratch: int = 7,
) -> int:
    for stmt in stmts:
        line = stmt.line
        if isinstance(stmt, lang.Label):
            builder.label(stmt.name, line)
        elif isinstance(stmt, lang.Nop):
            builder.emit(isa.NOP, line=line)
        elif isinstance(stmt, lang.Halt):
            builder.emit(isa.HALT, line=line)
        elif isinstance(stmt, lang.Li):
            builder.emit(isa.LI, rd=stmt.rd, imm=int(lang.evaluate(stmt.expr, device.params)) & 0x7FFF, line=line)
        elif isinstance(stmt, lang.Mov):
            builder.emit(isa.MOV, rd=stmt.rd, rs=stmt.rs, line=line)
        elif isinstance(stmt, lang.Alu):
            op = {
                "mov": isa.MOV,
                "add": isa.ADD,
                "sub": isa.SUB,
                "and": isa.AND,
                "or": isa.OR,
                "xor": isa.XOR,
                "cmp": isa.CMP,
            }[stmt.op]
            builder.emit(op, rd=stmt.rd, rs=stmt.rs, line=line)
        elif isinstance(stmt, lang.AluImm):
            value = int(lang.evaluate(stmt.expr, device.params))
            if stmt.op == "addi":
                if value < -2048 or value > 2047:
                    raise lang.WireSpecError(f"line {line}: addi immediate {value} does not fit 12 bits")
                imm = value & 0xFFF
            else:
                if value < 0 or value > 0xFFF:
                    raise lang.WireSpecError(f"line {line}: immediate {value} does not fit 12 bits")
                imm = value
            op = {
                "addi": isa.ADDI,
                "andi": isa.ANDI,
                "ori": isa.ORI,
                "shl": isa.SHL,
                "shr": isa.SHR,
            }[stmt.op]
            if stmt.op in ("shl", "shr") and (value < 0 or value > 15):
                raise lang.WireSpecError(f"line {line}: shift amount {value} is not 0..15")
            builder.emit(op, rd=stmt.rd, imm=imm, line=line)
        elif isinstance(stmt, lang.Drive):
            index = device.pin_index(stmt.pin)
            pc = builder.emit(isa.SET1 if stmt.value else isa.CLR1, imm=1 << index, line=line)
            builder.action(pc, "set" if stmt.value else "clear", stmt.pin, stmt.value, line)
        elif isinstance(stmt, lang.BitOp):
            index = device.pin_index(stmt.pin)
            op = {"set": isa.SET1, "clear": isa.CLR1, "toggle": isa.TOG1}[stmt.op]
            value = 1 if stmt.op == "set" else 0
            pc = builder.emit(op, imm=1 << index, line=line)
            builder.action(pc, stmt.op, stmt.pin, value, line)
        elif isinstance(stmt, lang.Release):
            index = device.pin_index(stmt.pin)
            oe_mask &= ~(1 << index)
            builder.emit(isa.SETM, imm=oe_mask & 0xFF, line=line)
        elif isinstance(stmt, lang.Wait):
            _emit_wait(builder, int(lang.evaluate(stmt.expr, device.params)), line, scratch)
        elif isinstance(stmt, lang.WaitPin):
            builder.emit(
                isa.WAITP,
                rd=stmt.mask_reg,
                rs=stmt.value_reg,
                imm=int(lang.evaluate(stmt.timeout, device.params)) & 0xFFF,
                line=line,
            )
        elif isinstance(stmt, lang.ReadPin):
            index = device.pin_index(stmt.pin)
            builder.emit(isa.IN, rd=stmt.rd, line=line)
            builder.emit(isa.SHR, rd=stmt.rd, imm=index, line=line)
            builder.emit(isa.ANDI, rd=stmt.rd, imm=1, line=line)
        elif isinstance(stmt, lang.Time):
            builder.emit(isa.TIME, rd=stmt.rd, line=line)
        elif isinstance(stmt, lang.Emit):
            builder.emit(isa.EMIT, imm=int(lang.evaluate(stmt.expr, device.params)) & 0xFF, line=line)
        elif isinstance(stmt, lang.Mon):
            builder.emit(isa.MON, imm=int(lang.evaluate(stmt.expr, device.params)) & 0xFF, line=line)
        elif isinstance(stmt, lang.Jump):
            op = {"jmp": isa.JMP, "jz": isa.JZ, "jnz": isa.JNZ, "jc": isa.JC}[stmt.kind]
            builder.branch(op, stmt.target, line)
        elif isinstance(stmt, lang.Loop):
            count = int(lang.evaluate(stmt.count, device.params))
            if count < 0 or count > 0xFFFF:
                raise lang.WireSpecError(f"line {line}: loop count {count} is out of range")
            end = builder.unique("loop_end")
            start = builder.unique("loop_start")
            builder.emit(isa.LI, rd=stmt.reg, imm=count & 0x7FFF, line=line)
            builder.branch(isa.JZ, end, line)
            builder.label(start, line)
            oe_mask = _compile_stmts(builder, device, stmt.body, oe_mask=oe_mask, scratch=scratch)
            builder.emit(isa.ADDI, rd=stmt.reg, imm=0xFFF, line=line)  # -1
            builder.branch(isa.JNZ, start, line)
            builder.label(end, line)
        elif isinstance(stmt, lang.Forever):
            start = builder.unique("forever")
            builder.label(start, line)
            oe_mask = _compile_stmts(builder, device, stmt.body, oe_mask=oe_mask, scratch=scratch)
            builder.branch(isa.JMP, start, line)
        elif isinstance(stmt, lang.Repeat):
            count = int(lang.evaluate(stmt.count, device.params))
            if count < 0 or count > 1024:
                raise lang.WireSpecError(f"line {line}: repeat count {count} is out of range")
            for _ in range(count):
                oe_mask = _compile_stmts(builder, device, stmt.body, oe_mask=oe_mask, scratch=scratch)
        elif isinstance(stmt, lang.Raw):
            builder.raw(stmt.word, line)
        else:
            raise lang.WireSpecError(f"line {line}: unsupported statement {type(stmt).__name__}")
    return oe_mask


def _compile_program(device: lang.Device) -> Compilation:
    driven = _all_driven(device.program)
    builder = _Builder(device.name)
    idle, od, oe = _emit_preamble(builder, device, driven)
    builder.emit(isa.MON, imm=1)
    oe = _compile_stmts(builder, device, device.program, oe_mask=oe)
    program = builder.finish()
    pins = [Pin(p.name, p.mode, p.idle, p.open_drain, i) for i, p in enumerate(device.pins)]
    rules = [_rule_from_decl(device, r) for r in device.rules]
    return Compilation(
        device=device,
        program=program,
        pins=pins,
        rules=rules,
        labels=dict(program.labels),
        actions=builder.actions,
        oe_mask=oe,
        od_mask=od,
        idle_shadow=idle,
    )


def _frame_groups(device: lang.Device) -> list[tuple[int, list[lang.FrameEvent]]]:
    events = []
    for event in device.frame:
        index = device.pin_index(event.pin)
        value = int(lang.evaluate(event.value, device.params))
        if value not in (0, 1):
            raise lang.WireSpecError(f"line {event.line}: pin value must be 0 or 1")
        time = int(lang.evaluate(event.time, device.params))
        if time < 0:
            raise lang.WireSpecError(f"line {event.line}: time must be non-negative")
        events.append((time, index, value, event))
    events.sort(key=lambda item: (item[0], item[1]))
    groups: list[tuple[int, list[lang.FrameEvent]]] = []
    for time, _index, _value, event in events:
        if groups and groups[-1][0] == time:
            groups[-1][1].append(event)
        else:
            groups.append((time, [event]))
    previous = -FRAME_MIN_GAP
    for time, _group in groups:
        if time - previous < FRAME_MIN_GAP:
            raise lang.WireSpecError(
                f"frame event at cycle {time} is closer than {FRAME_MIN_GAP} cycles to the previous event"
            )
        previous = time
    return groups


def _compile_frame(device: lang.Device, tolerance: int = 0) -> Compilation:
    if not device.frame:
        raise lang.WireSpecError("frame is empty")
    pins = [Pin(p.name, p.mode, p.idle, p.open_drain, i) for i, p in enumerate(device.pins)]
    driven = {event.pin for event in device.frame}
    builder = _Builder(device.name)
    idle, od, oe = _emit_preamble(builder, device, driven)

    shadow = idle
    frame_events: list[dict] = []
    builder.emit(isa.LI, rd=4, imm=SCHED_CONST)
    builder.emit(isa.TIME, rd=7)  # scheduler base
    builder.emit(isa.MON, imm=1)

    sched_label = "__sched"
    for time, group in _frame_groups(device):
        target = time + FRAME_OFFSET
        builder.emit(isa.LI, rd=6, imm=target & 0x7FFF, line=group[0].line)
        builder.branch(isa.CALL, sched_label, group[0].line)
        for event in group:
            index = device.pin_index(event.pin)
            value = int(lang.evaluate(event.value, device.params))
            if value:
                shadow |= 1 << index
            else:
                shadow &= ~(1 << index)
        pc = builder.emit(isa.SETP, imm=shadow & 0xFF, line=group[0].line)
        pins_in_group: dict[str, int] = {}
        for event in group:
            index = device.pin_index(event.pin)
            value = int(lang.evaluate(event.value, device.params))
            pins_in_group[event.pin] = value
            builder.action(pc, "set" if value else "clear", event.pin, value, event.line)
        frame_events.append(
            {
                "time": time,
                "target": target,
                "pc": pc,
                "shadow": shadow & 0xFF,
                "pins": pins_in_group,
            }
        )
    builder.emit(isa.HALT)
    # Shared deadline routine.  JC/JZ skip the delay if the deadline is
    # already inside the routine's own overhead.
    builder.label(sched_label)
    builder.emit(isa.TIME, rd=5)
    builder.emit(isa.SUB, rd=5, rs=7)
    builder.emit(isa.SUB, rd=6, rs=5)
    builder.emit(isa.SUB, rd=6, rs=4)
    builder.branch(isa.JC, "__sched_ret")
    builder.branch(isa.JZ, "__sched_ret")
    builder.emit(isa.DLYR, rd=6)
    builder.label("__sched_ret")
    builder.emit(isa.RET)
    program = builder.finish()
    rules = [_rule_from_decl(device, r) for r in device.rules]
    if not rules:
        rules = infer_rules_from_frame(device, tolerance=tolerance)
    return Compilation(
        device=device,
        program=program,
        pins=pins,
        rules=rules,
        labels=dict(program.labels),
        actions=builder.actions,
        oe_mask=oe,
        od_mask=od,
        idle_shadow=idle,
        frame_events=frame_events,
    )


def infer_rules_from_frame(device: lang.Device, tolerance: int = 0) -> list[Rule]:
    """Turn a frame into interval rules for every visible edge on a pin."""
    per_pin: dict[str, list[tuple[int, int]]] = {}
    for event in device.frame:
        time = int(lang.evaluate(event.time, device.params))
        value = int(lang.evaluate(event.value, device.params))
        per_pin.setdefault(event.pin, []).append((time, value))
    rules: list[Rule] = []
    for pin_name, events in per_pin.items():
        events.sort()
        idle = device.pin(pin_name).idle
        prev_time = 0
        prev_value = idle
        prev_edge: str | None = None
        seen = False
        for time, value in events:
            if value == prev_value:
                continue
            edge = "rise" if value else "fall"
            delta = time - prev_time
            if seen and prev_edge is not None:
                mask = 1 << device.pin_index(pin_name)
                rules.append(
                    Rule(
                        name=f"auto_{pin_name}_{len(rules)}",
                        trigger=Trigger(mask, prev_edge),
                        exp_mask=mask,
                        exp_pol=edge,
                        win_min=max(0, delta - tolerance),
                        win_max=delta + tolerance,
                        mode="edge",
                    )
                )
            prev_time = time
            prev_value = value
            prev_edge = edge
            seen = True
    for i, rule in enumerate(rules):
        rule.index = i
        rule.stage = i
        rule.handoff_only = i > 0
        rule.chain_next = i < len(rules) - 1
    return rules


def _rule_from_decl(device: lang.Device, decl: lang.RuleDecl) -> Rule:
    trig_mask = _mask(device, decl.trigger_pins)
    exp_mask = _mask(device, decl.expect_pins)
    if trig_mask == 0 or exp_mask == 0:
        raise lang.WireSpecError(f"line {decl.line}: rule {decl.name} has an empty mask")
    win_min = int(lang.evaluate(decl.win_min, device.params))
    win_max = int(lang.evaluate(decl.win_max, device.params))
    qual_mask = _mask(device, decl.qual_pins)
    qual_val = qual_mask if decl.qual_kind == "high" else 0
    pre_mask = _mask(device, decl.pre_pins)
    pre_val = pre_mask if decl.pre_kind == "high" else 0
    mode = "edge" if decl.expect_kind in ("rise", "fall", "change") else "hold"
    return Rule(
        name=decl.name,
        trigger=Trigger(trig_mask, decl.trigger_edge),
        exp_mask=exp_mask,
        exp_pol=decl.expect_kind,
        win_min=win_min,
        win_max=win_max,
        mode=mode,
        qual_mask=qual_mask,
        qual_val=qual_val,
        pre_mask=pre_mask,
        pre_val=pre_val,
        pre_delay=int(lang.evaluate(decl.pre_delay, device.params)),
        action=decl.action,
    )


def compile_device(device: lang.Device, tolerance: int = 0) -> Compilation:
    if device.frame:
        compilation = _compile_frame(device, tolerance=tolerance)
    else:
        compilation = _compile_program(device)
    if len(compilation.rules) > isa.RULE_COUNT:
        raise lang.WireSpecError(
            f"{len(compilation.rules)} rules do not fit in {isa.RULE_COUNT} hardware rule slots"
        )
    for i, rule in enumerate(compilation.rules):
        rule.index = i
    return compilation


def compile_text(text: str) -> Compilation:
    return compile_device(lang.parse(text))


def compile_file(path: str) -> Compilation:
    return compile_device(lang.parse_file(path))
