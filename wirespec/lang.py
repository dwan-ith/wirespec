"""WireSpec language: a small declarative protocol description.

The language is line oriented.  A device has pins, parameters, an optional
``frame`` (a timeline that the compiler turns into firmware), a ``program``
(structured assembly for reactive behaviour), and a ``contract`` (temporal
rules for the hardware monitor).

Example::

    device uart_tx {
      clock 50MHz
      pin tx out idle 1
      param BIT = 434
      param DATA = 0x41

      frame {
        tx = 0 @ 0
        tx = bit(DATA, 0) @ BIT
        tx = bit(DATA, 1) @ 2*BIT
        tx = 1 @ 9*BIT
      }

      contract {
        start: when fall(tx) expect low(tx) hold 0..BIT-2
        stop:  when rise(tx) expect high(tx) hold 0..BIT-2
      }
    }
"""

from __future__ import annotations

import ast
import re
from dataclasses import dataclass, field
from typing import Iterable, Sequence


class WireSpecError(Exception):
    pass


# --------------------------------------------------------------------------- AST
@dataclass
class PinDecl:
    name: str
    mode: str = "in"
    idle: int = 0
    open_drain: bool = False


@dataclass
class Stmt:
    line: int = 0


@dataclass
class Label(Stmt):
    name: str = ""


@dataclass
class Li(Stmt):
    rd: int = 0
    expr: str = "0"


@dataclass
class Mov(Stmt):
    rd: int = 0
    rs: int = 0


@dataclass
class Alu(Stmt):
    op: str = "add"
    rd: int = 0
    rs: int = 0


@dataclass
class AluImm(Stmt):
    op: str = "addi"
    rd: int = 0
    expr: str = "0"


@dataclass
class Drive(Stmt):
    pin: str = ""
    value: int = 0


@dataclass
class Release(Stmt):
    pin: str = ""


@dataclass
class BitOp(Stmt):
    op: str = "set"  # set, clear, toggle
    pin: str = ""


@dataclass
class Wait(Stmt):
    expr: str = "0"


@dataclass
class WaitPin(Stmt):
    mask_reg: int = 0
    value_reg: int = 0
    timeout: str = "0"
    pin: str | None = None
    value: int | None = None


@dataclass
class ReadPin(Stmt):
    rd: int = 0
    pin: str = ""


@dataclass
class Time(Stmt):
    rd: int = 0


@dataclass
class Emit(Stmt):
    expr: str = "0"


@dataclass
class Mon(Stmt):
    expr: str = "0"


@dataclass
class Jump(Stmt):
    kind: str = "jmp"  # jmp, jz, jnz, jc
    target: str = ""


@dataclass
class Loop(Stmt):
    reg: int = 7
    count: str = "0"
    body: list[Stmt] = field(default_factory=list)


@dataclass
class Forever(Stmt):
    body: list[Stmt] = field(default_factory=list)


@dataclass
class Repeat(Stmt):
    count: str = "1"
    body: list[Stmt] = field(default_factory=list)


@dataclass
class Halt(Stmt):
    pass


@dataclass
class Raw(Stmt):
    word: int = 0


@dataclass
class Nop(Stmt):
    pass


@dataclass
class RuleDecl:
    name: str
    trigger_pins: list[str]
    trigger_edge: str
    expect_pins: list[str]
    expect_kind: str  # rise, fall, change, high, low
    win_min: str
    win_max: str
    qual_kind: str | None = None
    qual_pins: list[str] = field(default_factory=list)
    pre_kind: str | None = None
    pre_pins: list[str] = field(default_factory=list)
    pre_delay: str = "0"
    action: str = "flag"
    line: int = 0


@dataclass
class FrameEvent:
    pin: str
    value: str
    time: str
    line: int = 0


@dataclass
class Device:
    name: str
    clock_hz: int = 50_000_000
    pins: list[PinDecl] = field(default_factory=list)
    params: dict[str, int] = field(default_factory=dict)
    program: list[Stmt] = field(default_factory=list)
    rules: list[RuleDecl] = field(default_factory=list)
    frame: list[FrameEvent] = field(default_factory=list)

    def pin(self, name: str) -> PinDecl:
        for pin in self.pins:
            if pin.name == name:
                return pin
        raise WireSpecError(f"unknown pin {name!r}")

    def pin_index(self, name: str) -> int:
        for i, pin in enumerate(self.pins):
            if pin.name == name:
                return i
        raise WireSpecError(f"unknown pin {name!r}")


# --------------------------------------------------------------------- expressions
_ALLOWED = (
    ast.Expression,
    ast.BinOp,
    ast.UnaryOp,
    ast.Constant,
    ast.Name,
    ast.Load,
    ast.Add,
    ast.Sub,
    ast.Mult,
    ast.Div,
    ast.FloorDiv,
    ast.Mod,
    ast.LShift,
    ast.RShift,
    ast.BitAnd,
    ast.BitOr,
    ast.BitXor,
    ast.USub,
    ast.UAdd,
    ast.Call,
)


def evaluate(expr: str, params: dict[str, int] | None = None) -> int:
    """Evaluate an integer expression with parameters and ``bit(value, n)``."""
    params = params or {}
    text = expr.strip()
    if not text:
        raise WireSpecError("empty expression")
    try:
        tree = ast.parse(text, mode="eval")
    except SyntaxError as exc:
        raise WireSpecError(f"bad expression {expr!r}: {exc}") from exc
    for node in ast.walk(tree):
        if not isinstance(node, _ALLOWED):
            raise WireSpecError(f"disallowed expression node {type(node).__name__}")
        if isinstance(node, ast.Call):
            if not isinstance(node.func, ast.Name) or node.func.id != "bit":
                raise WireSpecError("only bit(value, n) calls are allowed")
            if len(node.args) != 2:
                raise WireSpecError("bit(value, n) takes two arguments")
    values = dict(params)
    values["bit"] = lambda value, n: (int(value) >> int(n)) & 1
    try:
        return int(eval(compile(tree, "<ws>", "eval"), {"__builtins__": {}}, values))
    except Exception as exc:
        raise WireSpecError(f"cannot evaluate {expr!r}: {exc}") from exc


# -------------------------------------------------------------------------- lexer
def _strip_comment(line: str) -> str:
    return line.split("#", 1)[0].rstrip()


def _split_args(text: str) -> list[str]:
    return [part.strip() for part in text.split(",") if part.strip()]


def _reg(text: str) -> int:
    text = text.strip()
    m = re.fullmatch(r"r([0-7])", text)
    if not m:
        raise WireSpecError(f"expected register r0..r7, got {text!r}")
    return int(m.group(1))


# ------------------------------------------------------------------------- parser
class _Parser:
    def __init__(self, text: str) -> None:
        self.raw_lines = text.splitlines()
        self.lines: list[tuple[int, str]] = []
        for number, raw in enumerate(self.raw_lines, 1):
            line = _strip_comment(raw).strip()
            if line:
                self.lines.append((number, line))
        self.i = 0

    def peek(self) -> tuple[int, str] | None:
        return self.lines[self.i] if self.i < len(self.lines) else None

    def pop(self) -> tuple[int, str]:
        if self.i >= len(self.lines):
            raise WireSpecError("unexpected end of input")
        item = self.lines[self.i]
        self.i += 1
        return item

    def expect(self, text: str) -> None:
        number, line = self.pop()
        if line != text:
            raise WireSpecError(f"line {number}: expected {text!r}, got {line!r}")

    def parse(self) -> Device:
        number, line = self.pop()
        m = re.fullmatch(r"device\s+([A-Za-z_]\w*)\s*\{", line)
        if not m:
            raise WireSpecError(f"line {number}: expected 'device NAME {{'")
        device = Device(name=m.group(1))
        while True:
            item = self.peek()
            if item is None:
                raise WireSpecError("missing closing } for device")
            number, line = item
            if line == "}":
                self.pop()
                break
            if line.startswith("clock "):
                self.pop()
                device.clock_hz = _parse_clock(line.split(None, 1)[1])
            elif line.startswith("pin "):
                self.pop()
                device.pins.append(_parse_pin(line))
            elif line.startswith("param "):
                self.pop()
                m = re.fullmatch(r"param\s+([A-Za-z_]\w*)\s*=\s*(.+)", line)
                if not m:
                    raise WireSpecError(f"line {number}: bad param declaration")
                device.params[m.group(1)] = evaluate(m.group(2), device.params)
            elif re.fullmatch(r"program\s*\{", line):
                self.pop()
                device.program = self.parse_block()
            elif re.fullmatch(r"contract\s*\{", line):
                self.pop()
                device.rules = self.parse_contract()
            elif re.fullmatch(r"frame\s*\{", line):
                self.pop()
                device.frame = self.parse_frame()
            else:
                raise WireSpecError(f"line {number}: unexpected {line!r}")
        return device

    def parse_block(self) -> list[Stmt]:
        body: list[Stmt] = []
        while True:
            item = self.peek()
            if item is None:
                raise WireSpecError("missing closing } for block")
            number, line = item
            if line == "}":
                self.pop()
                return body
            if re.fullmatch(r"forever\s*\{", line):
                self.pop()
                body.append(Forever(line=number, body=self.parse_block()))
                continue
            m = re.fullmatch(r"loop\s+(r[0-7])\s*,\s*(.+?)\s*\{", line)
            if m:
                self.pop()
                body.append(
                    Loop(line=number, reg=_reg(m.group(1)), count=m.group(2), body=self.parse_block())
                )
                continue
            m = re.fullmatch(r"repeat\s+(.+?)\s*\{", line)
            if m:
                self.pop()
                body.append(Repeat(line=number, count=m.group(1), body=self.parse_block()))
                continue
            self.pop()
            body.append(self.parse_stmt(number, line))

    def parse_stmt(self, number: int, line: str) -> Stmt:
        if line.endswith(":"):
            return Label(line=number, name=line[:-1].strip())
        parts = line.replace(",", " ").split()
        if not parts:
            return Nop(line=number)
        op = parts[0].lower()
        args = parts[1:]
        if op == "nop":
            return Nop(line=number)
        if op == "halt":
            return Halt(line=number)
        if op == "li":
            if len(args) != 2:
                raise WireSpecError(f"line {number}: li rd, expr")
            return Li(line=number, rd=_reg(args[0]), expr=args[1])
        if op in ("mov", "add", "sub", "and", "or", "xor", "cmp"):
            if len(args) != 2:
                raise WireSpecError(f"line {number}: {op} rd, rs")
            return Alu(line=number, op=op, rd=_reg(args[0]), rs=_reg(args[1]))
        if op in ("addi", "andi", "ori", "shl", "shr"):
            if len(args) != 2:
                raise WireSpecError(f"line {number}: {op} rd, expr")
            return AluImm(line=number, op=op, rd=_reg(args[0]), expr=args[1])
        if op == "drive":
            if len(args) != 2:
                raise WireSpecError(f"line {number}: drive pin, 0|1")
            value = evaluate(args[1])
            if value not in (0, 1):
                raise WireSpecError(f"line {number}: drive value must be 0 or 1")
            return Drive(line=number, pin=args[0], value=value)
        if op in ("release", "set", "clear", "toggle"):
            if len(args) != 1:
                raise WireSpecError(f"line {number}: {op} pin")
            if op == "release":
                return Release(line=number, pin=args[0])
            return BitOp(line=number, op=op, pin=args[0])
        if op == "wait":
            if len(args) != 1:
                raise WireSpecError(f"line {number}: wait cycles")
            return Wait(line=number, expr=args[0])
        if op == "waitpin":
            if len(args) != 3:
                raise WireSpecError(f"line {number}: waitpin mask_reg, value_reg, timeout")
            return WaitPin(
                line=number,
                mask_reg=_reg(args[0]),
                value_reg=_reg(args[1]),
                timeout=args[2],
            )
        if op == "readpin":
            if len(args) != 2:
                raise WireSpecError(f"line {number}: readpin rd, pin")
            return ReadPin(line=number, rd=_reg(args[0]), pin=args[1])
        if op == "time":
            if len(args) != 1:
                raise WireSpecError(f"line {number}: time rd")
            return Time(line=number, rd=_reg(args[0]))
        if op == "emit":
            if len(args) != 1:
                raise WireSpecError(f"line {number}: emit value")
            return Emit(line=number, expr=args[0])
        if op == "mon":
            if len(args) != 1:
                raise WireSpecError(f"line {number}: mon value")
            return Mon(line=number, expr=args[0])
        if op in ("jmp", "jz", "jnz", "jc"):
            if len(args) != 1:
                raise WireSpecError(f"line {number}: {op} label")
            return Jump(line=number, kind=op, target=args[0])
        if op == "raw":
            if len(args) != 1:
                raise WireSpecError(f"line {number}: raw word")
            return Raw(line=number, word=int(args[0], 0))
        raise WireSpecError(f"line {number}: unknown statement {line!r}")

    def parse_contract(self) -> list[RuleDecl]:
        rules: list[RuleDecl] = []
        while True:
            item = self.peek()
            if item is None:
                raise WireSpecError("missing closing } for contract")
            number, line = item
            if line == "}":
                self.pop()
                return rules
            self.pop()
            rules.append(_parse_rule(number, line))
        # unreachable

    def parse_frame(self) -> list[FrameEvent]:
        events: list[FrameEvent] = []
        while True:
            item = self.peek()
            if item is None:
                raise WireSpecError("missing closing } for frame")
            number, line = item
            if line == "}":
                self.pop()
                return events
            self.pop()
            m = re.fullmatch(r"([A-Za-z_]\w*)\s*=\s*(.+?)\s*@\s*(.+)", line)
            if not m:
                raise WireSpecError(f"line {number}: expected 'pin = value @ time'")
            events.append(FrameEvent(pin=m.group(1), value=m.group(2), time=m.group(3), line=number))
        # unreachable


def _parse_pin(line: str) -> PinDecl:
    parts = line.split()
    if len(parts) < 3:
        raise WireSpecError(f"bad pin declaration {line!r}")
    pin = PinDecl(name=parts[1], mode=parts[2])
    if pin.mode not in ("in", "out", "io"):
        raise WireSpecError(f"pin {pin.name}: mode must be in, out, or io")
    i = 3
    while i < len(parts):
        if parts[i] == "idle":
            i += 1
            pin.idle = int(parts[i])
        elif parts[i] == "open_drain":
            pin.open_drain = True
        else:
            raise WireSpecError(f"pin {pin.name}: unexpected {parts[i]!r}")
        i += 1
    return pin


def _parse_clock(text: str) -> int:
    text = text.strip()
    m = re.fullmatch(r"([0-9_]+(?:\.[0-9]+)?)\s*(Hz|kHz|MHz|GHz)?", text)
    if not m:
        raise WireSpecError(f"bad clock {text!r}")
    value = float(m.group(1).replace("_", ""))
    unit = m.group(2) or "Hz"
    scale = {"Hz": 1, "kHz": 1e3, "MHz": 1e6, "GHz": 1e9}[unit]
    return int(value * scale)


_RULE = re.compile(
    r"""
    (?P<name>[A-Za-z_]\w*)\s*:\s*
    when\s+(?P<trig_edge>rise|fall|change)\((?P<trig_pins>[^)]*)\)
    (?:\s+qual=(?P<qual_kind>high|low)\((?P<qual_pins>[^)]*)\))?
    (?:\s+pre=(?P<pre_kind>high|low)\((?P<pre_pins>[^)]*)\)@(?P<pre_delay>\S+))?
    \s+expect\s+(?P<exp_kind>rise|fall|change|high|low|stable)\((?P<exp_pins>[^)]*)\)
    \s+(?P<window_kind>within|hold)\s+(?P<win_min>\S+?)\.\.(?P<win_max>\S+?)
    (?:\s+action=(?P<action>\w+))?
    \s*$
    """,
    re.VERBOSE,
)


def _parse_rule(number: int, line: str) -> RuleDecl:
    m = _RULE.match(line)
    if not m:
        raise WireSpecError(f"line {number}: bad contract rule {line!r}")
    window = m.group("window_kind")
    exp_kind = m.group("exp_kind")
    if window == "within" and exp_kind not in ("rise", "fall", "change"):
        raise WireSpecError(f"line {number}: 'within' requires an edge expectation")
    if window == "hold" and exp_kind not in ("high", "low", "stable"):
        raise WireSpecError(f"line {number}: 'hold' requires a level expectation")
    return RuleDecl(
        name=m.group("name"),
        trigger_pins=_split_args(m.group("trig_pins")),
        trigger_edge=m.group("trig_edge"),
        expect_pins=_split_args(m.group("exp_pins")),
        expect_kind=exp_kind,
        win_min=m.group("win_min"),
        win_max=m.group("win_max"),
        qual_kind=m.group("qual_kind"),
        qual_pins=_split_args(m.group("qual_pins") or ""),
        pre_kind=m.group("pre_kind"),
        pre_pins=_split_args(m.group("pre_pins") or ""),
        pre_delay=m.group("pre_delay") or "0",
        action=m.group("action") or "flag",
        line=number,
    )


def parse(text: str) -> Device:
    return _Parser(text).parse()


def parse_file(path: str) -> Device:
    with open(path, "r", encoding="utf-8") as handle:
        return parse(handle.read())
