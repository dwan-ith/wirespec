"""WS-24 instruction set: encoding, decoding, and a tiny assembler.

The ISA is deliberately small and deterministic.  Every instruction except
``LDW`` and ``STW`` (two cycles), ``TX`` and ``RX`` (until the shifter is ready), ``DLYI``, ``DLYR``, ``WAITP`` and ``HALT``
retires in exactly one cycle.  The
compiler and the certificate checker both use the timing rules defined here;
the RTL implements the same contract.

Word format (24 bits)::

    [23:18] opcode (6)
    [17:15] rd     (3)
    [14:12] rs     (3)
    [11:0]  imm12

``LI`` uses the whole low 19 bits as a 15-bit immediate::

    [23:18] opcode (6)
    [17:15] rd     (3)
    [14:0]  imm15
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, Sequence


WORD_BITS = 24
WORD_MASK = (1 << WORD_BITS) - 1
REG_COUNT = 8
IMEM_WORDS = 512         # instruction memory, shared with LDW/STW data
CODE_WORDS = 256         # the PC is 8 bits, so code must be in the first 256
TRACE_DEPTH = 32
RULE_COUNT = 6
RULE_WORDS = 4

# Opcodes.  Keep these stable: the RTL decoder and the documentation use them.
NOP = 0
LI = 1
MOV = 2
ADD = 3
SUB = 4
AND = 5
OR = 6
XOR = 7
SHL = 8
SHR = 9
ADDI = 10
ANDI = 11
ORI = 12
CMP = 13
JMP = 14
JZ = 15
JNZ = 16
JC = 17
CALL = 18
RET = 19
SETP = 20
SETM = 21
SETOD = 22
IN = 23
DLYI = 24
DLYR = 25
TIME = 26
WAITP = 27
EMIT = 28
MON = 29
HOST = 30
HALT = 31
SET1 = 32
CLR1 = 33
TOG1 = 34
GETP = 35
LDW = 36
STW = 37
TCFG = 38
TX = 39
RCFG = 40
RX = 41

OP_NAMES = {
    NOP: "nop",
    LI: "li",
    MOV: "mov",
    ADD: "add",
    SUB: "sub",
    AND: "and",
    OR: "or",
    XOR: "xor",
    SHL: "shl",
    SHR: "shr",
    ADDI: "addi",
    ANDI: "andi",
    ORI: "ori",
    CMP: "cmp",
    JMP: "jmp",
    JZ: "jz",
    JNZ: "jnz",
    JC: "jc",
    CALL: "call",
    RET: "ret",
    SETP: "setp",
    SETM: "setm",
    SETOD: "setod",
    IN: "in",
    DLYI: "dlyi",
    DLYR: "dlyr",
    TIME: "time",
    WAITP: "waitp",
    EMIT: "emit",
    MON: "mon",
    HOST: "host",
    HALT: "halt",
    SET1: "set1",
    CLR1: "clr1",
    TOG1: "tog1",
    GETP: "getp",
    LDW: "ldw",
    STW: "stw",
    TCFG: "tcfg",
    TX: "tx",
    RCFG: "rcfg",
    RX: "rx",
}
NAME_OPS = {v: k for k, v in OP_NAMES.items()}


def _check(value: int, bits: int, what: str) -> int:
    if not isinstance(value, int):
        raise TypeError(f"{what} must be an int, got {type(value).__name__}")
    if value < 0 or value >= (1 << bits):
        raise ValueError(f"{what}={value} does not fit in {bits} bits")
    return value


def encode(op: int, rd: int = 0, rs: int = 0, imm: int = 0) -> int:
    """Encode a regular instruction.

    For ``LI`` the immediate is 15 bits and ``rs`` is ignored.  For all other
    instructions ``imm`` is a 12-bit field.
    """
    op = _check(op, 6, "opcode")
    rd = _check(rd, 3, "rd")
    if op == LI:
        imm = _check(imm, 15, "imm15")
        return (op << 18) | (rd << 15) | imm
    rs = _check(rs, 3, "rs")
    imm = _check(imm, 12, "imm12")
    return (op << 18) | (rd << 15) | (rs << 12) | imm


def decode(word: int) -> tuple[int, int, int, int]:
    word = _check(word, 24, "word")
    op = (word >> 18) & 0x3F
    rd = (word >> 15) & 0x7
    rs = (word >> 12) & 0x7
    imm = word & 0xFFF
    if op == LI:
        rs = 0
        imm = word & 0x7FFF
    return op, rd, rs, imm


def signed12(value: int) -> int:
    value &= 0xFFF
    return value - 0x1000 if value & 0x800 else value


def disasm(word: int) -> str:
    op, rd, rs, imm = decode(word)
    name = OP_NAMES.get(op, f"op{op}")
    if op == LI:
        return f"li r{rd}, {imm}"
    if op in (MOV, ADD, SUB, AND, OR, XOR, CMP):
        return f"{name} r{rd}, r{rs}"
    if op in (SHL, SHR):
        return f"{name} r{rd}, {imm & 0xF}"
    if op in (ADDI, ANDI, ORI):
        shown = signed12(imm) if op == ADDI else imm
        return f"{name} r{rd}, {shown}"
    if op in (JMP, JZ, JNZ, JC, CALL):
        return f"{name} {imm}"
    if op in (SETP, SETM, SETOD, SET1, CLR1, TOG1, EMIT, MON):
        return f"{name} 0x{imm & 0xFF:02x}"
    if op in (IN, DLYR, TIME, HOST, GETP):
        return f"{name} r{rd}"
    if op == DLYI:
        return f"dlyi {imm}"
    if op in (LDW, STW):
        return f"{name} r{rd}, r{rs}, {imm & 0x1FF}"
    if op == TCFG:
        return f"tcfg r{rd}, {imm & 7}" + ", diff" * (imm >> 3 & 1) + ", msb" * (imm >> 4 & 1)
    if op == TX:
        return f"tx r{rd}, {imm & 0x1F}"
    if op == RCFG:
        return f"rcfg r{rd}, {imm & 7}, {(imm >> 5 & 15) + 1}" + ", msb" * (imm >> 4 & 1)
    if op == RX:
        return f"rx r{rd}"
    if op == WAITP:
        return f"waitp r{rd}, r{rs}, {imm}"
    if op in (NOP, RET, HALT):
        return name
    return f"{name} r{rd}, r{rs}, {imm}"


@dataclass
class Program:
    """A loaded WS-24 program plus its provenance."""

    words: list[int] = field(default_factory=list)
    source: str = "<none>"
    labels: dict[str, int] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if len(self.words) > IMEM_WORDS:
            raise ValueError(
                f"program is {len(self.words)} words, image holds {IMEM_WORDS}"
            )

    def append(self, word: int) -> int:
        if len(self.words) >= IMEM_WORDS:
            raise ValueError(f"program exceeds {IMEM_WORDS} words")
        self.words.append(word & WORD_MASK)
        return len(self.words) - 1

    def extend(self, words: Iterable[int]) -> None:
        for word in words:
            self.append(word)

    def hex(self) -> str:
        return "\n".join(f"{w:06x}" for w in self.words)

    @classmethod
    def from_hex(cls, text: str, source: str = "<hex>") -> "Program":
        words = []
        for line in text.splitlines():
            line = line.split("#", 1)[0].strip()
            if line:
                words.append(int(line, 16))
        return cls(words=words, source=source)

    def listing(self) -> str:
        return "\n".join(
            f"{i:03d}: {w:06x}  {disasm(w)}" for i, w in enumerate(self.words)
        )


class Assembler:
    """A two-pass assembler for the small textual core used in tests and tools.

    This is intentionally *not* the WireSpec language.  It exists so that the
    model, RTL, and certificate checker can be driven by the same words without
    depending on the higher-level compiler.
    """

    def __init__(self) -> None:
        self.program = Program()
        self.labels: dict[str, int] = {}
        self.fixups: list[tuple[int, str, int]] = []
        self.imm_fixups: list[tuple[int, str]] = []

    def label(self, name: str) -> "Assembler":
        if name in self.labels:
            raise ValueError(f"duplicate label {name}")
        self.labels[name] = len(self.program.words)
        return self

    def emit(self, op: int, rd: int = 0, rs: int = 0, imm: int = 0) -> "Assembler":
        self.program.append(encode(op, rd, rs, imm))
        return self

    def word(self, word: int) -> "Assembler":
        self.program.append(word)
        return self

    def branch(self, op: int, label: str) -> "Assembler":
        self.fixups.append((len(self.program.words), label, op))
        self.program.append(0)
        return self

    def finish(self) -> Program:
        for index, label, op in self.fixups:
            if label not in self.labels:
                raise ValueError(f"undefined label {label}")
            addr = self.labels[label]
            if addr >= CODE_WORDS:
                raise ValueError(f"label {label} is at {addr}; code must be below {CODE_WORDS}")
            self.program.words[index] = encode(op, imm=addr)
        for index, label in self.imm_fixups:
            if label not in self.labels:
                raise ValueError(f"undefined label {label}")
            self.program.words[index] |= self.labels[label]
        self.program.labels = dict(self.labels)
        return self.program


class AsmError(ValueError):
    """An assembly error, with the source line it came from."""


def assemble(lines: Sequence[str] | str, source: str = "<asm>",
             defines: dict[str, int] | None = None) -> Program:
    """Assemble WS-24 assembly (one instruction per line).

    Accepted forms::

        label:
        loop: tog1 0x01        # a label may share a line with an instruction
        li r0, 0x1234
        addi r3, -1            # ADDI takes -2048..4095 (sign-extended)
        jmp loop
        li r1, table           # a label's address as a number
        ldw r2, r1, 3          # r2 = low 16 bits of memory[(r1 + 3) & 511]
        stw r2, r0, table      # memory[(r0 + table) & 511] = r2
        table: .word 0x1234    # data, 16 or 24 bits
        .space 4               # four zero words
        .equ BIT 434           # a name for a number, from here on

    ``ldw`` and ``stw`` take an optional offset (default 0).

    ``defines`` gives names values that override their ``.equ``.

    Errors raise AsmError naming the line.
    """
    if isinstance(lines, str):
        lines = lines.splitlines()
    asm = Assembler()
    names = dict(defines or {})
    known: set[str] = set()

    def reg(text: str) -> int:
        if not (text.startswith("r") and text[1:].isdigit() and int(text[1:]) < REG_COUNT):
            raise ValueError(f"expected a register r0..r{REG_COUNT - 1}, got {text!r}")
        return int(text[1:])

    def num(text: str) -> int:
        if text in known:
            return names[text]
        try:
            return int(text, 0)
        except ValueError:
            raise ValueError(f"expected a number, got {text!r}") from None

    def num_or_label(text: str) -> int:
        """A number, or 0 with a fixup that adds the label's address."""
        if text.isidentifier() and text not in known:
            asm.imm_fixups.append((len(asm.program.words), text))
            return 0
        return num(text)

    def need(args: list[str], n: int, mnemonic: str) -> None:
        if len(args) != n:
            raise ValueError(f"{mnemonic} takes {n} operand(s), got {len(args)}")

    for lineno, raw in enumerate(lines, 1):
        line = raw.split("#", 1)[0].strip()
        try:
            while ":" in line:
                name, line = line.split(":", 1)
                name, line = name.strip(), line.strip()
                if not name.isidentifier():
                    raise ValueError(f"bad label {name!r}")
                asm.label(name)
            if not line:
                continue
            parts = line.replace(",", " ").split()
            mnemonic = parts[0].lower()
            args = parts[1:]
            if mnemonic == ".word":
                if not args:
                    raise ValueError(".word needs at least one value")
                for text in args:
                    n = num(text)
                    if not 0 <= n <= WORD_MASK:
                        raise ValueError(f".word value {n} does not fit in 24 bits")
                    asm.word(n)
                continue
            if mnemonic == ".equ":
                need(args, 2, mnemonic)
                if not args[0].isidentifier() or args[0] in known:
                    raise ValueError(f"bad or repeated name {args[0]!r}")
                names.setdefault(args[0], num(args[1]))
                known.add(args[0])
                continue
            if mnemonic == ".space":
                need(args, 1, mnemonic)
                for _ in range(num(args[0])):
                    asm.word(0)
                continue
            if mnemonic not in NAME_OPS:
                raise ValueError(f"unknown mnemonic {mnemonic!r}")
            op = NAME_OPS[mnemonic]
            if op in (JMP, JZ, JNZ, JC, CALL):
                need(args, 1, mnemonic)
                asm.branch(op, args[0])
            elif op == LI:
                need(args, 2, mnemonic)
                asm.emit(op, rd=reg(args[0]), imm=num_or_label(args[1]))
            elif op in (LDW, STW):
                if len(args) == 2:
                    args.append("0")
                need(args, 3, mnemonic)
                rd, rs, n = reg(args[0]), reg(args[1]), num_or_label(args[2])
                if not 0 <= n < IMEM_WORDS:
                    raise ValueError(f"{mnemonic} offset {n} out of range 0..{IMEM_WORDS - 1}")
                asm.emit(op, rd=rd, rs=rs, imm=n)
            elif op in (MOV, ADD, SUB, AND, OR, XOR, CMP):
                need(args, 2, mnemonic)
                asm.emit(op, rd=reg(args[0]), rs=reg(args[1]))
            elif op in (SHL, SHR):
                need(args, 2, mnemonic)
                n = num(args[1])
                if not 0 <= n <= 15:
                    raise ValueError(f"shift {n} out of range 0..15")
                asm.emit(op, rd=reg(args[0]), imm=n)
            elif op == ADDI:
                need(args, 2, mnemonic)
                n = num(args[1])
                if not -2048 <= n <= 4095:
                    raise ValueError(f"addi immediate {n} out of range -2048..4095")
                asm.emit(op, rd=reg(args[0]), imm=n & 0xFFF)
            elif op in (ANDI, ORI):
                need(args, 2, mnemonic)
                asm.emit(op, rd=reg(args[0]), imm=num(args[1]))
            elif op in (SETP, SETM, SETOD, SET1, CLR1, TOG1, EMIT, MON):
                need(args, 1, mnemonic)
                n = num(args[0])
                if not 0 <= n <= 0xFF:
                    raise ValueError(f"{mnemonic} takes an 8-bit value, got {n}")
                asm.emit(op, imm=n)
            elif op in (TCFG, RCFG):
                # tcfg rate, pin [, diff] [, msb]     rcfg rate, pin, bits [, msb]
                flags = {"diff": 8, "msb": 16} if op == TCFG else {"msb": 16}
                imm = 0
                while args and args[-1].lower() in flags:
                    imm |= flags[args.pop().lower()]
                need(args, 2 if op == TCFG else 3, mnemonic)
                pin = num(args[1])
                if not 0 <= pin <= 7:
                    raise ValueError(f"pin {pin} out of range 0..7")
                if op == RCFG:
                    bits = num(args[2])
                    if not 1 <= bits <= 16:
                        raise ValueError(f"{bits} bits per word; it must be 1..16")
                    imm |= (bits - 1) << 5
                asm.emit(op, rd=reg(args[0]), imm=imm | pin)
            elif op == TX:
                need(args, 2, mnemonic)
                bits = num(args[1])
                if not 0 <= bits <= 16:
                    raise ValueError(f"{bits} bits; it must be 0 (wait until idle) to 16")
                asm.emit(op, rd=reg(args[0]), imm=bits)
            elif op in (IN, DLYR, TIME, HOST, GETP, RX):
                need(args, 1, mnemonic)
                asm.emit(op, rd=reg(args[0]))
            elif op == DLYI:
                need(args, 1, mnemonic)
                asm.emit(op, imm=num(args[0]))
            elif op == WAITP:
                need(args, 3, mnemonic)
                asm.emit(op, rd=reg(args[0]), rs=reg(args[1]), imm=num(args[2]))
            else:
                need(args, 0, mnemonic)
                asm.emit(op)
        except (ValueError, TypeError) as exc:
            raise AsmError(f"{source}:{lineno}: {exc}: {raw.strip()}") from None
    try:
        program = asm.finish()
    except ValueError as exc:
        raise AsmError(f"{source}: {exc}") from None
    unused = set(names) - known
    if unused:
        raise AsmError(f"{source}: no .equ for {', '.join(sorted(unused))}")
    program.source = source
    return program
