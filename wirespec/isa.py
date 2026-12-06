"""WS-24 instruction set: encoding, decoding, and a tiny assembler.

The ISA is deliberately small and deterministic.  Every instruction except
``DLYI``, ``DLYR``, ``WAITP`` and ``HALT`` retires in exactly one cycle.  The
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
IMEM_WORDS = 128
TRACE_DEPTH = 32
RULE_COUNT = 8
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
            self.program.words[index] = encode(op, imm=addr)
        self.program.labels = dict(self.labels)
        return self.program


def assemble(lines: Sequence[str]) -> Program:
    """Assemble a simple one-instruction-per-line listing.

    Accepted forms::

        label:
        li r0, 0x1234
        setp 0x01
        jmp loop
    """
    asm = Assembler()
    for raw in lines:
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if line.endswith(":"):
            asm.label(line[:-1].strip())
            continue
        parts = line.replace(",", " ").split()
        mnemonic = parts[0].lower()
        args = parts[1:]
        if mnemonic not in NAME_OPS:
            raise ValueError(f"unknown mnemonic {mnemonic}")
        op = NAME_OPS[mnemonic]

        def reg(text: str) -> int:
            if not text.startswith("r"):
                raise ValueError(f"expected register, got {text}")
            return int(text[1:], 0)

        def num(text: str) -> int:
            return int(text, 0)

        if op in (JMP, JZ, JNZ, JC, CALL):
            asm.branch(op, args[0])
        elif op == LI:
            asm.emit(op, rd=reg(args[0]), imm=num(args[1]))
        elif op in (MOV, ADD, SUB, AND, OR, XOR, CMP):
            asm.emit(op, rd=reg(args[0]), rs=reg(args[1]))
        elif op in (SHL, SHR):
            asm.emit(op, rd=reg(args[0]), imm=num(args[1]))
        elif op in (ADDI, ANDI, ORI):
            asm.emit(op, rd=reg(args[0]), imm=num(args[1]))
        elif op in (SETP, SETM, SETOD, SET1, CLR1, TOG1, EMIT, MON):
            asm.emit(op, imm=num(args[0]))
        elif op in (IN, DLYR, TIME, HOST, GETP):
            asm.emit(op, rd=reg(args[0]))
        elif op == DLYI:
            asm.emit(op, imm=num(args[0]))
        elif op == WAITP:
            asm.emit(op, rd=reg(args[0]), rs=reg(args[1]), imm=num(args[2]))
        else:
            asm.emit(op)
    return asm.finish()
