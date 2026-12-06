from wirespec import isa


def test_regular_roundtrip():
    word = isa.encode(isa.ADD, rd=3, rs=5, imm=0x123)
    op, rd, rs, imm = isa.decode(word)
    assert (op, rd, rs, imm) == (isa.ADD, 3, 5, 0x123)


def test_li_roundtrip():
    word = isa.encode(isa.LI, rd=7, imm=0x7FFF)
    op, rd, rs, imm = isa.decode(word)
    assert (op, rd, rs, imm) == (isa.LI, 7, 0, 0x7FFF)


def test_imm_range_checked():
    try:
        isa.encode(isa.LI, rd=0, imm=1 << 15)
    except ValueError:
        pass
    else:
        raise AssertionError("expected ValueError")


def test_assembler_forward_branch():
    program = isa.assemble(
        [
            "li r0, 1",
            "jmp done",
            "li r0, 2",
            "done:",
            "halt",
        ]
    )
    assert isa.decode(program.words[1])[3] == 3
    assert program.labels["done"] == 3


def test_disasm():
    assert isa.disasm(isa.encode(isa.LI, rd=2, imm=0x42)) == "li r2, 66"
    assert isa.disasm(isa.encode(isa.WAITP, rd=1, rs=2, imm=100)) == "waitp r1, r2, 100"
    assert isa.disasm(isa.encode(isa.SETP, imm=0xA5)) == "setp 0xa5"
