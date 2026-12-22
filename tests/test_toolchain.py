"""The user-facing toolchain: assembler syntax, CLI, host command stream."""

from __future__ import annotations

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

from wirespec import host, isa, replay  # noqa: E402
from wirespec.__main__ import main  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402

BLINK = ROOT / "examples" / "asm" / "blink.s"
BUILD = ROOT / "build"


def test_isa_doc_example_assembles_and_keeps_its_timing():
    prog = isa.assemble(BLINK.read_text(), str(BLINK))
    m = Machine(prog, [Pin(f"p{i}", "io", index=i) for i in range(8)], [])
    edges, last = [], m.pins_wire
    while not m.halted:
        m.step()
        if m.pins_wire != last:
            edges.append(m.cycle)
            last = m.pins_wire
    assert len(edges) == 10
    assert {b - a for a, b in zip(edges, edges[1:])} == {100}


def test_syntax_labels_inline_negative_addi_and_ranges():
    prog = isa.assemble(["top: addi r1, -1", "  jmp top"])
    assert prog.labels == {"top": 0}
    assert isa.disasm(prog.words[0]) == "addi r1, -1"
    assert isa.signed12(prog.words[0] & 0xFFF) == -1


@pytest.mark.parametrize("line,msg", [
    ("li r8, 1", "register"),
    ("addi r1, 5000", "out of range"),
    ("shl r1, 16", "out of range"),
    ("setp 0x100", "8-bit"),
    ("frob r1", "unknown mnemonic"),
    ("mov r1", "operand"),
    ("jmp nowhere", "undefined label"),
])
def test_assembler_errors_name_the_line(line, msg):
    with pytest.raises(isa.AsmError) as e:
        isa.assemble(["nop", line], "t.s")
    assert msg in str(e.value)
    if "label" not in msg:
        assert "t.s:2" in str(e.value)


def test_host_stream_layout():
    words = isa.assemble(BLINK.read_text()).words
    cmds, stat = host.build_commands(words, 2000, [])
    assert cmds[0] == host.cmd(host.CTRL, host.CTRL_RESET)
    assert cmds[1] == host.cmd(host.SET_IMEM, len(words) << 7)
    assert cmds[2:2 + len(words)] == words
    assert cmds[stat] == host.cmd(host.RD_REC_STAT)
    assert len(cmds) == stat + 1 + 2 * host.REC_DEPTH
    with pytest.raises(ValueError):
        host.load_commands([0] * (host.IMEM_WORDS + 1))


def test_cli_asm_dis_run_cmds_replay(capsys):
    BUILD.mkdir(exist_ok=True)
    hexf, cmdf, recf, vcd = (BUILD / n for n in ("cli.hex", "cli_cmds.hex", "cli_rec.hex", "cli.vcd"))
    assert main(["asm", str(BLINK), "-o", str(hexf)]) == 0
    assert main(["dis", str(hexf)]) == 0
    assert "tog1 0x01" in capsys.readouterr().out
    assert main(["run", str(hexf)]) == 0
    assert "halted after 1003 cycles" in capsys.readouterr().out
    assert main(["cmds", str(BLINK), "-o", str(cmdf)]) == 0
    # a record from the model, replayed through the CLI
    prog = isa.assemble(BLINK.read_text())
    m = Machine(prog, [Pin(f"p{i}", "io", index=i) for i in range(8)], [])
    while not m.halted:
        m.step()
    recf.write_text("\n".join(f"{w:08x}" for w in replay.encode(replay.model_record(m))) + "\n")
    assert main(["replay", str(hexf), str(recf), "--at", "2", "--vcd", str(vcd)]) == 0
    out = capsys.readouterr().out
    assert "run ended (STOP)" in out and "tog1 0x01" in out
    assert vcd.read_text().startswith("$timescale")


def test_cli_reports_assembly_errors():
    BUILD.mkdir(exist_ok=True)
    bad = BUILD / "cli_bad.s"
    bad.write_text("li r9, 1\n")
    assert main(["asm", str(bad)]) == 2


def test_data_words_labels_and_memory_instructions():
    prog = isa.assemble("""
        li r1, table        # a label as a number
        ldw r2, r1, 1
        stw r2, r0, buf
        halt
        table: .word 7 0x1234 0xABCDEF
        buf:   .space 2
    """)
    assert prog.labels == {"table": 4, "buf": 7} and len(prog.words) == 9
    assert [isa.disasm(w) for w in prog.words[:3]] == ["li r1, 4", "ldw r2, r1, 1", "stw r2, r0, 7"]
    assert prog.words[4:] == [7, 0x1234, 0xABCDEF, 0, 0]
    from wirespec.model import Machine
    m = Machine(prog, [], [])
    m.run(100)
    assert m.halted and m.fault == 0 and m.regs[2] == 0x1234 and m.mem[7] == 0x1234
    assert m.cycle == 1 + 2 + 2 + 1             # LDW and STW take two cycles
    assert prog.words[7] == 0                    # the program image itself is untouched


def test_memory_access_past_the_program_is_an_error():
    from wirespec.model import Machine, UnloadedMemory
    m = Machine(isa.assemble("ldw r1, r0, 9\nhalt"), [], [])
    with pytest.raises(UnloadedMemory):
        m.run(5)
    far = isa.assemble("ldw r1, r0, t\nhalt\n.space 300\nt: .word 77")     # data past the code
    m = Machine(far, [], [])
    m.run(9)
    assert m.regs[1] == 77
    with pytest.raises(isa.AsmError):            # but no jumping there
        isa.assemble("jmp t\n.space 300\nt: halt")
    for bad in ("ldw r1, r0, 512", ".word", ".word 0x1000000", "stw r1, r0, nowhere"):
        with pytest.raises(isa.AsmError):
            isa.assemble(bad)


def test_shifter_syntax_and_timing():
    lines = ["tcfg r1, 3, diff, msb", "rcfg r2, 5, 9", "tx r3, 16", "tx r0, 0", "rx r4"]
    assert [isa.disasm(w) for w in isa.assemble(lines).words] == lines
    for bad in ("tcfg r1, 8", "rcfg r1, 0, 17", "rcfg r1, 0", "tx r1, 17", "tx r1"):
        with pytest.raises(isa.AsmError):
            isa.assemble(bad)
    # two words back to back, 3 cycles a bit: no gap, and "tx r0, 0" waits it out
    from wirespec.model import Machine, Pin
    m = Machine(isa.assemble("""
        setm 1
        li r1, 3
        tcfg r1, 0
        li r2, 0x5
        li r3, 0x2
        tx r2, 3
        tx r3, 2
        tx r0, 0
        halt
    """), [Pin("p0", "in", index=0)], [])
    pads = []
    m.run(100, on_cycle=lambda m: pads.append(m.out_shadow & 1))
    first = pads.index(1)
    assert pads[first:first + 15] == [1] * 3 + [0] * 3 + [1] * 3 + [0] * 3 + [1] * 3
    assert m.cycle == first + 15 + 1
