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
