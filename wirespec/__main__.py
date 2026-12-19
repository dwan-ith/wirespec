"""WireSpec toolchain: ``python -m wirespec <command> ...``

  asm     assemble WS-24 assembly to a .hex image (one 24-bit word per line)
  dis     disassemble a .hex image
  run     run a program on the reference model and summarise what it did
  cmds    write the host SPI command stream that loads, runs and reads back
  replay  rebuild every cycle of a run from its record; print steps, write a VCD

Programs may be given as assembly (.s/.asm) or as a .hex image.  See
docs/isa.md for the instruction set and the host protocol.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import host, isa, replay
from .model import Machine, Pin
from .timetravel import Timeline


def _load(path: str) -> isa.Program:
    text = Path(path).read_text()
    if path.endswith(".hex"):
        return isa.Program.from_hex(text, source=path)
    return isa.assemble(text, source=path)


def _write(path: str | None, text: str) -> None:
    if path:
        Path(path).write_text(text + "\n")
    else:
        print(text)


def cmd_asm(a) -> int:
    prog = _load(a.source)
    if a.listing:
        print(prog.listing(), file=sys.stderr if not a.output else sys.stdout)
    _write(a.output, prog.hex())
    print(f"{len(prog.words)}/{isa.IMEM_WORDS} words", file=sys.stderr)
    return 0


def cmd_dis(a) -> int:
    print(_load(a.image).listing())
    return 0


def _machine(prog: isa.Program, pins: int, host_data: int) -> Machine:
    m = Machine(prog, [Pin(f"p{i}", "io", idle=(pins >> i) & 1, index=i) for i in range(8)], [])
    m.set_external(pins)
    m.host_data = host_data
    return m


def cmd_run(a) -> int:
    prog = _load(a.program)
    m = _machine(prog, int(a.pins, 16), int(a.host, 0))
    edges, last = [], m.pins_wire
    while not m.halted and m.cycle < a.cycles:
        m.step()
        if m.pins_wire != last:
            edges.append((m.cycle, m.pins_wire))
            last = m.pins_wire
    print(f"{'halted' if m.halted else 'still running'} after {m.cycle} cycles, "
          f"pc {m.pc}, fault {m.fault:#04x}")
    print("regs " + " ".join(f"r{i}={v:04x}" for i, v in enumerate(m.regs)) + f"  z={int(m.z)} c={int(m.c)}")
    print(f"record: {len(replay.encode(replay.model_record(m)))} packets "
          f"(the chip holds {host.REC_DEPTH})")
    print(f"pin changes: {len(edges)}" + (", first ones:" if edges else ""))
    for cyc, pins in edges[: a.edges]:
        print(f"  cycle {cyc:7d}  pins {pins:08b}")
    return 0 if m.halted else 1


def cmd_cmds(a) -> int:
    prog = _load(a.program)
    cmds, stat = host.build_commands(prog.words, a.budget, [], mailbox=int(a.host, 0))
    _write(a.output, "\n".join(f"{c:06x}" for c in cmds))
    print(f"{len(cmds)} transactions; the record status response is #{stat}", file=sys.stderr)
    return 0


def cmd_replay(a) -> int:
    prog = _load(a.program)
    words = [int(line.split("#")[0], 16) for line in Path(a.record).read_text().splitlines()
             if line.split("#")[0].strip()]
    tl = Timeline.from_record(prog, words)
    print(f"{len(words)} packets rebuild {tl.end} cycles; "
          f"{'run ended (STOP)' if tl.result.stopped else 'record ends before the run did'}")
    for i in tl.inputs():
        if a.inputs:
            where = "" if i.pc is None else f" at pc {i.pc}"
            print(f"  cycle {i.cycle:7d}  {i.kind:4s}{where}  value {i.value:#x}")
    for s in a.at:
        print(tl.describe(s))
    if a.vcd:
        tl.to_vcd(a.vcd)
        print(f"wrote {a.vcd}")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m wirespec", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("asm", help="assemble to a .hex image")
    p.add_argument("source")
    p.add_argument("-o", "--output")
    p.add_argument("-l", "--listing", action="store_true")
    p.set_defaults(fn=cmd_asm)

    p = sub.add_parser("dis", help="disassemble a .hex image")
    p.add_argument("image")
    p.set_defaults(fn=cmd_dis)

    p = sub.add_parser("run", help="run on the reference model")
    p.add_argument("program")
    p.add_argument("--pins", default="00", help="external pin levels, hex (default 00)")
    p.add_argument("--host", default="0", help="host mailbox value")
    p.add_argument("--cycles", type=int, default=1_000_000)
    p.add_argument("--edges", type=int, default=20, help="pin changes to list")
    p.set_defaults(fn=cmd_run)

    p = sub.add_parser("cmds", help="host SPI command stream")
    p.add_argument("program")
    p.add_argument("-o", "--output")
    p.add_argument("--budget", type=int, default=20000, help="chip cycles to let it run")
    p.add_argument("--host", default="0x1234", help="mailbox value before run")
    p.set_defaults(fn=cmd_cmds)

    p = sub.add_parser("replay", help="rebuild a run from its record")
    p.add_argument("program")
    p.add_argument("record", help="record words, one 32-bit hex value per line")
    p.add_argument("--at", type=int, nargs="*", default=[], help="steps to show")
    p.add_argument("--inputs", action="store_true", help="list every recorded input")
    p.add_argument("--vcd")
    p.set_defaults(fn=cmd_replay)

    a = ap.parse_args(argv)
    try:
        return a.fn(a)
    except isa.AsmError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
