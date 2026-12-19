"""Co-simulate compiled WS-24 programs against the RTL core.

Usage: python tools/cosim_core.py examples/spi_mode0.ws
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from wirespec import compiler  # noqa: E402
import sim  # noqa: E402
from wirespec.model import Machine  # noqa: E402

TEST = ROOT / "test"


def write_hex(path: Path, words, count=64) -> None:
    lines = [f"{w & 0xFFFFFF:06x}" for w in words] + ["000000"] * (count - len(words))
    path.write_text("\n".join(lines) + "\n")


def run_rtl(max_cycles: int = 20000, ext: int = 0) -> list[tuple]:
    out = sim.run("tb_core.v", ["ws_core.v"], [f"+max={max_cycles}", f"+ext={ext:02x}"], "tb_core")
    rows = []
    for line in out.stdout.splitlines():
        parts = line.split()
        if len(parts) == 8 and parts[0].isdigit():
            c, pc, os, oe, od, wire, halt, fault = parts
            rows.append((int(c), int(pc, 16), int(os, 16), int(oe, 16),
                         int(od, 16), int(wire, 16), int(halt), int(fault, 16)))
    return rows


def model_rows(words, cycles: int, pins) -> list[tuple]:
    from wirespec import isa
    prog = isa.Program(list(words))
    m = Machine(prog, list(pins), [])
    rows = []
    for c in range(1, cycles + 1):
        if m.halted:
            rows.append((c, m.pc, m.out_shadow, m.oe, m.od, m.pins_wire, 1, m.fault))
            if len(rows) > 1 and rows[-2][6] == 1:
                break
            continue
        m.step()
        rows.append((c, m.pc, m.out_shadow, m.oe, m.od, m.pins_wire,
                     int(m.halted), m.fault))
        if m.halted and len(rows) > 1:
            # one extra cycle to match the RTL flush line
            m.step()
            rows.append((c + 1, m.pc, m.out_shadow, m.oe, m.od, m.pins_wire, 1, m.fault))
            break
    return rows


def main() -> int:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "examples/spi_mode0.ws"
    comp = compiler.compile_file(str(path))
    words = comp.program.words
    write_hex(TEST / "program.hex", words)
    ext = 0
    for pin in comp.pins:
        if pin.mode in ("in", "io"):
            ext |= (pin.idle & 1) << pin.index
    rtl = run_rtl(ext=ext)
    mdl = model_rows(words, len(rtl) + 2, comp.pins)[: len(rtl)]

    bad = 0
    for i, (r, m) in enumerate(zip(rtl, mdl)):
        if r[1:8] != m[1:8]:
            bad += 1
            if bad <= 20:
                print(f"MISMATCH step {i + 1}\n  rtl={r}\n  mdl={m}")
    print(f"compared {len(rtl)} cycles, {bad} mismatches")
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
