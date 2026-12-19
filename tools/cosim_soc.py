"""Co-simulate compiled WS-24 programs + contracts against the RTL SoC.

Usage: python tools/cosim_soc.py examples/i2c_glitch.ws
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from wirespec import isa, compiler, monitor  # noqa: E402
from wirespec.model import Machine  # noqa: E402
import sim  # noqa: E402

TEST = ROOT / "test"

KIND = {"early": 0, "timeout": 1, "level": 2, "end": 3, "qual": 4, "pre": 5, "changed": 6}


def write_hex(path: Path, words, count: int) -> None:
    lines = [f"{w & 0xFFFFFF:06x}" for w in words] + ["000000"] * (count - len(words))
    path.write_text("\n".join(lines) + "\n")


def write_rules(path: Path, comp) -> None:
    packed = monitor.pack_rules(comp.rules)
    lines = []
    for i in range(isa.RULE_COUNT):
        w0, w1, w2, w3 = packed[4 * i : 4 * i + 4]
        value = (w0 << 72) | (w1 << 48) | (w2 << 24) | w3
        lines.append(f"{value:024x}")
    path.write_text("\n".join(lines) + "\n")


def run_rtl(max_cycles: int, ext: int):
    out = sim.run("tb_soc.v", ["ws_soc.v", "ws_core.v", "ws_mon_rule.v", "ws_monitor.v"],
                  [f"+max={max_cycles}", f"+ext={ext:02x}"], "tb_soc")
    fails, halt = [], None
    for line in out.stdout.splitlines():
        p = line.split()
        if p[0] == "FAIL":
            fails.append((int(p[1]), int(p[2]), int(p[3]), int(p[4]), int(p[5]), int(p[6], 16)))
        elif p[0] == "HALT":
            halt = int(p[1])
    return fails, halt


def main() -> int:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "examples/i2c_glitch.ws"
    comp = compiler.compile_file(str(path))
    write_hex(TEST / "program.hex", comp.program.words, 64)
    write_rules(TEST / "rules.hex", comp)
    ext = 0
    for pin in comp.pins:
        if pin.mode in ("in", "io"):
            ext |= (pin.idle & 1) << pin.index

    rtl_fails, halt = run_rtl(20000, ext)

    machine = Machine(comp.program, list(comp.pins), list(comp.rules))
    result = machine.run(20000)
    mdl = [(f.cycle, f.rule, KIND[f.kind], f.trigger_cycle, f.pins) for f in result.failures]

    print(f"model halted={result.halted} rtl halted_cycle={halt}")
    print(f"model failures={len(mdl)} rtl failures={len(rtl_fails)}")
    for m in mdl:
        print("  model", m)
    for r in rtl_fails:
        print("  rtl  ", r)

    ok = len(mdl) == len(rtl_fails)
    for m, r in zip(mdl, rtl_fails):
        if (m[1], m[2], m[4]) != (r[1], r[2], r[5]):
            ok = False
    print("MATCH" if ok else "MISMATCH")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
