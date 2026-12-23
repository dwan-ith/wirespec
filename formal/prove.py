"""Proof, on the RTL, that the replay record is complete.

    python formal/prove.py            # about a minute, needs yowasp-yosys
    python formal/prove.py --mutants  # and that the proof fails when it should

The claim.  Take two copies of src/ws_core.v with the same program.  Give each
its own pins and its own host mailbox, any values on any cycle.  If the two
report the same events to the recorder, then on every cycle every register,
every output and every memory access of the two is the same.

So whatever the core takes from outside shows up in the record before it can
have any effect, which is why the record and the program are enough to rebuild
a run.  This holds for all programs and all runs, not just the tested ones.

The proof is by induction, in three SAT queries over all register values:

  reset   one clock in reset makes the registers equal;
  step    from equal registers, one clock with the same record leaves them
          equal;
  ports   from equal registers, with the same record, the memory port and the
          outputs are equal (so the memories stay equal, and the harness may
          give both copies the same read data).

The registers are found in the synthesised netlist, not listed by hand.  Two
are left out, and may differ: the RX shifter's samples and finished word
(rx_sh, rx_hold), which are outside values on their way to an RX instruction,
and nothing else.  That they reach nothing without being recorded is part of what
is proved.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MAY_DIFFER = {"rx_sh", "rx_hold"}

# Each takes something away from the recorder or adds a way around it.
MUTANTS = {
    "RX not recorded": ("`OP_RX:   if (rx_full) begin rec_ev = 1'b1;", "`OP_RX:   if (rx_full) begin rec_ev = 1'b0;"),
    "IN records 7 bits": ("rec_payload = {pc, pins_sync}; end", "rec_payload = {pc, 1'b0, pins_sync[6:0]}; end"),
    "HOST not recorded": ("`OP_HOST: begin rec_ev = 1'b1;", "`OP_HOST: begin rec_ev = 1'b0;"),
    "timeout recorded as a match": ("rec_payload = {pc, 8'h00};", "rec_payload = {pc, 8'h01};"),
    "a pin reaches a flag": ("`OP_NOP, `OP_JMP, `OP_JZ, `OP_JNZ, `OP_JC: ;", "`OP_NOP: z <= pins_sync[0];"),
    "a sample reaches a fault": ("if (rx_full && !(idle_exec && op == `OP_RX)) fault[4] <= 1;",
                                 "if (rx_w[0]) fault[4] <= 1;"),
}


def yosys(script: str, cwd: Path) -> tuple[int, str]:
    (cwd / "s.ys").write_text(script)
    exe = "yowasp-yosys"
    p = subprocess.run([exe, "s.ys"], cwd=cwd, stdin=subprocess.DEVNULL, capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr


def next_state(netlist: Path, shared: bool) -> tuple[dict, list[str], int]:
    """Take the registers out of the netlist: what they hold becomes free
    inputs, what they would load next the outputs next_a and next_b.  With
    `shared`, both copies start from the same registers."""
    design = json.loads(netlist.read_text())
    top = design["modules"]["two_cores"]
    flops = {c["connections"]["Q"][k]: c["connections"]["D"][k]
             for c in top["cells"].values() if c["type"] == "$dff" for k in range(len(c["connections"]["Q"]))}
    top["cells"] = {n: c for n, c in top["cells"].items() if c["type"] != "$dff"}
    assert not any("dff" in c["type"] or "mem" in c["type"] for c in top["cells"].values())
    regs: dict[str, dict[str, list]] = {"a.": {}, "b.": {}}
    covered = set()
    for name, net in top["netnames"].items():
        if not net.get("hide_name") and name[:2] in regs and set(net["bits"]) <= flops.keys():
            regs[name[:2]][name[2:]] = net["bits"]
            covered |= set(net["bits"])
    assert covered == flops.keys(), f"{len(flops.keys() - covered)} register bits have no name"
    assert regs["a."].keys() == regs["b."].keys()
    same = sorted(set(regs["a."]) - MAY_DIFFER)
    assert MAY_DIFFER <= regs["a."].keys() and {"fault", "oe", "od", "mon_en", "emit_val", "cycle_lo"} <= set(same)

    alias = {}
    if shared:
        for r in same:
            alias.update(zip(regs["b."][r], regs["a."][r]))
    for c in top["cells"].values():
        c["connections"] = {p: [alias.get(b, b) for b in bits] for p, bits in c["connections"].items()}
    for port in top["ports"].values():
        port["bits"] = [alias.get(b, b) for b in port["bits"]]
    held = sorted({alias.get(b, b) for b in flops})
    top["ports"]["held"] = {"direction": "input", "bits": held}
    for copy in "ab":
        d = [flops[b] for r in same for b in regs[copy + "."][r]]
        top["ports"]["next_" + copy] = {"direction": "output", "bits": [alias.get(b, b) for b in d]}
    top["netnames"] = {n: {"hide_name": 0, "bits": p["bits"], "attributes": {}} for n, p in top["ports"].items()}
    return design, same, sum(len(regs["a."][r]) for r in same)


def prove(core: str) -> dict:
    with tempfile.TemporaryDirectory() as d:
        cwd = Path(d)
        (cwd / "ws_core.v").write_text(core)
        for f in (ROOT / "src" / "ws_pkg.vh", ROOT / "formal" / "two_cores.v"):
            (cwd / f.name).write_text(f.read_text(encoding="utf-8"))
        code, log = yosys("read_verilog ws_core.v two_cores.v\nhierarchy -top two_cores\nproc\nflatten\n"
                          "memory_map\nopt_clean\ndffunmap\nwrite_json n.json\n", cwd)
        assert code == 0, log
        out = {}
        for file, shared in ("shared.json", True), ("free.json", False):
            design, same, bits = next_state(cwd / "n.json", shared)
            (cwd / file).write_text(json.dumps(design))
        out["registers"], out["bits"] = len(same), bits
        queries = {
            "reset": ("free.json", "-set rst_n 0 -prove next_a next_b"),
            "step": ("shared.json", "-set same_record 1 -prove next_a next_b"),
            "ports": ("shared.json", "-set same_record 1 -prove same_outputs 1"),
        }
        for q, (file, cmd) in queries.items():
            code, log = yosys(f"read_json {file}\nopt -full -share_all\nsat -verify {cmd}\n", cwd)
            if "SUCCESS!" not in log and "proof did fail" not in log:
                raise RuntimeError(f"{q}: no verdict\n{log[-1500:]}")
            out[q] = code == 0 and "SUCCESS!" in log
        return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--mutants", action="store_true", help="also check that broken recorders fail")
    args = ap.parse_args()
    core = (ROOT / "src" / "ws_core.v").read_text(encoding="utf-8")
    got = prove(core)
    print(f"{got.pop('registers')} registers, {got.pop('bits')} bits;", ", ".join(f"{q}: {'proved' if ok else 'FAILED'}" for q, ok in got.items()))
    bad = not all(got.values())
    if args.mutants:
        assert all(core.count(old) == 1 for old, _ in MUTANTS.values())
        with ThreadPoolExecutor(3) as pool:
            results = pool.map(lambda m: prove(core.replace(*m)), MUTANTS.values())
            for title, r in zip(MUTANTS, results):
                caught = [q for q in ("reset", "step", "ports") if not r[q]]
                print(f"  {title}: {'caught by ' + ', '.join(caught) if caught else 'NOT CAUGHT'}")
                bad |= not caught
    return bad


if __name__ == "__main__":
    sys.exit(main())
