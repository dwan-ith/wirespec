"""Proof, on the RTL, that the recorder keeps and sends packets correctly.

    python formal/prove_recorder.py [--mutants]

For src/ws_rec.v with its 256-word SRAM, from reset, whatever the core and the
host do:

  * a packet taken from the buffer to be sent is the one written there, in
    the order written, each once;
  * a waiting packet is never overwritten, and after one is lost for want of
    room none is accepted, so the record has no gap;
  * a word read back over the host port is the one written;
  * a receiver that takes four bits at each rising strobe gets the word sent,
    and the data is already there on the clock before.

By induction (yosys sat).  formal/recorder.v has the properties and the
invariant.  Not covered: what is in a packet (the time since the last one),
which the co-simulation checks.
"""

from __future__ import annotations

import argparse
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from prove import ROOT, yosys

MUTANTS = {
    "sends before the write is done": (" && so_left == 0 && !w_pend;", " && so_left == 0;"),
    "keeps a stale word": ("if (sram_men && sram_wen && sram_addr == dout_addr) dout_ok <= 1'b0;", ""),
    "buffer one too deep": ("wr && count < DEPTH && !full", "wr && count <= DEPTH && !full"),
    "goes on after a loss": ("wr && count < DEPTH && !full", "wr && count < DEPTH"),
    "strobe a clock early": ("so_left != 0 && !so_left[0]", "so_left != 0 && so_left[0]"),
    "sends the wrong end first": ("{so_sh[27:0], 4'h0}", "{4'h0, so_sh[31:4]}"),
}


def prove(rec: str) -> bool:
    with tempfile.TemporaryDirectory() as d:
        cwd = Path(d)
        for old, new in (("output reg         so_strobe\n);", "output reg so_strobe,\n output wire [97:0] probe);"),
                         ("endmodule", "assign probe = {do_write, so_take, dout_ok, w_pend, wr, wptr, sptr, dout_addr, "
                                       "wdata, so_left, so_sh};\nendmodule")):
            assert rec.count(old) == 1, old
            rec = rec.replace(old, new)
        (cwd / "ws_rec.v").write_text(rec)
        (cwd / "recorder.v").write_text((ROOT / "formal" / "recorder.v").read_text(encoding="utf-8"))
        code, log = yosys("read_verilog ws_rec.v recorder.v\nhierarchy -check -top recorder\nproc\nflatten\n"
                          "async2sync\nopt -full\n"
                          "sat -verify -tempinduct -maxsteps 2 -set-at 1 up 0 -set constant 1 "
                          "-prove inv 1 -prove ok 1\n", cwd)
        if "SUCCESS!" not in log and "model found" not in log and "proof did fail" not in log:
            raise RuntimeError(log[-2500:])
        return code == 0 and "SUCCESS!" in log


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--mutants", action="store_true", help="also check that broken recorders fail")
    args = ap.parse_args()
    rec = (ROOT / "src" / "ws_rec.v").read_text(encoding="utf-8")
    ok = prove(rec)
    print("recorder:", "proved" if ok else "FAILED")
    if args.mutants:
        assert all(rec.count(old) == 1 for old, _ in MUTANTS.values())
        with ThreadPoolExecutor(3) as pool:
            for title, survived in zip(MUTANTS, pool.map(lambda m: prove(rec.replace(*m)), MUTANTS.values())):
                print(f"  {title}: {'NOT CAUGHT' if survived else 'caught'}")
                ok &= not survived
    return not ok


if __name__ == "__main__":
    sys.exit(main())
