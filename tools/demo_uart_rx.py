"""Demo: find a UART receive bug by stepping backwards through a silicon run.

A device sends "Hardcaml" over UART to WireSpec, whose firmware receives
it.  The firmware has a classic bug: after the start edge it waits a short,
fixed time ("skip the edge") instead of half a bit, so it samples each bit
just after its edge instead of in the middle.  Against a sender with an exact
clock this works, so the bug passes on the bench.  Against a sender whose
clock is 3% slow, the samples drift across the edges and bytes come out wrong.

The chip has no way to report the bytes it received: they only ever exist in
a register.  The host reads back the replay record over SPI, rebuilds every
cycle of the run, and then:

  1. recovers each received byte from the rebuilt register file;
  2. finds the first wrong byte and steps backwards (a reverse watchpoint on
     the receive register) to the exact IN instruction that read a wrong bit;
  3. measures, from the record alone, where in the bit each sample was taken.

That last number is the diagnosis.  The record gives the exact instant of
every sample; laid over the line as a logic analyser saw it, the buggy
firmware's samples sit just after each edge and drift into the previous bit,
while the fixed firmware's sit in the middle of the bit.

The run is the full chip RTL (host SPI port, pads, synchroniser, recorder)
under Icarus.  The sender's waveform is a testbench file the replay never
sees.  A VCD of the rebuilt run, with the real line overlaid, is written to
build/demo_uart_rx_<variant>.vcd.

Usage: python tools/demo_uart_rx.py [--error -3.0] [--variant buggy|fixed|both]
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from wirespec import isa  # noqa: E402
from wirespec.timetravel import Timeline  # noqa: E402
import cosim_replay as cr  # noqa: E402

MESSAGE = b"Hardcaml"    # 8 bytes = 81 record packets, fits the 96-entry buffer
BIT = 100            # core cycles per bit (500 kbaud at 50 MHz; short for simulation)
GAP_BITS = 2         # idle line between bytes
SYNC = 2             # input synchroniser latency, in core steps


def firmware(fixed: bool, nbytes: int) -> list[str]:
    lines = [
        "li r5, 1",          # mask: rx is pin 0
        "li r6, 0",
        f"li r4, {nbytes}",
        "byte:",
        "waitp r5, r5, 0",   # line idle (high)
        "waitp r5, r6, 0",   # start bit: falling edge
    ]
    if fixed:
        lines.append(f"dlyi {BIT // 2}")   # move to the middle of the bit
    else:
        lines.append("dlyi 10")            # BUG: "skip the edge", not half a bit
    lines += [
        "li r1, 0",
        "li r3, 8",
        "bit:",
        f"dlyi {BIT - 7}",   # loop body is 7 cycles plus this delay = BIT
        "in r2",
        "andi r2, 1",
        "shl r2, 7",
        "shr r1, 1",         # LSB first
        "or r1, r2",
        "addi r3, 0xfff",
        "jnz bit",
        "got:",
        "addi r4, 0xfff",
        "jnz byte",
        "halt",
    ]
    return lines


def sender(message: bytes, error_pct: float):
    """UART 8N1 waveform as testbench events, as (step, level), byte start times
    and the sender's real bit length."""
    bit = BIT * (1 - error_pct / 100.0)   # a slow sender has longer bits
    t = 3.0 * BIT                         # idle before the first byte
    levels: list[tuple[float, int]] = []
    starts: list[float] = []
    for byte in message:
        starts.append(t)
        frame = [0] + [(byte >> k) & 1 for k in range(8)] + [1]
        for level in frame:
            levels.append((t, level))
            t += bit
        t += GAP_BITS * bit
    events, waveform, now = [], [(0, 1)], 0
    for when, level in levels:
        at = int(round(when))
        events.append(((at - now) << 8) | level)
        now = at
        waveform.append((at, level))
    return events, waveform, starts, bit


def run(fixed: bool, error_pct: float) -> dict:
    program = isa.assemble(firmware(fixed, len(MESSAGE)))
    events, waveform, starts, true_bit = sender(MESSAGE, error_pct)
    (cr.TEST / "stim.hex").write_text("\n".join(f"{e:08x}" for e in events) + "\n")
    budget = waveform[-1][0] + 4 * BIT
    cmds, stat_idx = cr.build_commands(program.words, budget, [])
    (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    out_bin = "/tmp/tb_demo_uart.out"
    cmd = (
        f"cd {cr.WSL_ROOT}/test && {cr.IVERILOG} -g2012 -DWS_SIM -I ../src -o {out_bin} tb_top.v "
        + " ".join(f"../src/{f}" for f in cr.SOURCES.split())
        + f" && {cr.VVP} {out_bin} +stim +ext=01 +smask=01"
    )
    proc = subprocess.run(["wsl", "-d", "Ubuntu", "--", "bash", "-lc", cmd],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(proc.stderr or proc.stdout)
    resp = [int(p[2].replace("x", "0").replace("z", "0"), 16)
            for p in (line.split() for line in proc.stdout.splitlines()) if p and p[0] == "RESP"]
    words, info = cr.read_record(resp, stat_idx)
    tl = Timeline.from_record(program, words)
    return {"program": program, "timeline": tl, "words": words, "info": info,
            "waveform": waveform, "starts": starts, "true_bit": true_bit}


def analyse(name: str, r: dict, error_pct: float, out_dir: Path, tag: str = "") -> bool:
    tl: Timeline = r["timeline"]
    prog = r["program"]
    got_pc = prog.labels["got"]
    # The byte is complete when the core reaches `got`: read r1 there.
    received = []
    step = -1
    while True:
        step = tl.forward_find(lambda s: s.pc == got_pc, after=step)
        if step is None:
            break
        received.append(tl.at(step).regs[1] & 0xFF)
    text = bytes(received)
    print(f"\n=== {name} firmware, sender clock {error_pct:+.1f}% ===")
    print(f"record: {len(r['words'])} packets, {r['info']}, replay stopped={tl.result.stopped}")
    print(f"sent     {MESSAGE!r}")
    print(f"received {text!r}   (recovered from rebuilt registers; the chip never output it)")

    # Where in the bit was each sample taken?  The record gives the exact
    # step of every IN; the line itself is what a logic analyser on rx saw.
    # Sample j of byte i read the pad SYNC steps earlier.
    in_steps = [i.cycle for i in tl.inputs() if i.kind == "in"]
    phases = []
    for s_ in in_steps:
        # measure against the sender byte the sample really fell in
        start = max((t for t in r["starts"] if t <= s_ - SYNC), default=None)
        if start is None:
            continue
        pos = (s_ - SYNC - start) / r["true_bit"]
        phases.append(pos - int(pos))
    if phases:
        print(f"where samples landed within a bit, vs the real line: "
              f"{min(phases):.2f} .. {max(phases):.2f}  (0 = just after an edge, "
              f"0.5 = middle, near 1 = just before the next edge)")

    ok = text == MESSAGE
    print("result: " + ("CORRECT" if ok else "WRONG"))
    if not ok:
        first = next((i for i, (a, b) in enumerate(zip(text, MESSAGE)) if a != b),
                     min(len(text), len(MESSAGE)))
        expect = MESSAGE[first]
        diff = received[first] ^ expect
        bad_bit = (diff & -diff).bit_length() - 1
        print(f"first wrong byte: #{first}, got {received[first]:#04x} expected "
              f"{expect:#04x} ({chr(expect)!r}); lowest wrong bit is bit {bad_bit}")
        # Run backwards from the step where that byte was complete to the
        # IN that read the wrong bit: the 8 most recent inputs before it.
        visits, step = [], -1
        while (step := tl.forward_find(lambda s: s.pc == got_pc, after=step)) is not None:
            visits.append(step)
        end = visits[first]
        reads = [i for i in tl.inputs() if i.kind == "in" and i.cycle < end][-8:]
        culprit = reads[bad_bit].cycle
        print(f"stepping back from step {end} (byte complete) to the IN that read bit {bad_bit}:")
        for s_ in range(culprit - 2, culprit + 3):
            mark = "   <== read the wrong bit" if s_ == culprit else ""
            print("   " + tl.describe(s_) + mark)
        sampled = culprit - SYNC
        edge = max(t for t, _ in r["waveform"] if t <= sampled)
        level = next(v for t, v in reversed(r["waveform"]) if t <= sampled)
        bit_start = r["starts"][first] + (bad_bit + 1) * r["true_bit"]
        print(f"   the pad was sampled at step {sampled}; the sender's bit {bad_bit} starts at "
              f"step {bit_start:.0f}, so the sample landed {bit_start - sampled:.0f} steps "
              f"early, in the previous bit (level {level}, last edge at step {edge})")
    out_dir.mkdir(exist_ok=True)
    vcd = out_dir / f"demo_uart_rx_{tag or name}.vcd"
    tl.to_vcd(str(vcd), extra={"rx_line": r["waveform"]})
    print(f"VCD of every rebuilt cycle (+ the real rx line): {vcd.relative_to(ROOT)}")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--error", type=float, default=-3.0, help="sender clock error, percent")
    ap.add_argument("--variant", default="both", choices=["buggy", "fixed", "both"])
    args = ap.parse_args()
    out_dir = ROOT / "build"
    if args.variant == "both":
        cases = [("buggy", 0.0), ("buggy", args.error), ("fixed", args.error)]
    else:
        cases = [(args.variant, args.error)]
    results = []
    for name, err in cases:
        tag = f"{name}{'' if err == 0 else f'_{err:+g}pct'}"
        results.append((name, err, analyse(name, run(name == "fixed", err), err, out_dir, tag)))
    print("\nsummary:")
    for name, err, ok in results:
        print(f"  {name:5s} firmware, sender clock {err:+.1f}%: {'correct' if ok else 'WRONG'}")
    expected = {("buggy", 0.0): True, ("buggy", args.error): False, ("fixed", args.error): True}
    return 0 if all(expected.get((n, e), ok) == ok for n, e, ok in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
