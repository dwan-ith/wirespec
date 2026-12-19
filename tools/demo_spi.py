"""Demo: an SPI peripheral written after the hardware freeze, and its speed limit.

WireSpec has no SPI-target block (its own host port is a separate, fixed SPI
slave).  This is firmware only, written after the RTL was frozen (git tag
hw-freeze): the chip acts as a mode-0 SPI *target* on pins 0 SCLK, 1 MOSI,
2 CS_N and 3 MISO.  After CS falls it shifts in a command byte on the rising
edges of SCLK and answers READ ID (0x9F) or READ STATUS (0x05) with one byte,
shifted out on MISO so that each bit is valid before the next rising edge.

A bit-banged target is a CPU racing the clock: after each falling edge it has
half a clock period to put the next bit on MISO.  The buggy firmware works out
each bit *after* the falling edge, and for the first response bit it also
decodes the command there.  At 1 MHz that fits.  At 1.8 MHz the first bit
arrives after the controller has already sampled, so READ ID returns 0xDA
instead of 0x5A.  The fixed firmware decodes while SCLK is still high after
the eighth bit, and prepares every bit before the edge it goes out on.

The controller is a testbench model the replay never sees.  From the record
alone the host rebuilds every cycle and:

  1. recovers the command the target decoded, and the byte it meant to send;
  2. measures, for every response bit, when the target set MISO relative to
     the controller's falling edge before it and the sampling (rising) edge
     after it -- its setup margin, without a logic analyser.  Edge times
     come from the WAITPs that waited for them; when a WAITP found its edge
     had already passed, the record only bounds the edge, and the output
     says so;
  3. steps back from the wrong bit to the falling edge and forward to the
     late MISO update, showing the instructions in between.

Usage: python tools/demo_spi.py [--variant buggy|fixed|both]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from wirespec import isa  # noqa: E402
from wirespec.timetravel import Timeline  # noqa: E402
import cosim_replay as cr  # noqa: E402
import sim  # noqa: E402

US = 50
SYNC = 2                 # input synchroniser latency, core steps
IDLE = 500               # controller idles this long before CS falls
SLOW, FAST = 25, 14      # SCLK half periods: 1 MHz and 1.79 MHz at 50 MHz
READ_ID, READ_STATUS = 0x9F, 0x05
ID, STATUS = 0x5A, 0x00
SCLK, MOSI, CS, MISO = 1, 2, 4, 8


def firmware(fixed: bool) -> list[str]:
    head = [
        "setm 0x08",           # MISO is the only output
        "setp 0x08",           # MISO idles high
        "li r1, 1",            # r1: SCLK mask / SCLK-high value
        "li r2, 4",            # r2: CS_N mask
        "idle:",
        "waitp r2, r2, 0",     # CS_N high: deselected
        "waitp r2, r0, 0",     # CS_N falls: selected
        "li r4, 0",
        "li r5, 8",
        "rxl:",
        "waitp r1, r1, 0",     # SCLK rises: sample MOSI
        "in r6",
        "shl r4, 1",
        "shr r6, 1",
        "andi r6, 1",
        "or r4, r6",
    ]
    decode = [
        f"li r7, {READ_STATUS}",
        "cmp r4, r7",
        "jz status",
        f"li r7, {READ_ID}",
        "cmp r4, r7",
        "jnz idle",            # unknown command: stay off the bus
        f"li r4, {ID}",
        "jmp send",
        "status:",
        f"li r4, {STATUS}",
        "send:",
        "li r5, 8",
    ]
    if not fixed:
        return head + [
            "waitp r1, r0, 0",     # SCLK falls
            "addi r5, -1",
            "jnz rxl",
            *decode,               # BUG: decoded after the eighth falling edge
            "txl:",
            "mov r6, r4",          # BUG: next bit worked out after the edge
            "andi r6, 0x80",
            "jz t0",
            "set1 0x08",
            "jmp t1",
            "t0:",
            "clr1 0x08",
            "t1:",
            "shl r4, 1",
            "waitp r1, r1, 0",     # SCLK rises: the controller samples MISO
            "waitp r1, r0, 0",     # SCLK falls: next bit
            "addi r5, -1",
            "jnz txl",
            "setp 0x08",
            "jmp idle",
        ]
    return head + [
        "addi r5, -1",
        "jz got",                  # eighth bit sampled: decode while SCLK is high
        "waitp r1, r0, 0",
        "jmp rxl",
        "got:",
        *decode,
        "txl:",
        "mov r6, r4",              # prepare the bit before its edge
        "shl r4, 1",
        "andi r6, 0x80",           # Z = bit is 0 (after shl, which also sets Z)
        "waitp r1, r0, 0",         # SCLK falls
        "jz t0",
        "set1 0x08",
        "jmp t1",
        "t0:",
        "clr1 0x08",
        "t1:",
        "waitp r1, r1, 0",         # SCLK rises: the controller samples MISO
        "addi r5, -1",
        "jnz txl",
        "waitp r1, r0, 0",
        "setp 0x08",
        "jmp idle",
    ]


class Controller:
    """Python twin of the testbench SPI controller (test/tb_top.v, +spi).

    ``step(t, miso)`` is called once per core step with the chip's MISO and
    returns the controller's pins as external levels.
    """

    def __init__(self, half: int, cmd: int = READ_ID):
        self.half, self.cmd = half, cmd
        self.sclk, self.mosi, self.cs_n = 0, 0, 1
        self.miso = 1
        self.rx: int | None = None
        self.samples: list[int] = []     # t of each rising edge (= sample)
        self.t = 0
        self._script = self._run()

    def step(self, t: int, miso: int) -> int:
        self.t, self.miso = t, miso
        next(self._script, None)
        return self.sclk * SCLK | self.mosi * MOSI | self.cs_n * CS

    def _wait(self, n):
        for _ in range(n):
            yield

    def _run(self):
        yield from self._wait(IDLE)
        self.cs_n = 0
        yield from self._wait(self.half)
        rx = 0
        for k in range(15, -1, -1):
            self.mosi = (self.cmd >> (k - 8)) & 1 if k >= 8 else 0
            yield from self._wait(self.half)
            self.sclk = 1
            self.samples.append(self.t + 1)
            yield
            bit = self.miso
            if k < 8:
                rx |= bit << k
            yield from self._wait(self.half - 1)
            self.sclk = 0
        yield from self._wait(self.half)
        self.cs_n = 1
        self.rx = rx
        while True:
            yield


def run_model(fixed: bool, half: int, cmd: int = READ_ID, cycles: int = 3000) -> dict:
    from wirespec import replay
    from wirespec.model import Machine, Pin
    program = isa.assemble(firmware(fixed))
    pins = [Pin(f"p{i}", "out" if i == 3 else "in", idle=1 if i == 2 else 0, index=i) for i in range(8)]
    m = Machine(program, pins, [])
    m.set_external(CS)
    c, ext = Controller(half, cmd), CS
    for t in range(cycles):
        level = c.step(t, (m.out_shadow >> 3) & 1 if m.oe & MISO else 1)
        if level != ext:
            ext = level
            m.set_external(level)
        m.step()
    words = replay.encode(replay.model_record(m))
    return {"program": program, "timeline": Timeline.from_record(program, words),
            "words": words, "machine": m, "controller": c}


def run_rtl(fixed: bool, half: int, cmd: int = READ_ID) -> dict:
    program = isa.assemble(firmware(fixed))
    budget = IDLE + 18 * 2 * half + 2000
    cmds, stat_idx = cr.build_commands(program.words, budget, [])
    (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    proc = sim.run("tb_top.v", sim.TOP_SOURCES,
                   ["+spi", f"+spi_half={half}", f"+spi_cmd={cmd:02x}", "+ext=04"], "tb_demo_spi")
    resp, ctl = [], {"rx": None, "miso": []}
    for line in proc.stdout.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p[0] == "SPIR":
            ctl["rx"] = int(p[2], 16)
        elif p[0] == "SPIO":
            ctl["miso"].append((int(p[1]), int(p[2])))
    words, info = cr.read_record(resp, stat_idx)
    return {"program": program, "timeline": Timeline.from_record(program, words),
            "words": words, "info": info, "ctl": ctl}


# ------------------------------------------------- analysis from the record
def reply_byte(tl: Timeline, program: isa.Program) -> int | None:
    step = tl.forward_find(lambda s: s.pc == program.labels["txl"])
    return None if step is None else tl.at(step - 1).regs[4] & 0xFF


def miso_changes(tl: Timeline) -> list[int]:
    out, prev = [], 1
    for step in range(tl.end):
        v = (tl.at(step).out_shadow >> 3) & 1
        if v != prev:
            out.append(step)
            prev = v
    return out


def _edges(tl: Timeline, program: isa.Program, want: str) -> list[tuple[int, bool]]:
    """(edge step, exact) for each SCLK edge a WAITP of kind ``want`` saw.

    The WAITP matches SYNC steps after the pad changed.  If it had been
    waiting, that pins the edge exactly; if it matched on the step it was
    issued, the edge came at or before that, and only the bound is known.
    """
    text = "waitp r1, r1, 0" if want == "rise" else "waitp r1, r0, 0"
    pcs = {pc for pc, w in enumerate(program.words) if isa.disasm(w) == text}
    out = []
    for i in tl.inputs():
        if i.kind == "wait" and i.pc in pcs and i.value:
            out.append((i.cycle - SYNC, tl.instruction(i.cycle) == "(waiting on pins)"))
    return out


def bit_timing(tl: Timeline, program: isa.Program) -> list[dict]:
    """For each response bit: the step MISO was set, the falling edge before
    it, the rising (sampling) edge after it, and the setup margin
    (rise - set; the bit is sampled with the state *before* the rise)."""
    falls, rises = _edges(tl, program, "fall"), _edges(tl, program, "rise")
    sets = [s for s in range(tl.end) if tl.instruction(s) in ("set1 0x08", "clr1 0x08")]
    out = []
    for d in sets:
        fall = max((f for f in falls if f[0] <= d), default=None)
        rise = min((r for r in rises if r[0] + SYNC > d), default=None)
        if fall is None or rise is None:
            continue
        out.append({"set": d, "fall": fall[0], "latency": d - fall[0], "latency_exact": fall[1],
                    "rise": rise[0], "margin": rise[0] - d, "margin_exact": rise[1]})
    return out


def analyse(name: str, half: int, r: dict, out_dir: Path, tag: str) -> bool:
    tl: Timeline = r["timeline"]
    prog = r["program"]
    got = r["ctl"]["rx"]
    print(f"\n=== {name} firmware, SCLK {US / (2 * half):.2f} MHz (half period {half} steps) ===")
    print(f"record: {len(r['words'])} packets, {r['info']}")
    reply = reply_byte(tl, prog)
    print(f"target decoded READ ID and loaded reply {reply:#04x}  (from the rebuilt r4)")
    bits = bit_timing(tl, prog)
    print("bit  MISO set   after fall   before sampling edge")
    for k, b in zip(range(7, -1, -1), bits):
        lat = f"{b['latency']:3d}" + ("" if b["latency_exact"] else "+")
        if b["margin_exact"]:
            mar = f"{b['margin']:3d}"
        else:
            mar = f"<={b['margin']}" if b["margin"] > 0 else "  none: edge came first"
        print(f" {k}   step {b['set']:5d}  {lat:>5s} steps    {mar}")
    print(f"controller read {got:#04x}")
    ok = got == ID
    if not ok:
        first = next(k for k in range(7, -1, -1) if ((got ^ ID) >> k) & 1)
        b = bits[7 - first]
        print(f"first wrong bit: bit {first}; stepping back from where MISO was set to the "
              f"falling edge before it:")
        print("   " + tl.describe(b["fall"]) + "   <== SCLK falls at the pad (core sees it 2 steps later)")
        print("   ...")
        for s_ in range(b["set"] - 3, b["set"] + 1):
            mark = "   <== MISO set" if s_ == b["set"] else ""
            print("   " + tl.describe(s_) + mark)
        print(f"   {b['latency']} steps after the falling edge; the controller samples "
              f"{half} steps after it")
    print("result: " + ("CORRECT" if ok else "WRONG"))
    out_dir.mkdir(exist_ok=True)
    vcd = out_dir / f"demo_spi_{tag}.vcd"
    tl.to_vcd(str(vcd))
    print(f"VCD of every rebuilt cycle: {vcd.relative_to(ROOT)}")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="both", choices=["buggy", "fixed", "both"])
    args = ap.parse_args()
    if args.variant == "both":
        cases = [("buggy", SLOW), ("buggy", FAST), ("fixed", FAST)]
    else:
        cases = [(args.variant, FAST)]
    results = []
    for name, half in cases:
        r = run_rtl(name == "fixed", half)
        results.append((name, half, analyse(name, half, r, ROOT / "build", f"{name}_{half}")))
    print("\nsummary:")
    for name, half, ok in results:
        print(f"  {name:5s} firmware at {US / (2 * half):.2f} MHz: {'correct' if ok else 'WRONG'}")
    expected = {("buggy", SLOW): True, ("buggy", FAST): False, ("fixed", FAST): True}
    return 0 if all(expected.get((n, h), ok) == ok for n, h, ok in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
