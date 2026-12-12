"""Demo: a 1-Wire master bug found by stepping backwards through a silicon run.

WireSpec has no 1-Wire hardware.  The protocol is firmware: an open-drain pin,
a bus reset, a presence check, the Read ROM command (0x33), then read slots.
The chip was never designed for it, so this demo is about the recorder, not
about a protocol block.

The firmware has a classic 1-Wire bug.  In a read slot the master pulls the
line low, releases it, and must sample within 15 us of its own falling edge,
because a device sending a 0 only has to hold the line low for 15 us.  This
firmware samples at about 25 us.  Against a device that holds a 0 for 45 us
(legal, and common) it works, so the bug passes on the bench.  Against a
device that holds it for 18 us (also legal) the 0 bits read as 1.

The device is a testbench model the replay never sees.  The host reads the
replay record back over SPI, rebuilds every cycle, and then:

  1. recovers the ROM bytes from the rebuilt registers (the firmware never
     sends them anywhere: they exist only in r1);
  2. measures, from the record alone, how long after the master's own falling
     edge each read slot was sampled -- no logic analyser needed, because the
     master's edges are part of the rebuilt state;
  3. steps backwards from the first wrong byte to the IN that read the wrong
     bit, and from there back to the falling edge that opened its slot.

Timing is standard-speed 1-Wire at the chip's 50 MHz: 50 cycles per us.

Usage: python tools/demo_onewire.py [--variant buggy|fixed|both]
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

US = 50                       # core cycles per microsecond at 50 MHz
ROM = bytes([0x28, 0x4A, 0x53, 0xE1, 0x0B, 0x00, 0x00, 0x78])   # family 0x28, CRC8 valid
NBYTES = 6                    # family code + 5 serial bytes: 48 read slots fit the record
SYNC = 2                      # input synchroniser latency, core steps
SLOT = 65 * US                # read/write slot including recovery
SAMPLE_SPEC_US = 15           # master must sample within 15 us of its falling edge
HOLD_SLOW = 45 * US           # device holds a 0 for 45 us
HOLD_FAST = 18 * US           # device holds a 0 for 18 us (spec minimum is 15)


def firmware(fixed: bool, nbytes: int = NBYTES) -> list[str]:
    # Sample point, measured from the master's falling edge to the pad sample:
    # (1 + 300 + 1 + wait) steps to the IN, minus the synchroniser.
    target = 13 * US if fixed else 25 * US
    wait = target - 299
    rest = SLOT - 310 - wait
    lines = [
        "setod 0x01",         # pin 0 open-drain: 0 pulls low, 1 releases
        "setp 0x01",
        "setm 0x01",
        # bus reset: low 480 us, sample presence at 70 us, finish the 480 us
        "setp 0x00",
        f"li r1, {480 * US - 2}",
        "dlyr r1",
        "setp 0x01",
        f"dlyi {70 * US}",
        "in r7",              # presence: 0 means a device answered
        f"li r1, {410 * US}",
        "dlyr r1",
        # Read ROM (0x33), LSB first
        "li r3, 0x33",
        "li r4, 8",
        "wbit:",
        "mov r2, r3",
        "andi r2, 1",
        "setp 0x00",
        "jnz w1",
        f"dlyi {60 * US}",    # write 0: hold low 60 us
        "setp 0x01",
        f"dlyi {SLOT - 60 * US - 8}",
        "jmp wnext",
        "w1:",
        f"dlyi {6 * US}",     # write 1: low 6 us, then release
        "setp 0x01",
        f"dlyi {SLOT - 6 * US - 7}",
        "wnext:",
        "shr r3, 1",
        "addi r4, 0xfff",
        "jnz wbit",
        # read slots
        f"li r6, {nbytes}",
        "rbyte:",
        "li r1, 0",
        "li r4, 8",
        "rbit:",
        "setp 0x00",
        f"dlyi {6 * US}",     # open the slot: low 6 us
        "setp 0x01",
        f"dlyi {wait}",       # BUG when not fixed: waits until ~25 us
        "in r2",
        "andi r2, 1",
        "shl r2, 7",
        "shr r1, 1",          # LSB first
        "or r1, r2",
        f"dlyi {rest}",
        "addi r4, 0xfff",
        "jnz rbit",
        "got:",
        "addi r6, 0xfff",
        "jnz rbyte",
        "halt",
    ]
    return lines


class Device:
    """Python twin of the testbench 1-Wire device (test/tb_top.v, +ow).

    ``step(t, master_low)`` is called once per core step and returns the
    level the device leaves on the line (1 released, 0 pulled low).
    """

    def __init__(self, hold: int, rom: bytes = ROM):
        self.hold = hold
        self.bits = [(rom[i // 8] >> (i % 8)) & 1 for i in range(8 * len(rom))]
        self.low = False
        self.mprev = False
        self.state = 0
        self.fall = 0
        self.rel = 0
        self.pres = 0
        self.cnt = 0
        self.idx = 0
        self.cmd = 0
        self.armed = False
        self.log: list[tuple[str, int, int]] = []

    def step(self, t: int, master_low: bool) -> int:
        if master_low and not self.mprev:
            self.fall = t
            self.log.append(("M", t, 0))
            if self.state == 2:
                self.armed = True
            if self.state == 3 and self.idx < len(self.bits):
                if not self.bits[self.idx]:
                    self.low, self.rel = True, t + self.hold
                    self.log.append(("D", t, 0))
                self.idx += 1
        if not master_low and self.mprev and t - self.fall >= 400 * US:
            self.state, self.pres = 1, t + 30 * US
        if self.state == 1 and t == self.pres:
            self.low, self.rel = True, t + 120 * US
            self.state, self.cnt, self.armed = 2, 0, False
            self.log.append(("D", t, 0))
        if self.state == 2 and self.armed and t == self.fall + 30 * US:
            self.cmd = (self.cmd >> 1) | ((0 if master_low else 1) << 7)
            self.cnt += 1
            self.armed = False
            if self.cnt == 8:
                self.state = 3 if self.cmd == 0x33 else 0
                self.idx = 0
        if self.low and t == self.rel:
            self.low = False
            self.log.append(("D", t, 1))
        self.mprev = master_low
        return 0 if self.low else 1


def run_rtl(fixed: bool, hold: int) -> dict:
    program = isa.assemble(firmware(fixed))
    budget = 480 * US + 480 * US + 8 * SLOT + 8 * NBYTES * SLOT + 2000
    cmds, stat_idx = cr.build_commands(program.words, budget, [])
    (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    out_bin = "/tmp/tb_demo_onewire.out"
    cmd = (
        f"cd {cr.WSL_ROOT}/test && {cr.IVERILOG} -g2012 -DWS_SIM -I ../src -o {out_bin} tb_top.v "
        + " ".join(f"../src/{f}" for f in cr.SOURCES.split())
        + f" && {cr.VVP} {out_bin} +ow +ow_hold={hold} +ext=01"
    )
    proc = subprocess.run(["wsl", "-d", "Ubuntu", "--", "bash", "-lc", cmd],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(proc.stderr or proc.stdout)
    resp, dev_log = [], []
    for line in proc.stdout.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p[0] == "OWM":
            dev_log.append(("M", int(p[1]), 0))
        elif p[0] == "OWD":
            dev_log.append(("D", int(p[1]), int(p[2])))
    words, info = cr.read_record(resp, stat_idx)
    return {"program": program, "timeline": Timeline.from_record(program, words),
            "words": words, "info": info, "dev_log": dev_log}


def master_falls(tl: Timeline) -> list[int]:
    """Steps on which the master pulled pin 0 low, from the rebuilt state."""
    out, prev = [], 1
    for step in range(tl.end):
        s = tl.at(step)
        low = (s.oe & 1) and not (s.out_shadow & 1)
        level = 0 if low else 1
        if prev and not level:
            out.append(step)
        prev = level
    return out


def received(tl: Timeline, program: isa.Program) -> bytes:
    got = program.labels["got"]
    out, step = [], -1
    while (step := tl.forward_find(lambda s: s.pc == got, after=step)) is not None:
        out.append(tl.at(step).regs[1] & 0xFF)
    return bytes(out)


def sample_offsets(tl: Timeline) -> list[tuple[int, int, int]]:
    """(IN step, slot's falling-edge step, offset in steps) for each read slot."""
    falls = master_falls(tl)
    ins = [i for i in tl.inputs() if i.kind == "in"][1:]   # first IN is presence
    out = []
    for i in ins:
        edge = max(f for f in falls if f < i.cycle)
        out.append((i.cycle, edge, i.cycle - SYNC - edge))
    return out


def analyse(name: str, r: dict, hold: int, out_dir: Path, tag: str) -> bool:
    tl: Timeline = r["timeline"]
    prog = r["program"]
    print(f"\n=== {name} firmware, device holds a 0 for {hold / US:.0f} us ===")
    print(f"record: {len(r['words'])} packets, {r['info']}, replay stopped={tl.result.stopped}")
    presence = [i for i in tl.inputs() if i.kind == "in"][0]
    print(f"presence pulse seen: {'yes' if presence.value & 1 == 0 else 'NO'}")
    text = received(tl, prog)
    want = ROM[:NBYTES]
    print(f"device ROM   {want.hex(' ')}")
    print(f"master read  {text.hex(' ')}   (recovered from rebuilt registers; never output)")
    offs = sample_offsets(tl)
    lo, hi = min(o for *_, o in offs) / US, max(o for *_, o in offs) / US
    print(f"read slots sampled {lo:.2f} .. {hi:.2f} us after the master's own falling edge "
          f"(from the record alone; spec: within {SAMPLE_SPEC_US} us)")
    ok = text == want
    print("result: " + ("CORRECT" if ok else "WRONG"))
    if not ok:
        first = next(i for i, (a, b) in enumerate(zip(text, want)) if a != b)
        diff = text[first] ^ want[first]
        bad_bit = (diff & -diff).bit_length() - 1
        print(f"first wrong byte: #{first}, read {text[first]:#04x}, device sent {want[first]:#04x}; "
              f"lowest wrong bit is bit {bad_bit} (sent {(want[first] >> bad_bit) & 1}, "
              f"read {(text[first] >> bad_bit) & 1})")
        culprit, edge, off = offs[8 * first + bad_bit]
        print("stepping back to the IN that read it, then to the edge that opened its slot:")
        print("   " + tl.describe(edge) + "   <== master pulls the line low (slot opens)")
        print("   ...")
        for s_ in range(culprit - 1, culprit + 2):
            mark = "   <== read the wrong bit" if s_ == culprit else ""
            print("   " + tl.describe(s_) + mark)
        print(f"   the pad was sampled {off} steps = {off / US:.2f} us after the falling edge; "
              f"a device only has to hold a 0 for {SAMPLE_SPEC_US} us")
        # Device side (what a logic analyser would show): when did it let go?
        falls = master_falls(tl)
        m_dev = [t for k, t, _ in r["dev_log"] if k == "M"]
        delta = m_dev[0] - falls[0]
        assert all(a - b == delta for a, b in zip(m_dev, falls)), "device/replay step skew"
        edge_dev = edge + delta
        rel = next((t for k, t, v in r["dev_log"] if k == "D" and v == 1 and t > edge_dev), None)
        if rel is not None:
            print(f"   device trace: it pulled low at the edge and released after "
                  f"{(rel - edge_dev) / US:.2f} us, so the sample read the released line")
    out_dir.mkdir(exist_ok=True)
    vcd = out_dir / f"demo_onewire_{tag}.vcd"
    m_dev = [t for k, t, _ in r["dev_log"] if k == "M"]
    delta = (m_dev[0] - master_falls(tl)[0]) if m_dev else 0
    dev_wave = [(0, 1)] + [(t - delta, v) for k, t, v in r["dev_log"] if k == "D"]
    tl.to_vcd(str(vcd), extra={"device_pull_released": dev_wave})
    print(f"VCD of every rebuilt cycle (+ the device's drive): {vcd.relative_to(ROOT)}")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="both", choices=["buggy", "fixed", "both"])
    args = ap.parse_args()
    if args.variant == "both":
        cases = [("buggy", HOLD_SLOW), ("buggy", HOLD_FAST), ("fixed", HOLD_FAST)]
    else:
        cases = [(args.variant, HOLD_FAST)]
    results = []
    for name, hold in cases:
        tag = f"{name}_{hold // US}us"
        results.append((name, hold, analyse(name, run_rtl(name == "fixed", hold), hold,
                                            ROOT / "build", tag)))
    print("\nsummary:")
    for name, hold, ok in results:
        print(f"  {name:5s} firmware, device holds 0 for {hold // US} us: {'correct' if ok else 'WRONG'}")
    expected = {("buggy", HOLD_SLOW): True, ("buggy", HOLD_FAST): False, ("fixed", HOLD_FAST): True}
    return 0 if all(expected.get((n, h), ok) == ok for n, h, ok in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
