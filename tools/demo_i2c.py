"""Demo: an I2C target written after the hardware freeze, and its bug.

WireSpec has no I2C block.  This is firmware only, written after the RTL was
frozen (git tag hw-freeze): the chip acts as an I2C *target* at address 0x50
on two open-drain pins (pin 0 SCL, pin 1 SDA).  It

  * watches for START and shifts in the address byte on SCL edges,
  * ACKs its own address and stays silent (NACK) for any other,
  * holds SCL low (clock stretching) while it fetches the byte to return
    from the host mailbox, then
  * shifts the byte out, MSB first, and reads the controller's ACK/NACK.

The firmware has a real I2C bug.  To end the stretch it releases SCL and
*then* puts bit 7 on SDA.  SDA is still low from the ACK, so if bit 7 is 1,
SDA rises while SCL is high: on an I2C bus that is a STOP condition in the
middle of a byte.  The byte still arrives, so a lenient bench passes it, and
with data whose bit 7 is 0 nothing is visible at all.  A controller that
checks for bus errors (the testbench one does) flags it.

The controller is a testbench model the replay never sees.  The host reads
the record back over SPI, rebuilds every cycle, and then:

  1. recovers the address the target received, and the byte it returned
     (the HOST read is in the record);
  2. measures from the record alone how long the target stretched the clock;
  3. steps backwards from the controller's bus error to the instruction that
     released SCL, and shows SDA moving after it.

Usage: python tools/demo_i2c.py [--variant buggy|fixed|both]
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

US = 50                  # core cycles per microsecond at 50 MHz
HALF = 250               # controller SCL half period: 100 kHz
IDLE = 1000              # controller idles this long before START
ADDR = 0x50              # our 7-bit address
LOOKUP = 400             # cycles the target spends "fetching" the byte
GOOD, BAD = 0x42, 0xA5   # bit 7 clear: bug invisible; bit 7 set: bug fires
SCL, SDA = 1, 2


def firmware(fixed: bool) -> list[str]:
    early = [] if fixed else ["set1 0x01"]          # BUG: end the stretch first
    late = ["set1 0x01"] if fixed else []           # fix: put the bit on SDA, then release SCL
    return [
        "setod 0x03",          # SCL and SDA open-drain: 0 pulls low, 1 releases
        "setp 0x03",
        "setm 0x03",
        "li r1, 1",            # r1: SCL mask / SCL-high value
        "li r3, 3",            # r3: both pins
        "idle:",
        "waitp r3, r3, 0",     # bus free: SCL and SDA high
        "waitp r3, r1, 0",     # START: SDA low while SCL high
        "waitp r1, r0, 0",     # SCL low: the first address bit comes next
        "call rx",
        f"li r7, {ADDR << 1 | 1}",
        "cmp r4, r7",
        "jz us",
        "waitp r1, r1, 0",     # not ours: let the ACK clock pass, SDA released (NACK)
        "waitp r1, r0, 0",
        "jmp idle",
        "us:",
        "clr1 0x02",           # ACK: pull SDA low for the ninth clock
        "waitp r1, r1, 0",
        "waitp r1, r0, 0",
        "clr1 0x01",           # hold SCL low: clock stretching
        "host r4",             # fetch the byte to return
        f"dlyi {LOOKUP}",      # the fetch takes 8 us
        *early,
        "li r5, 8",
        "txl:",
        "mov r6, r4",
        "andi r6, 0x80",
        "jz t0",
        "set1 0x02",           # bit 1: release SDA
        "jmp t1",
        "t0:",
        "clr1 0x02",           # bit 0: pull SDA low
        "t1:",
        *late,
        "waitp r1, r1, 0",     # controller samples while SCL is high
        "waitp r1, r0, 0",
        "shl r4, 1",
        "addi r5, -1",
        "jnz txl",
        "set1 0x02",           # release SDA for the controller's ACK/NACK
        "waitp r1, r1, 0",
        "in r6",               # bit 1: 0 = ACK (wants more), 1 = NACK (done)
        "waitp r1, r0, 0",
        "jmp idle",
        "rx:",                 # shift in a byte, MSB first; entered and left with SCL low
        "li r4, 0",
        "li r5, 8",
        "rxl:",
        "waitp r1, r1, 0",
        "in r6",
        "shl r4, 1",
        "shr r6, 1",
        "andi r6, 1",
        "or r4, r6",
        "waitp r1, r0, 0",
        "addi r5, -1",
        "jnz rxl",
        "ret",
    ]


class Controller:
    """Python twin of the testbench I2C controller (test/tb_top.v, +i2c).

    ``step(t, chip_scl_low, chip_sda_low)`` is called once per core step and
    returns the controller's drive as external pin levels (bit 0 SCL, bit 1
    SDA; 1 = released).
    """

    def __init__(self, addr_byte: int = ADDR << 1 | 1):
        self.addr_byte = addr_byte
        self.scl_low = self.sda_low = False
        self.scl = self.sda = 1
        self.prev = (1, 1)
        self.mon = False
        self.error: int | None = None
        self.nack: int | None = None
        self.byte: int | None = None
        self.t = 0
        self._script = self._run()

    def step(self, t: int, chip_scl_low: bool, chip_sda_low: bool) -> int:
        self.t = t
        next(self._script, None)
        self.scl = 0 if (chip_scl_low or self.scl_low) else 1
        self.sda = 0 if (chip_sda_low or self.sda_low) else 1
        if (self.mon and self.scl and self.prev[0] and self.sda != self.prev[1]
                and self.error is None):
            self.error = t
        self.prev = (self.scl, self.sda)
        return (0 if self.scl_low else SCL) | (0 if self.sda_low else SDA)

    # --- the script; each ``yield`` is one cycle
    def _wait(self, n):
        for _ in range(n):
            yield

    def _high(self):
        self.scl_low = False
        yield
        while not self.scl:
            yield

    def _wbit(self, b):
        self.sda_low = not b
        yield from self._wait(HALF)
        yield from self._high()
        yield from self._wait(HALF)
        self.scl_low = True

    def _rbit(self, out):
        self.sda_low = False
        yield from self._wait(HALF)
        yield from self._high()
        yield from self._wait(HALF // 2)
        out.append(self.sda)
        yield from self._wait(HALF - HALF // 2)
        self.scl_low = True

    def _run(self):
        yield from self._wait(IDLE)
        self.sda_low = True
        yield from self._wait(HALF)
        self.scl_low, self.mon = True, True
        for k in range(7, -1, -1):
            yield from self._wbit((self.addr_byte >> k) & 1)
        ack: list[int] = []
        yield from self._rbit(ack)
        if ack[0]:
            self.nack = self.t
        else:
            bits: list[int] = []
            for _ in range(8):
                yield from self._rbit(bits)
            yield from self._wbit(1)
            self.byte = int("".join(map(str, bits)), 2)
        self.mon = False
        self.sda_low = True
        yield from self._wait(HALF)
        yield from self._high()
        yield from self._wait(HALF)
        self.sda_low = False
        while True:
            yield


def run_rtl(fixed: bool, value: int, addr_byte: int = ADDR << 1 | 1) -> dict:
    program = isa.assemble(firmware(fixed))
    budget = IDLE + 20 * 2 * HALF + LOOKUP + 4000
    cmds, stat_idx = cr.build_commands(program.words, budget, [], mailbox=value)
    (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    proc = sim.run("tb_top.v", sim.TOP_SOURCES, ["+i2c", f"+i2c_addr={addr_byte:02x}", "+ext=03"],
                   "tb_demo_i2c")
    resp, ctl = [], {"error": None, "nack": None, "byte": None, "chip": []}
    for line in proc.stdout.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p[0] == "I2CE":
            ctl["error"] = int(p[1])
        elif p[0] == "I2CN":
            ctl["nack"] = int(p[1])
        elif p[0] == "I2CR":
            ctl["byte"] = int(p[2], 16)
        elif p[0] == "I2CS":
            ctl["chip"].append((int(p[1]), int(p[2]), int(p[3])))
    words, info = cr.read_record(resp, stat_idx)
    return {"program": program, "timeline": Timeline.from_record(program, words),
            "words": words, "info": info, "ctl": ctl}


def run_model(fixed: bool, value: int, addr_byte: int = ADDR << 1 | 1,
              cycles: int = 40_000) -> dict:
    """The same run on the reference model, with the Python controller."""
    from wirespec import replay
    from wirespec.model import Machine, Pin
    program = isa.assemble(firmware(fixed))
    pins = [Pin(f"p{i}", "io" if i < 2 else "in", idle=1 if i < 2 else 0, index=i) for i in range(8)]
    m = Machine(program, pins, [])
    m.set_external(SCL | SDA)
    m.host_data = value
    c, ext = Controller(addr_byte), SCL | SDA
    for t in range(cycles):
        level = c.step(t, bool(m.oe & m.od & SCL and not m.out_shadow & SCL),
                       bool(m.oe & m.od & SDA and not m.out_shadow & SDA))
        if level != ext:
            ext = level
            m.set_external(level)
        m.step()
    words = replay.encode(replay.model_record(m))
    return {"program": program, "timeline": Timeline.from_record(program, words),
            "words": words, "machine": m, "controller": c}


# ------------------------------------------------- analysis from the record
def chip_drive(s) -> tuple[int, int]:
    """(SCL, SDA) as the chip drives them in a rebuilt state (1 = released)."""
    def rel(i):
        return 0 if (s.oe >> i) & 1 and (s.od >> i) & 1 and not (s.out_shadow >> i) & 1 else 1
    return rel(0), rel(1)


def drive_changes(tl: Timeline) -> list[tuple[int, int, int]]:
    """(step, scl, sda) for every change of the chip's drive, from the record."""
    out, prev = [], (1, 1)
    for step in range(tl.end):
        d = chip_drive(tl.at(step))
        if d != prev:
            out.append((step, *d))
            prev = d
    return out


def address_received(tl: Timeline, program: isa.Program) -> int | None:
    after_rx = program.labels["rx"]  # r4 holds the address once rx returns to the caller
    ret_pc = program.words.index(isa.encode(isa.CALL, imm=after_rx)) + 1
    step = tl.forward_find(lambda s: s.pc == ret_pc)
    return None if step is None else tl.at(step).regs[4] & 0xFF


def stretches(tl: Timeline) -> list[tuple[int, int]]:
    """(start, end) steps of each interval the chip held SCL low."""
    out, start = [], None
    for step, scl, _ in drive_changes(tl):
        if not scl and start is None:
            start = step
        elif scl and start is not None:
            out.append((start, step))
            start = None
    return out


def sda_moves_after_release(tl: Timeline) -> tuple[int, int] | None:
    """If the chip changed SDA within a few steps *after* releasing SCL at the
    end of a stretch, return (release step, SDA change step)."""
    ch = drive_changes(tl)
    for (s0, scl0, sda0), (s1, scl1, sda1) in zip(ch, ch[1:]):
        prev = next((c for c in reversed(ch) if c[0] < s0), (0, 1, 1))
        if prev[1] == 0 and scl0 == 1 and sda1 != sda0 and scl1 == 1 and s1 - s0 < 2 * US:
            return s0, s1
    return None


def analyse(name: str, value: int, r: dict, out_dir: Path, tag: str) -> bool:
    tl: Timeline = r["timeline"]
    prog = r["program"]
    ctl = r["ctl"]
    print(f"\n=== {name} firmware, byte to return {value:#04x} ===")
    print(f"record: {len(r['words'])} packets, {r['info']}")
    addr = address_received(tl, prog)
    print(f"address byte the target received: {addr:#04x}  (from the rebuilt r4)")
    host = [i.value for i in tl.inputs() if i.kind == "host"]
    print(f"byte it fetched while stretching: {host[0]:#04x}  (HOST read, in the record)")
    st = stretches(tl)
    for a, b in st:
        print(f"clock stretched: SCL held low for {(b - a) / US:.2f} us (steps {a}..{b})")
    print(f"controller read {ctl['byte']:#04x}; bus error: "
          f"{'none' if ctl['error'] is None else 'SDA changed while SCL was high'}")
    ok = ctl["error"] is None and ctl["byte"] == value
    hazard = sda_moves_after_release(tl)
    if hazard is not None:
        rel, mv = hazard
        print("stepping back from the bus error to the instruction that ended the stretch:")
        for s_ in range(rel - 1, mv + 2):
            mark = ""
            if s_ == rel:
                mark = "   <== releases SCL (stretch over, SCL goes high)"
            elif s_ == mv:
                mark = "   <== then moves SDA, with SCL already high"
            print("   " + tl.describe(s_) + mark)
        print(f"   SDA moved {mv - rel} steps after SCL was released: "
              f"a STOP condition in the middle of the byte")
        if ctl["chip"]:
            # Align testbench time with replay steps on the chip's first drive change.
            delta = ctl["chip"][0][0] - drive_changes(tl)[0][0]
            assert all(t - s == delta for (t, *_), (s, *_) in zip(ctl["chip"], drive_changes(tl))), \
                "controller/replay step skew"
            if ctl["error"] is not None:
                print(f"   the controller flagged it at step {ctl['error'] - delta} "
                      f"(its own clock), {ctl['error'] - delta - mv} step(s) after the SDA change")
    print("result: " + ("CLEAN" if ok else "BUS ERROR" if ctl["error"] is not None else "WRONG"))
    out_dir.mkdir(exist_ok=True)
    vcd = out_dir / f"demo_i2c_{tag}.vcd"
    tl.to_vcd(str(vcd))
    print(f"VCD of every rebuilt cycle: {vcd.relative_to(ROOT)}")
    return ok


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", default="both", choices=["buggy", "fixed", "both"])
    args = ap.parse_args()
    if args.variant == "both":
        cases = [("buggy", GOOD), ("buggy", BAD), ("fixed", BAD)]
    else:
        cases = [(args.variant, BAD)]
    results = []
    for name, value in cases:
        r = run_rtl(name == "fixed", value)
        results.append((name, value, analyse(name, value, r, ROOT / "build", f"{name}_{value:02x}")))
    r = run_rtl(True, BAD, addr_byte=0x91)
    print(f"\n=== controller addresses 0x48 (not us) ===\ncontroller saw "
          f"{'NACK' if r['ctl']['nack'] is not None else 'ACK'}; target received "
          f"{address_received(r['timeline'], r['program']):#04x} and stayed silent")
    nack_ok = r["ctl"]["nack"] is not None
    print("\nsummary:")
    for name, value, ok in results:
        print(f"  {name:5s} firmware, byte {value:#04x}: {'clean' if ok else 'BUS ERROR'}")
    print(f"  wrong address: {'NACK' if nack_ok else 'ACK (wrong)'}")
    expected = {("buggy", GOOD): True, ("buggy", BAD): False, ("fixed", BAD): True}
    return 0 if nack_ok and all(expected.get((n, v), ok) == ok for n, v, ok in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
