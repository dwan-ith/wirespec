"""Replay-exactness co-simulation.

Runs a program on the full chip (host SPI port, pads, recorder) while the
testbench drives the input pins with a seeded random pattern and the host
writes the mailbox at arbitrary times.  Neither stimulus is visible to the
replay.  The host then reads the record back over SPI, ``wirespec.replay``
rebuilds every cycle from the program plus the record, and the rebuilt state
is compared with the RTL's actual state on every cycle.

Usage: python tools/cosim_replay.py [program-name] [--seed N]
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from wirespec import host, isa, replay  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sim  # noqa: E402

TEST = ROOT / "test"

REC_DEPTH = host.REC_DEPTH


# --------------------------------------------------------------- programs
PROGRAMS: dict[str, list[str]] = {
    # Input-dependent branches, delays, calls and mailbox reads.
    "inputs": [
        "setm 0x01",
        "li r0, 0",
        "li r3, 12",
        "loop:",
        "in r1",
        "andi r1, 6",
        "jz skip",
        "add r0, r1",
        "call twice",
        "skip:",
        "mov r2, r1",
        "addi r2, 3",
        "dlyr r2",
        "host r4",
        "xor r0, r4",
        "tog1 0x01",
        "addi r3, 0xfff",
        "jnz loop",
        "halt",
        "twice:",
        "shl r0, 1",
        "ret",
    ],
    # WAITP that matches immediately, after waiting, and on timeout.
    "waits": [
        "setm 0x01",
        "li r1, 2",
        "li r2, 2",
        "li r5, 0",
        "li r3, 10",
        "loop:",
        "waitp r1, r2, 150",
        "waitp r1, r5, 0",
        "tog1 0x01",
        "in r4",
        "addi r3, 0xfff",
        "jnz loop",
        "halt",
    ],
    # Long gaps between inputs: forces TIME packets (dt > 8191).
    "idle": [
        "li r3, 3",
        "loop:",
        "dlyi 4095",
        "dlyi 4095",
        "dlyi 4095",
        "in r1",
        "addi r3, 0xfff",
        "jnz loop",
        "halt",
    ],
    # DLYR longer than 4095 cycles, with input-dependent lengths.  The RTL
    # delay counter was once 12 bits and ran these short; the 1-Wire demo's
    # 480 us bus reset found it.
    "long_delays": [
        "li r3, 4",
        "loop:",
        "in r1",
        "andi r1, 0xe",
        "shl r1, 10",
        "ori r1, 0x123",
        "dlyr r1",
        "li r2, 5000",
        "dlyr r2",
        "addi r3, 0xfff",
        "jnz loop",
        "halt",
    ],
    # More inputs than the buffer holds: replay must stop cleanly at the end
    # of the record and still be exact up to there.
    "overflow": [
        f"li r3, {REC_DEPTH + 90}",     # more INs than the record holds
        "loop:",
        "in r1",
        "add r0, r1",
        "dlyi 7",
        "addi r3, 0xfff",
        "jnz loop",
        "halt",
    ],
}

# LDW/STW: build a table from pin samples, read it back through a pointer with
# an offset, and overwrite an instruction (the TOG1 mask) before running it.
PROGRAMS["memory"] = [
    "setm 0x01",
    "li r6, 6",
    "outer:",
    "li r2, buf",
    "li r3, 5",
    "fill:",
    "in r1",
    "shl r1, 7",
    "stw r1, r2",
    "addi r2, 1",
    "addi r3, -1",
    "jnz fill",
    "li r3, 5",
    "li r2, 4",
    "sum:",
    "ldw r4, r2, buf",
    "add r5, r4",
    "ldw r4, r2, consts",
    "xor r5, r4",
    "addi r2, -1",
    "addi r3, -1",
    "jnz sum",
    "ldw r7, r0, patch",     # copy an instruction's low half ...
    "stw r7, r0, target",    # ... over a NOP: upper byte 0 keeps it a NOP
    "target: nop",
    "patch: tog1 0x01",
    "addi r6, -1",
    "jnz outer",
    "halt",
    "buf: .space 5",
    "consts: .word 0x1111 0x8001 0xFFFF 0 0x00FF",
]
# The same with the data above word 255, where the PC cannot go.
PROGRAMS["memory_high"] = [line.replace("buf:", ".space 250\nbuf:") for line in PROGRAMS["memory"]]
# TX loopback into RX on the same pin, words of odd sizes both ways round,
# a complementary pair, reads of other pins meanwhile, and waiting for idle.
PROGRAMS["shifters"] = [
    "setm 0x31", "li r1, 7", "tcfg r1, 4, diff", "rcfg r1, 4, 13",
    "li r2, 0x5A3C", "li r3, 6",
    "loop:", "tx r2, 16", "in r4", "xor r2, r4", "tx r2, 5", "rx r5", "add r2, r5",
    "addi r3, -1", "jnz loop",
    "tx r0, 0", "li r1, 3", "tcfg r1, 0, msb", "rcfg r1, 1, 9, msb", "tx r2, 11", "setp 0xFF",
    "rx r6", "tx r6, 1", "rx r7", "tx r7, 0", "li r1, 0", "rcfg r1, 0, 1", "halt",
]
# A sample every cycle and a bit every cycle, with no gap between words.
PROGRAMS["shift_fast"] = [
    "setm 0x01", "li r1, 1", "tcfg r1, 0", "rcfg r1, 1, 16", "li r3, 12",
    "loop:", "rx r2", "tx r2, 16", "addi r3, -1", "jnz loop", "tx r0, 0", "halt",
]
PROGRAMS["rx_overrun"] = ["li r1, 2", "rcfg r1, 1, 4", "dlyi 20", "rx r2", "rx r3", "halt"]
PROGRAMS["rx_off"] = ["in r1", "rx r2", "halt"]
# Eight nested calls fit; every level returns to the right place.
PROGRAMS["calls"] = [
    "li r3, 3", "again:", "in r1", "call c1", "addi r3, -1", "jnz again", "halt",
    *[line for n in range(1, 8) for line in (f"c{n}:", f"addi r0, {n}", f"call c{n + 1}", "add r0, r1", "ret")],
    "c8:", "xor r0, r1", "ret",
]
# Faults: a ninth nested call, RET with nothing to return to (after a call has
# been made), and an undefined opcode.  The frozen chip gets all three wrong.
PROGRAMS["call_overflow"] = ["in r1", "deeper:", "addi r0, 1", "call deeper", "halt"]
PROGRAMS["ret_underflow"] = ["in r1", "call sub", "sub: addi r0, 1", "ret"]
PROGRAMS["illegal_op"] = ["in r1", "addi r0, 5", ".word 0xFC0000", "halt"]

# expected core cycles (rough) so the host keeps the chip clocked long enough
BUDGET = {"shifters": 1500, "shift_fast": 400, "rx_overrun": 100, "rx_off": 100, "memory": 900, "memory_high": 900, "calls": 400, "call_overflow": 100, "ret_underflow": 100, "illegal_op": 100,
          "inputs": 400, "waits": 6000, "idle": 37500, "long_delays": 80000,
          "overflow": (REC_DEPTH + 90) * 11 + 200}


@dataclass
class Outcome:
    name: str
    cycles: int = 0
    packets: int = 0
    stopped: bool = False
    truncated: bool = False
    mismatches: list[str] = field(default_factory=list)
    divergence: str = ""

    @property
    def ok(self) -> bool:
        return not self.mismatches and not self.divergence and self.cycles > 0


build_commands = host.build_commands


LAST_STREAM: list[int] = []        # packets the last run_rtl() streamed


def run_rtl(cmds: list[int], seed: int, smask: int = 0, speriod: int = 0, plus=()) -> tuple[list[int], list[tuple]]:
    (TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    proc = sim.run("tb_top.v", sim.TOP_SOURCES,
                   ["+state", f"+seed={seed}", f"+smask={smask:02x}", f"+speriod={speriod}", *plus],
                   f"tb_replay_{seed}")
    resp: list[int] = []
    states: list[tuple] = []
    LAST_STREAM.clear()
    for line in proc.stdout.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p[0] == "PKT":
            LAST_STREAM.append(int(p[1], 16))
        elif p[0] == "ST":
            v = p[1:]
            states.append((
                int(v[0]), int(v[1], 16), tuple(int(x, 16) for x in v[2:10]),
                int(v[10]), int(v[11]), int(v[12], 16), int(v[13], 16), int(v[14], 16),
                int(v[15], 16), int(v[16]), int(v[17], 16), int(v[18]), *map(int, v[19:26]),
            ))
    return resp, states


read_record = host.read_record


def compare(program: isa.Program, packets, rtl_states, *, max_cycles: int = 1_000_000) -> Outcome:
    out = Outcome("")
    try:
        res = replay.replay(program, packets, max_cycles=max_cycles)
    except replay.Divergence as exc:
        out.divergence = str(exc)
        return out
    out.stopped, out.truncated = res.stopped, res.truncated
    rebuilt = [s.as_tuple() for s in res.states]
    # A truncated record rebuilds a prefix of the run; it must match exactly.
    # Past the last packet it is a guess: the packet for an input taken on the
    # very last cycles may still have been on its way out.
    if res.truncated and packets:
        del rebuilt[max(packets[-1].step, 1):]
    n = len(rebuilt)
    if res.stopped and n != len(rtl_states):
        out.mismatches.append(f"replay rebuilt {n} cycles, RTL ran {len(rtl_states)}")
    if n > len(rtl_states):
        out.mismatches.append(f"replay rebuilt {n} cycles, more than RTL's {len(rtl_states)}")
    for i, (r, m) in enumerate(zip(rtl_states, rebuilt)):
        if r != m:
            out.mismatches.append(f"cycle {i + 1}:\n    rtl    {r}\n    replay {m}")
            if len(out.mismatches) > 5:
                break
    out.cycles = min(n, len(rtl_states))
    return out


def run_case(name: str, seed: int, *, corrupt=None, peek: bool = False, stream: bool = False) -> Outcome:
    program = isa.assemble("\n".join(PROGRAMS[name]))
    host_values = [0x0101 * (k + 1) & 0xFFFF for k in range(16)] if name == "inputs" else []
    depth = REC_DEPTH if name == "overflow" else 80
    cmds, stat_idx = build_commands(program.words, BUDGET[name], host_values, depth=depth, stream=stream)
    if peek:   # the host reads instruction memory while the program runs
        first = cmds.index(host.cmd(host.CTRL, host.CTRL_RUN)) + 1
        cmds[first:stat_idx] = [host.cmd(host.RD_IMEM, i % len(program.words)) for i in range(stat_idx - first)]
    speriod = {"inputs": 23, "waits": 97, "idle": 331, "long_delays": 2111, "overflow": 13}.get(name, 17)
    resp, states = run_rtl(cmds, seed, smask=0x0E, speriod=speriod)
    if stream:                 # packets came out on the pins during the run
        words, info = LAST_STREAM[:], host.parse_rec_stat(resp[stat_idx])
    else:
        words, info = read_record(resp, stat_idx)
    if corrupt is not None:
        words = corrupt(list(words))
    packets = replay.decode(words)
    out = compare(program, packets, states)
    out.name = name
    out.resp = resp[:stat_idx]  # type: ignore[attr-defined]
    out.packets = len(words)
    out.rtl_info = info  # type: ignore[attr-defined]
    out.rtl_states = states  # type: ignore[attr-defined]
    out.words = words  # type: ignore[attr-defined]
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", default=list(PROGRAMS))
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    bad = 0
    for name in args.names:
        o = run_case(name, args.seed)
        status = "EXACT" if o.ok else "FAIL"
        print(f"{name:9s} seed={args.seed}: {status}  cycles={o.cycles} packets={o.packets} "
              f"stopped={o.stopped} truncated={o.truncated} rec={o.rtl_info}")
        if o.divergence:
            print(f"  divergence: {o.divergence}")
        for m in o.mismatches:
            print(f"  {m}")
        bad += not o.ok
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
