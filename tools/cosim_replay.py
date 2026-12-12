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
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from wirespec import isa, replay  # noqa: E402

TEST = ROOT / "test"
WSL_ROOT = "/mnt/c/Users/aacer/Documents/JaneStreet-Fab"
IVERILOG = "~/opt/iverilog/usr/bin/iverilog"
VVP = "~/opt/iverilog/usr/bin/vvp"
SOURCES = ("tt_um_wirespec.v ws_core.v ws_mon_rule.v ws_monitor.v "
           "ws_host.v ws_rec.v")

REC_DEPTH = 64
CTRL, WR_DATA = 0x6, 0x5
RD_REC, RD_REC_STAT, RD_STATUS = 0x2 << 20, 0x4 << 20, 0x8 << 20
SPI_CLOCKS = 4 + 48 * 8 + 6   # clocks per host transaction in tb_top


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
        "li r3, 150",
        "loop:",
        "in r1",
        "add r0, r1",
        "dlyi 7",
        "addi r3, 0xfff",
        "jnz loop",
        "halt",
    ],
}

# expected core cycles (rough) so the host keeps the chip clocked long enough
BUDGET = {"inputs": 400, "waits": 6000, "idle": 37500, "long_delays": 80000, "overflow": 1800}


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


def build_commands(words: list[int], budget: int, host_values: list[int]) -> tuple[list[int], int]:
    cmds = [CTRL << 20 | 0x2]
    cmds.append(0x1 << 20 | (len(words) << 7))
    cmds.extend(w & 0xFFFFFF for w in words)
    cmds.append(WR_DATA << 20 | 0x1234)
    cmds.append(CTRL << 20 | 0x1)
    burns = budget // SPI_CLOCKS + 4
    # spread mailbox writes through the run so HOST reads see changing data
    for i in range(burns):
        if host_values and i % 2 == 0:
            cmds.append(WR_DATA << 20 | host_values[(i // 2) % len(host_values)])
        else:
            cmds.append(RD_STATUS)
    stat = len(cmds)
    cmds.append(RD_REC_STAT)
    for i in range(REC_DEPTH):
        cmds.append(RD_REC | i)
        cmds.append(RD_REC | (1 << 15) | i)
    return cmds, stat


def run_rtl(cmds: list[int], seed: int, smask: int, speriod: int) -> tuple[list[int], list[tuple]]:
    (TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    out_bin = f"/tmp/tb_replay_{seed}.out"
    cmd = (
        f"cd {WSL_ROOT}/test && {IVERILOG} -g2012 -DWS_SIM -I ../src -o {out_bin} tb_top.v "
        + " ".join(f"../src/{f}" for f in SOURCES.split())
        + f" && {VVP} {out_bin} +state +seed={seed} +smask={smask:02x} +speriod={speriod}"
    )
    proc = subprocess.run(["wsl", "-d", "Ubuntu", "--", "bash", "-lc", cmd],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(proc.stderr or proc.stdout)
    resp: list[int] = []
    states: list[tuple] = []
    for line in proc.stdout.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p[0] == "ST":
            v = p[1:]
            states.append((
                int(v[0]), int(v[1], 16), tuple(int(x, 16) for x in v[2:10]),
                int(v[10]), int(v[11]), int(v[12], 16), int(v[13], 16), int(v[14], 16),
                int(v[15], 16), int(v[16]), int(v[17], 16), int(v[18]),
            ))
    return resp, states


def read_record(resp: list[int], stat_idx: int) -> tuple[list[int], dict]:
    stat = resp[stat_idx]
    count = stat & 0x7FF
    info = {"count": count, "full": (stat >> 22) & 1, "stopped": (stat >> 23) & 1}
    words = []
    for i in range(min(count, REC_DEPTH)):
        lo = resp[stat_idx + 1 + 2 * i] & 0xFFFF
        hi = resp[stat_idx + 2 + 2 * i] & 0xFFFF
        words.append((hi << 16) | lo)
    return words, info


def compare(program: isa.Program, packets, rtl_states) -> Outcome:
    out = Outcome("")
    try:
        res = replay.replay(program, packets)
    except replay.Divergence as exc:
        out.divergence = str(exc)
        return out
    out.stopped, out.truncated = res.stopped, res.truncated
    rebuilt = [s.as_tuple() for s in res.states]
    # A truncated record rebuilds a prefix of the run; it must match exactly.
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


def run_case(name: str, seed: int, *, corrupt=None) -> Outcome:
    program = isa.assemble(PROGRAMS[name])
    host_values = [0x0101 * (k + 1) & 0xFFFF for k in range(16)] if name == "inputs" else []
    cmds, stat_idx = build_commands(program.words, BUDGET[name], host_values)
    speriod = {"inputs": 23, "waits": 97, "idle": 331, "long_delays": 2111, "overflow": 13}[name]
    resp, states = run_rtl(cmds, seed, smask=0x0E, speriod=speriod)
    words, info = read_record(resp, stat_idx)
    if corrupt is not None:
        words = corrupt(list(words))
    packets = replay.decode(words)
    out = compare(program, packets, states)
    out.name = name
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
