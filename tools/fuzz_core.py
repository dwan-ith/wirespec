"""Constrained-random test of the whole instruction set.

Each seed makes a program that fills all 512 words, runs it on the full chip
with random pin levels and random mailbox writes, and streams the record out
live.  The program and that record alone must then rebuild the RTL's complete
state on every cycle: PC, registers, flags, pins, faults, delay and wait state,
and both shifters.

Replay takes its inputs from the record, so it cannot tell whether the chip read
the right ones.  For that, the model also runs on its own with the same pin
waveform, and must take the same inputs on the same cycles.

Programs are random but built to keep running: a main loop with forward
branches and short loops that leave on a pin value, calls to subroutines up to
four deep, short delays, and stores that mostly land in data (one in ten can hit
code).  Every third seed is hostile instead: stray RET and CALL, jumps anywhere,
and words that are no instruction at all, so runs end in faults.

Usage: python tools/fuzz_core.py [--seeds 5] [--first 1] [--cycles 4000]
"""

from __future__ import annotations

import argparse
import random
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from wirespec import host, isa, replay  # noqa: E402
import cosim_replay as cr  # noqa: E402
import sim  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402

ALU = [isa.MOV, isa.ADD, isa.SUB, isa.AND, isa.OR, isa.XOR, isa.CMP]
IMM = [isa.ADDI, isa.ANDI, isa.ORI]
PINS = [isa.SETP, isa.SETM, isa.SETOD, isa.SET1, isa.CLR1, isa.TOG1]


SUBS = [208, 220, 232, 244]          # subroutines, 12 words each


def program(rng: random.Random, hostile: bool) -> isa.Program:
    enc = isa.encode
    words: list[int] = []

    def r() -> int:
        return rng.randrange(8)

    while len(words) < isa.CODE_WORDS:
        at = len(words)
        k = rng.random() * (1.0 if hostile else 0.99)
        if k < 0.30:
            op = rng.choice(ALU + IMM)
            words.append(enc(op, r(), r(), rng.randrange(4096)) if op in IMM else enc(op, r(), r()))
        elif k < 0.36:
            words.append(enc(rng.choice([isa.SHL, isa.SHR]), r(), 0, rng.randrange(16)))
        elif k < 0.42:
            words.append(enc(isa.LI, r(), 0, rng.randrange(1 << 15)))
        elif k < 0.54:
            op = rng.choice([isa.JMP, isa.JZ, isa.JNZ, isa.JC])
            words.append(enc(op, imm=(at + rng.randrange(1, 12)) % isa.CODE_WORDS))
        elif k < 0.57:
            below = [t for t in SUBS if t > at + 12]
            if below and rng.random() < 0.6:
                words.append(enc(isa.CALL, imm=rng.choice(below)))
            else:                                        # loop until a pin says stop
                d = r()
                words += [enc(isa.IN, d), enc(isa.ANDI, d, 0, 1 << rng.randrange(8)),
                          enc(isa.JNZ, imm=max(0, at - rng.randrange(12)))]
        elif k < 0.67:
            words.append(enc(rng.choice(PINS), imm=rng.randrange(256)))
        elif k < 0.75:
            words.append(enc(rng.choice([isa.IN, isa.HOST, isa.TIME, isa.GETP]), r()))
        elif k < 0.78:
            words.append(enc(isa.DLYI, imm=rng.choice([0, 1, 2, 3, rng.randrange(60)])))
        elif k < 0.80:
            d = r()
            words += [enc(isa.ANDI, d, 0, rng.choice([1, 7, 63])), enc(isa.DLYR, d)]
        elif k < 0.84:
            words.append(enc(isa.WAITP, r(), r(), rng.randrange(1, 40)))
        elif k < 0.92:
            base, op = r(), rng.choice([isa.LDW, isa.STW])
            if rng.random() < 0.9:                       # a data address
                words += [enc(isa.ANDI, base, 0, 0x7F), enc(op, r(), base, 256 + rng.randrange(128))]
            else:
                words.append(enc(op, r(), base, rng.randrange(512)))
        elif k < 0.98:
            d = r()
            pin, flags = rng.randrange(8), rng.randrange(4) << 3
            rate = enc(isa.LI, d, 0, rng.choice([1, 1, 2, 3, rng.randrange(1, 30)]))
            j = rng.randrange(6)
            if j == 0:
                words += [rate, enc(isa.TCFG, d, 0, pin | flags)]
            elif j == 1:
                words += [rate, enc(isa.RCFG, d, 0, pin | flags & 16 | rng.randrange(16) << 5)]
            elif j <= 3:
                words.append(enc(isa.TX, r(), 0, rng.randrange(17)))
            else:
                words.append(enc(isa.RX, r()))
        elif k < 0.99:
            words.append(rng.choice([enc(isa.MON, imm=1), enc(isa.NOP), enc(isa.EMIT, imm=rng.randrange(256))]))
        else:
            words.append(rng.choice([rng.randrange(1 << 24), enc(isa.RET), enc(isa.HALT),
                                     enc(isa.CALL, imm=rng.randrange(256))]))
    words = words[:isa.CODE_WORDS]
    # Keep the main loop out of the subroutines, and each of those in itself.
    if not hostile:
        starts = [0] + SUBS + [isa.CODE_WORDS]
        for lo, hi in zip(starts, starts[1:]):
            for at in range(lo, hi):
                op, target = words[at] >> 18, words[at] & 0xFF
                if isa.JMP <= op <= isa.JC and not lo <= target < hi:
                    words[at] = enc(op, imm=hi - 1 if target >= hi else lo + (at - lo) // 2)
            words[hi - 1] = enc(isa.RET) if lo else enc(isa.JMP, imm=4)
    # RX with the shifter off, and a rate of 0 into it, end a run at once:
    # start both shifters first.
    words[:4] = [enc(isa.LI, 1, 0, 5), enc(isa.TCFG, 1, 0, 0), enc(isa.RCFG, 1, 0, 1 | 7 << 5), enc(isa.SETM, imm=0x0F)]
    words += [rng.randrange(1 << 24) for _ in range(isa.IMEM_WORDS - len(words))]
    return isa.Program(words)


def free_run(prog: isa.Program, pins, mailbox: int, cycles: int):
    """The inputs the model takes when it sees the pins itself."""
    m = Machine(prog, [Pin(f"p{i}", "in", index=i) for i in range(8)], [])
    m.host_data = mailbox
    m.set_external(0)
    i = 0
    while m.cycle < cycles and not m.halted:
        while i < len(pins) and pins[i][0] <= m.cycle:
            m.set_external(pins[i][1])
            i += 1
        m.step()
    return m.record


def run(seed: int, cycles: int) -> dict:
    rng = random.Random(seed)
    prog = program(rng, hostile=seed % 3 == 0)
    pins, t, mean = [], 5, rng.choice([3, 7, 19, 61])
    while t < cycles and len(pins) < 16000:
        pins.append((t, rng.randrange(256)))
        t += rng.randrange(1, 2 * mean)
    ev = [(t - (pins[i - 1][0] if i else 0)) << 8 | v for i, (t, v) in enumerate(pins)]
    (cr.TEST / "stim.hex").write_text("\n".join(f"{e:08x}" for e in ev) + "\n")
    cmds, stat = host.build_commands(prog.words, cycles, [], mailbox=(mailbox := rng.randrange(1 << 16)), stream=True)
    resp, states = cr.run_rtl(cmds, seed, smask=0xFF, plus=["+stim", "+ext=00"])
    info = host.parse_rec_stat(resp[stat])
    packets = replay.decode(cr.LAST_STREAM)
    out = cr.compare(prog, packets, states, max_cycles=len(states))
    alone = free_run(prog, pins, mailbox, len(states))
    n = min(len(alone), len(packets) - 1)
    if out.ok and [(p.step, p.kind, p.payload) for p in alone[:n]] != [(p.step, p.kind, p.payload) for p in packets[:n]]:
        i = next(i for i in range(n) if (alone[i].step, alone[i].payload) != (packets[i].step, packets[i].payload))
        out.divergence = f"input {i}: chip took {packets[i]}, model on its own {alone[i]}"
    used = Counter(isa.OP_NAMES.get(prog.words[s[1]] >> 18, "?") for s in states)
    return {"seed": seed, "out": out, "info": info, "packets": len(packets), "states": states,
            "used": used, "program": prog}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--first", type=int, default=1)
    ap.add_argument("--cycles", type=int, default=12000)
    args = ap.parse_args()
    bad, used, total = 0, Counter(), 0
    for seed in range(args.first, args.first + args.seeds):
        r = run(seed, args.cycles)
        out = r["out"]
        used += r["used"]
        total += out.cycles
        end = r["states"][-1]
        print(f"seed {seed}: {'ok ' if out.ok else 'BAD'} {out.cycles:6d} of {len(r['states'])} cycles compared, "
              f"{r['packets']} packets, {'halted' if end[9] else 'running'}, fault {end[8]:#04x}"
              f"{', FIFO overflowed' if r['info']['full'] else ''}")
        if not out.ok:
            bad += 1
            print("   ", out.divergence, *out.mismatches[:1])
    missing = [n for n in isa.OP_NAMES.values() if n not in used]
    print(f"{total} cycles, {bad} bad seeds; opcodes never reached: {', '.join(missing) or 'none'}")
    return bad != 0


if __name__ == "__main__":
    raise SystemExit(main())
