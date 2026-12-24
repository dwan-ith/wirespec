"""A CAN 2.0A node in firmware.

It listens at 250 kbit/s, acknowledges every good frame, signals an error on
a bad one, and answers each data frame with the same data under the next
identifier.  Sending, it arbitrates bit by bit, turns into a receiver when it
loses, and tries again until somebody acknowledges.

Pins: 0 RXD from the transceiver, 1 TXD to it (0 is dominant).

Usage: python tools/demo_can.py [--rtl]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from bench import Bench  # noqa: E402
from wirespec import can, isa, replay  # noqa: E402

TQ = 20                                  # ten to a bit: 250 kbit/s at 50 MHz
BASE = 256                               # data memory
VARS = ["cnt", "acc", "mptr", "role", "pending", "id", "dlc", "bytes", "i", "left"]
DATA = BASE + len(VARS)                  # 8 received bytes
IDLE = DATA + 8                          # what to send next: nothing
ACK = IDLE + 1                           # one dominant bit, then nothing
SYNC = ACK + 2                           # 32 words
TX = SYNC + 32                           # the frame to send, a word per bit
STEP = 0x100                             # in a word to send: go on to the next


def _sync(index: int, nominal: int) -> int:
    """Delay from one sample point to the next start of bit, from where in the
    last bit the line went from recessive to dominant.  Bit 0 of the index is
    the sample before the bit, then come its first four samples."""
    seen = [index >> i & 1 for i in range(5)]
    move = 0
    if seen[0] and 0 in seen:
        move = [None, -0.7, 0.6, 1.2, 2][seen.index(0)] * TQ
    return round(nominal + move)


def firmware() -> str:
    v = {n: BASE + i - TQ for i, n in enumerate(VARS)}       # r6 = TQ is the base register
    nominal = 2 * TQ - 9
    return f"""
        setp 0x02
        setm 0x02
        li r6, {TQ}
        li r1, 1
        tcfg r1, 1

# ---- wait until the bus has been recessive for 8 bits: longer than any run
# inside a frame, and what ends an error flag.  RX runs all the time, 0.4 bit
# to a word, so the count starts within 0.4 bit of the last edge.
quiet:  li r3, {TQ // 4}
        rcfg r3, 0, 16
again:  li r7, 20
still:  rx r3
        addi r3, 1
        jnz again
        addi r7, -1
        jnz still
free:   li r4, {IDLE}
        ldw r3, r6, {v['pending']}
        and r3, r3
        jz listen
        li r3, {TQ * 8 // 5}             # to send: three bits later, unless somebody
        rcfg r3, 0, 16           # begins.  Near the end of the third, watch
        rx r3                    # closely, to start together with them.
        addi r3, 1
        jnz quiet
        li r7, {TQ * 6 // 5}
watch:  in r3
        andi r3, 1
        jz start
        addi r7, -1
        jnz watch
start:  li r4, {TX + 1}
        li r0, 0
        tx r0, 1                 # start of frame
        jmp begun
listen: rcfg r3, 0, 1            # r3 = 0: RX off
        li r3, 1
        li r7, 0
        waitp r3, r7, 0
begun:  dlyi 9
        li r3, {TQ - 2}
        rcfg r3, 0, 9            # ends at the sample point of this bit
        li r1, 0
        li r2, 0
        li r5, {nominal}
        call bit
        and r7, r7
        jnz quiet                # it was only a glitch
        li r2, 0x7FFE            # one dominant bit so far

# ---- the frame.  `field` leaves n bits in r7, and sets C on a stuff error.
        li r7, 12
        call field
        jc error
        stw r7, r6, {v['id']}      # identifier and RTR
        li r7, 6
        call field
        jc error
        stw r7, r6, {v['dlc']}
        mov r3, r7
        andi r3, 0x20
        jnz quiet                # extended frame: not for us
        andi r7, 15
        li r3, 8
        cmp r7, r3
        jc few
        mov r7, r3               # a DLC above 8 means 8
few:    ldw r3, r6, {v['id']}
        andi r3, 1
        jz bytes
        li r7, 0                 # a remote frame has no data
bytes:  stw r7, r6, {v['bytes']}
        li r3, {DATA}
        stw r3, r6, {v['mptr']}
data:   ldw r7, r6, {v['bytes']}
        and r7, r7
        jz check
        addi r7, -1
        stw r7, r6, {v['bytes']}
        li r7, 8
        call field
        jc error
        ldw r3, r6, {v['mptr']}
        stw r7, r3
        addi r3, 1
        stw r3, r6, {v['mptr']}
        jmp data
check:  li r7, 15
        call field
        jc error
        call unstuff
        jc error
        stw r4, r6, {v['role']}    # still sending?
        shl r1, 1                # the CRC of a frame with its CRC is 0
        jnz delim                # wrong: no acknowledge, and an error after it
        li r3, {IDLE}
        cmp r4, r3
        jnz delim
        li r4, {ACK}
delim:  call bit
        and r7, r7
        jz error
        call bit
        stw r7, r6, {v['acc']}     # the acknowledge slot
        call bit
        and r7, r7
        jz error
        and r1, r1
        jnz error
        li r3, 7
eof:    stw r3, r6, {v['cnt']}
        call bit
        ldw r3, r6, {v['cnt']}
        addi r3, -1
        jz ended                 # the last one may be anything
        and r7, r7
        jz error
        jmp eof
ended:  ldw r3, r6, {v['role']}
        li r7, {IDLE}
        cmp r3, r7
        jz heard
        ldw r3, r6, {v['acc']}
        and r3, r3
        jnz error                # nobody acknowledged: send it again
        stw r3, r6, {v['pending']}
        jmp free
heard:  ldw r3, r6, {v['pending']}
        ldw r7, r6, {v['id']}
        andi r7, 1
        or r3, r7
        jnz free                 # busy, or a remote frame
        jmp build
error:  li r3, 0                 # six dominant bits
        rcfg r3, 0, 1
        clr1 0x02
        dlyi {TQ * 60}
        set1 0x02
        jmp quiet

# ---- one bit of the bus into r7.  Call it before the sample point.  Then the
# next bit to send (r4 points at it) starts on time, r0 = its level.  r2 bit 0
# is the bus before this bit, r5 the delay found by `sync`.
bit:    rx r3
        mov r7, r3
        shr r7, 8
        cmp r7, r0               # recessive sent, dominant seen: somebody else
        jc lost                  # is sending (or acknowledging), so stop
        jmp keep
lost:   li r4, {IDLE}
keep:   ldw r0, r4
        dlyr r5
        rcfg r6, 0, 9
        tx r0, 1
        shl r3, 1
        mov r5, r2
        andi r5, 1
        or r3, r5
        andi r3, 31
        mov r5, r0
        shr r5, 8
        add r4, r5
        andi r0, 1
        ldw r5, r3, {SYNC}
        shl r2, 1
        or r2, r7
        ret

# ---- skip a stuff bit if one is due; C if it is wrong
unstuff: mov r3, r2
        addi r3, 1
        andi r3, 30              # five alike
        jnz fine
        call bit
        mov r3, r2
        addi r3, 1
        andi r3, 30
        jnz fine
        cmp r3, r6               # six alike: 0 < {TQ} sets C
fine:   ret

# ---- r7 bits of the frame, into r7
field:  stw r7, r6, {v['cnt']}
        li r3, 0
        stw r3, r6, {v['acc']}
more:   call unstuff
        jc fine
        call bit
        call crc
        ldw r3, r6, {v['acc']}
        shl r3, 1
        or r3, r7
        stw r3, r6, {v['acc']}
        ldw r3, r6, {v['cnt']}
        addi r3, -1
        stw r3, r6, {v['cnt']}
        jnz more
        ldw r7, r6, {v['acc']}
        cmp r6, r3               # clears C
        ret
crc:    mov r3, r1               # r7 into the CRC in r1
        shr r3, 14
        xor r3, r7
        shl r1, 1
        andi r3, 1
        jz fine
        li r3, 0x4599
        xor r1, r3
        ret

# ---- the answer: identifier + 1, same data.  The bus goes on without us
# meanwhile, so afterwards wait until it is quiet.
build:  rcfg r3, 0, 1            # RX off, r3 is 0
        li r4, {TX}
        li r1, 0
        li r2, 0x7FFF
        li r7, 0
        li r0, 1
        call put                 # start of frame
        ldw r7, r6, {v['id']}
        addi r7, 2
        shl r7, 4
        li r0, 12
        call put
        ldw r7, r6, {v['dlc']}
        shl r7, 10
        li r0, 6
        call put
        ldw r3, r6, {v['mptr']}
        li r5, {DATA}
        stw r3, r6, {v['i']}
each:   ldw r3, r6, {v['i']}
        cmp r5, r3
        jz sum
        ldw r7, r5
        addi r5, 1
        shl r7, 8
        li r0, 8
        call put
        jmp each
sum:    mov r7, r1
        shl r7, 1
        li r0, 15
        call put
        li r3, 1                 # then recessive for good
        stw r3, r4
        stw r3, r6, {v['pending']}
        jmp quiet

# ---- r0 bits from the top of r7 to where r4 points, stuffed
put:    stw r7, r6, {v['left']}
        shr r7, 15
        call store
        call crc
        mov r3, r2
        addi r3, 1
        andi r3, 30
        jnz unstf
        li r3, 1
        xor r7, r3
        call store
unstf:  ldw r7, r6, {v['left']}
        shl r7, 1
        addi r0, -1
        jnz put
        ret
store:  mov r3, r7
        ori r3, {STEP}
        stw r3, r4
        addi r4, 1
        shl r2, 1
        or r2, r7
        ret
"""


def program() -> isa.Program:
    code = firmware()
    n = len(isa.assemble(code).words)
    data = ([0] * (len(VARS) + 8) + [1] + [STEP, 1]
            + [_sync(i, 2 * TQ - 9) for i in range(32)])
    assert n <= 256, n
    assert len(data) == TX - BASE
    code += f"\n.space {256 - n}\n.word {' '.join(map(str, data))}\n.space {512 - TX}\n"
    p = isa.assemble(code)
    p.code_words = n
    return p


class Bus:
    """The wire: every node's level, and the chip's through a transceiver."""

    def __init__(self, nodes: list[can.Node], delay: int = 8):
        self.nodes, self.delay = nodes, delay
        self.chip = [1] * delay                      # TXD to the bus and back to RXD
        self.level = 1
        self.log: list[tuple[int, int]] = [(0, 1)]

    def __call__(self, t: int, pins: int) -> dict:
        self.chip.append(pins >> 1 & 1)
        level = self.chip.pop(0)
        for n in self.nodes:
            level &= n.step(t, self.level)
        if level != self.level:
            self.log.append((t, level))
        self.level = level
        return {0: level}


def network(*queues, ppm=(0, 0), **kw) -> tuple[Bench, list[can.Node]]:
    nodes = [can.Node(10 * TQ * (1 + p * 1e-6), start=i * 77, **kw) for i, p in enumerate(ppm)]
    for n, q in zip(nodes, queues):
        n.queue = list(q)
        n.not_before = 12 * 10 * TQ
    return Bench(program(), [Bus(nodes)]), nodes


def scenario() -> tuple[Bench, list[can.Node]]:
    """A question and its answer; a remote frame; then two other nodes start a
    frame together with the chip, and it has to lose the arbitration."""
    bench, (a, b) = network([can.Frame(0x7E0, b"hello")], [], ppm=(500, -500))
    bench.run(60_000, until=lambda _: not a.queue)
    a.queue.append(can.Frame(0x200, b"CAN"))
    b.queue.append(can.Frame(0x100, b"first"))
    bench.run(75_000, until=lambda _: any(e[0] == "received" and e[1].id == 0x7E1 for e in a.log))
    bench.run(2_000)
    return bench, [a, b]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--rtl", action="store_true", help="also run the same waveform into the RTL")
    args = ap.parse_args()
    bench, nodes = scenario()
    print(f"{bench.program.code_words} words of code, {bench.m.cycle} cycles")
    for name, node in zip("AB", nodes):
        for e in node.log:
            print(f"node {name}:", *e)
    if not args.rtl:
        return 0
    rtl = bench.rtl("can")
    end = bench.m.cycle - 3
    same = [p for p in rtl["pads"] if 3 < p[0] < end] == [p for p in bench.pads if 3 < p[0] < end]
    rebuilt = replay.replay(bench.program, replay.decode(rtl["packets"]))
    print(f"RTL: {len(rtl['pads'])} pin changes, {'the same as' if same else 'NOT the same as'} the model on "
          f"every cycle; {len(rtl['packets'])} packets rebuild {len(rebuilt.states)} cycles")
    return not same


if __name__ == "__main__":
    raise SystemExit(main())
