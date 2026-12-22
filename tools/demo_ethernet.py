"""10BASE-T in firmware: receive a frame, answer ARP and ping.

The chip runs at 40 MHz, so half a bit is two cycles.  RX samples the line
every cycle into memory; then the program finds the bits, checks the CRC,
turns the request into its reply, and TX sends it while the program is still
looking up the Manchester code of the next byte.

Pins: 0 receive data (from a line receiver with squelch: low when idle),
2 and 3 the transmit pair.

Usage: python tools/demo_ethernet.py [--rtl]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from wirespec import ethernet as eth, isa, replay  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402

CLOCK = 40e6
NS = 1e9 / CLOCK
MAC = bytes.fromhex("025753323401")
IP = bytes([192, 168, 1, 50])
PC_MAC = bytes.fromhex("a4bb6d112233")
PC_IP = bytes([192, 168, 1, 10])
SIZE = 168                   # words of samples: half the preamble and a 78-byte frame
RAW = isa.IMEM_WORDS - SIZE  # where they are, and later the frame itself
CONST = RAW - 10             # constants for the lists below


def _le(data: bytes) -> list[int]:
    return [int.from_bytes(data[i:i + 2], "little") for i in range(0, len(data), 2)]


def _words(values) -> str:
    return ".word " + " ".join(str(v) for v in values)


def _manchester(nibble: int) -> int:
    out = 0
    for i in range(4):
        out |= (2 if nibble >> i & 1 else 1) << 2 * i      # first half in the low bit
    return out


def _rule(window: int, late: bool) -> int:
    """What four samples say about a bit: bit 7 its value, the rest how far
    its middle edge is from between s1 and s2 (48 none, 16 early, 80 late).

    The bit is what most of the samples say, s0 and s1 inverted.  If they tie,
    edges have moved two of them, and it depends on where edges have been
    lately which two those are."""
    s0, s1, s2, s3 = (window >> i & 1 for i in range(4))
    score = s2 + s3 - s0 - s1
    bit = int(score > 0) if score else (s3 if late else s2)
    return bit << 7 | 48 + 32 * ((s2 != bit) - (s1 == bit))


# Request -> reply, as word moves inside the frame.  Entries are
# (from, to): `to` is a word of the frame; `from` is one too, or a constant.
NAMED = {"mac0": 0, "mac1": 1, "mac2": 2, "ip0": 3, "ip1": 4,
         "0x0100": 5, "0x0200": 6, "0x0008": 7, "0x0406": 8, "0": 9}
ARP_IS = [("0x0100", 7), ("0x0008", 8), ("0x0406", 9), ("0x0100", 10), ("ip0", 19), ("ip1", 20)]
ARP_DO = [(11, 16), (12, 17), (13, 18), (14, 19), (15, 20), (3, 0), (4, 1), (5, 2),
          ("mac0", 3), ("mac1", 4), ("mac2", 5), ("mac0", 11), ("mac1", 12), ("mac2", 13),
          ("ip0", 14), ("ip1", 15), ("0x0200", 10)]
IP_IS = [("mac0", 0), ("mac1", 1), ("mac2", 2), ("ip0", 15), ("ip1", 16), ("0x0008", 17)]
IP_DO = [(3, 0), (4, 1), (5, 2), ("mac0", 3), ("mac1", 4), ("mac2", 5),
         (13, 15), (14, 16), ("ip0", 13), ("ip1", 14), ("0", 17)]


def firmware(link: int = 160) -> str:
    """``link``: listening periods of 4095 cycles between link pulses."""
    def moves(pairs) -> str:
        # addresses count from RAW, so frame words are just their number
        return _words([((NAMED[a] + CONST - RAW & 511 if isinstance(a, str) else a) << 5 | b)
                       for a, b in pairs] + [0])

    source = f"""
        setp 0
        setm 0x0C
        li r7, 2
        tcfg r7, 2, diff

# ---- wait for a signal, with a link pulse every 16 ms
next:   li r3, {link}
listen: li r0, 0
        rcfg r0, 0, 1            # RX off
        li r1, 1
        waitp r1, r1, 4095
        dlyi 124                 # half the preamble is enough
        rcfg r1, 0, 16           # a sample every cycle
        li r2, 0
        li r6, {SIZE - 1}
store:  rx r4
        stw r4, r2, {RAW}
        cmp r2, r6
        jz next                  # too long to be for us
        addi r2, 1
        and r4, r4
        jnz store                # 16 samples alike: the frame is over
        li r7, 128               # the shortest frame
        cmp r2, r7
        jc short
        jmp frame
short:  addi r3, -1
        jnz listen
        setp 0x04
        dlyi 3
        setp 0
        jmp next
# ---- samples to bits.  r6 holds samples s0..s3, the newest in bit 3.
frame:  li r0, 0
        rcfg r0, 0, 1
        stw r2, r0, count
        ldw r4, r0, {RAW}
        li r2, 1
        li r5, 16
        li r6, 15
        li r3, 0
align:  call sample              # 0011: the middle of a 1 in the preamble
        li r7, 20
        cmp r2, r7
        jz next
        li r7, 12
        cmp r6, r7
        jnz align
sfd:    call bit
        li r7, 20
        cmp r2, r7
        jz next
        mov r7, r3
        shr r7, 8
        li r1, 0xD5
        cmp r7, r1
        jnz sfd
        li r1, 0                 # bits so far
word:   call bit
        addi r1, 1
        mov r7, r1
        andi r7, 15
        jnz word
        mov r7, r1
        shr r7, 4
        stw r3, r7, {RAW - 1}        # in place: 4 words of samples make one
        ldw r7, r0, count
        cmp r2, r7
        jc word
        shr r1, 3
        mov r2, r1
        addi r2, 1               # more bytes than there can be

# ---- the frame ends where its CRC comes out right
        call crc
        cmp r1, r2
        jz next
        addi r1, -4
        stw r1, r0, count

# ---- is it for us?
        ldw r1, r0, {RAW + 6}
        li r2, arp_is
        li r7, 0x0608
        cmp r1, r7
        jz check
        li r7, 0x0008
        cmp r1, r7
        jnz next
        ldw r1, r0, {RAW + 7}        # no IP options
        andi r1, 0xFF
        li r7, 0x45
        cmp r1, r7
        jnz next
        ldw r1, r0, {RAW + 11}       # ICMP
        shr r1, 8
        addi r1, -1
        jnz next
        li r2, ip_is
check:  call entry
        jz reply
        ldw r5, r3, {RAW}
        cmp r4, r5
        jz check
        jmp next

# ---- r2 is now at the moves that make the reply
reply:  call entry
        jz fix
        stw r4, r3, {RAW}
        jmp reply
fix:    ldw r1, r0, {RAW + 6}
        li r7, 0x0008
        cmp r1, r7
        jnz send
        ldw r1, r0, {RAW + 18}       # echo request to reply: checksum + 8
        addi r1, 8
        jc carry
        jmp nocar
carry:  addi r1, 1
nocar:  stw r1, r0, {RAW + 18}
send:   ldw r2, r0, count
        call crc
        li r7, 0
        addi r7, -1
        xor r3, r7
        xor r4, r7
        stw r3, r0, fcs
        stw r4, r0, fcs1
        li r2, pre
        li r3, 8
        call bytes
        li r2, {RAW}
        mov r3, r1
        call bytes
        li r2, fcs
        li r3, 4
        call bytes
        li r5, 0x3F
        tx r5, 6                 # 300 ns high ends the frame
        tx r5, 0
        setp 0
        jmp next

# ---- next bit into r3 from the top; r0 is 0 before and after.
# `phase` is where the middle edges have been lately, in 1/256 of a sample:
# 384 is halfway between s1 and s2, and each edge moves it by 1/8 of the
# difference.  Outside 256..511, the next bit starts a sample earlier or later.
bit:    ldw r0, r0, phase
        li r7, 384
        cmp r7, r0               # later than halfway?  (coming from earlier,
        ldw r7, r6, rule         # rounding stops it at exactly 384)
        jc late
        shr r7, 8
late:   andi r7, 0xFF
        mov r6, r7
        shr r6, 7
        shl r6, 15
        shr r3, 1
        or r3, r6
        andi r7, 0x7F
        li r6, 0
        add r7, r0
        shr r0, 3
        sub r7, r0
        mov r0, r7
        shr r0, 8
        andi r7, 0xFF
        ori r7, 0x100
        stw r7, r6, phase
        addi r0, 3
step:   call sample
        addi r0, -1
        jnz step
        ret
sample: shr r6, 1
        mov r7, r4
        shl r7, 15
        shr r7, 12
        or r6, r7
        shr r4, 1
        addi r5, -1
        jnz same
        ldw r4, r2, {RAW}
        addi r2, 1
        li r5, 16
same:   ret

# ---- list entry at r2: r4 = the word it takes, r3 = where; Z at the end
entry:  ldw r3, r2
        addi r2, 1
        and r3, r3
        jz same
        mov r4, r3
        andi r3, 31
        shr r4, 5                # never 0
        ldw r4, r4, {RAW}
        ret

# ---- CRC-32 in r4:r3 of the frame's bytes from r1 = 0, until r1 = r2 or
# the residue of a good frame
crc:    li r1, 0
        li r3, 0
        addi r3, -1
        mov r4, r3
crc1:   mov r7, r1
        shr r7, 1
        ldw r5, r7, {RAW}
        mov r7, r1
        andi r7, 1
        jz even
        shr r5, 8
even:   andi r5, 0xFF
        xor r3, r5
        li r6, 8
crc2:   mov r0, r4
        shl r0, 15
        shr r4, 1
        mov r7, r3
        shr r3, 1
        or r3, r0
        li r0, 0
        andi r7, 1
        jz crc3
        ldw r7, r0, poly
        xor r3, r7
        ldw r7, r0, poly1
        xor r4, r7
crc3:   addi r6, -1
        jnz crc2
        ldw r7, r0, resid
        cmp r3, r7
        jnz crc4
        ldw r7, r0, resid1
        cmp r4, r7
        jz crc5
crc4:   addi r1, 1
        cmp r1, r2
        jnz crc1
        ret
crc5:   addi r1, 1
        ret

# ---- send r3 bytes from r2, 32 cycles each
bytes:  ldw r4, r2
        addi r2, 1
        call byte
        addi r3, -1
        jz bend
        shr r4, 8
        call byte
        addi r3, -1
        jnz bytes
bend:   ret
byte:   mov r5, r4
        andi r5, 15
        ldw r5, r5, code
        mov r6, r4
        shr r6, 4
        andi r6, 15
        ldw r6, r6, code
        shl r6, 8
        or r5, r6
        tx r5, 16
        ret
"""
    data = f"""
count:  .word 0
fcs:    .word 0
fcs1:   .word 0
poly:   .word 0x8320
poly1:  .word 0xEDB8
resid:  .word 0x20E3
resid1: .word 0xDEBB
pre:    {_words(_le(eth.PREAMBLE))}
code:   {_words(_manchester(n) for n in range(16))}
phase:  .word 384
rule:   {_words(_rule(w, False) << 8 | _rule(w, True) for w in range(16))}
arp_is: {moves(ARP_IS)}
        {moves(ARP_DO)}
ip_is:  {moves(IP_IS)}
        {moves(IP_DO)}
"""
    code_words = len(isa.assemble(source + data).words)
    assert code_words <= CONST, code_words
    return (source + data + f"        .space {CONST - code_words}\n        "
            + _words(_le(MAC) + _le(IP) + [0x0100, 0x0200, 0x0008, 0x0406, 0])
            + f"\n        .space {SIZE}\n")


class Station:
    """The PC at the other end, on the pads of the reference model."""

    def __init__(self, link: int = 160, ppm: float = 0.0, jitter: float = 0.0):
        self.program = isa.assemble(firmware(link))
        self.m = Machine(self.program, [Pin(f"p{i}", "in", index=i) for i in range(8)], [])
        self.ppm, self.jitter = ppm, jitter
        self.changes: list[tuple[int, int]] = []     # what the PC sent, in cycles
        self.pads: list[tuple[int, int]] = [(0, 0)]  # pins 2 and 3
        self.sent = 0

    def run(self, cycles: float) -> None:
        end = round(self.m.cycle + cycles)
        while self.m.cycle < end:
            assert not self.m.halted, f"stopped at {self.m.pc}, fault {self.m.fault:#x}"
            pad = self.m.out_shadow & self.m.oe & 0x0C
            if pad != self.pads[-1][1]:
                self.pads.append((self.m.cycle, pad))
            self.m.step()

    def send(self, data: bytes, phase: float = 0.3) -> None:
        """``phase`` is where in a cycle the frame starts."""
        self.sent += 1
        start = self.m.cycle + phase
        for t, level in eth.line(data, ppm=self.ppm, jitter=self.jitter, seed=self.sent):
            at = int(start + t / NS) + 1             # the first sample to see it
            self.run(at - self.m.cycle)
            self.m.set_external(level)
            self.changes.append((at, level))
        self.end = self.m.cycle

    def receive(self, wait: float = 120_000) -> dict | None:
        """The next frame on the transmit pair, or None."""
        first = len(self.pads)
        stop = self.m.cycle + wait
        while self.m.cycle < stop:
            self.run(100)
            new = self.pads[first:]
            if len(new) > 20 and self.m.cycle - new[-1][0] > 40:
                break
        else:
            return None
        assert new[-1][1] == 0 and all(p in (4, 8) for _, p in new[:-1]), "the pair is not a pair"
        # Drop the low half of the first bit: a receiver sees no edge there.
        edges = [(t * NS, p >> 2 & 1) for t, p in new]
        got = eth.receive(edges[1:] if edges[0][1] == 0 else edges)
        got["delay_us"] = (new[0][0] - self.end) / CLOCK * 1e6
        return got


def talk(pc: Station, payload: bytes = b"abcdefghijklmnopqrstuvwabcdefghi") -> list[dict]:
    """ARP, then the ping Windows sends (32 bytes).  Returns the replies."""
    pc.run(2000)
    pc.send(eth.frame(b"\xff" * 6, PC_MAC, 0x0806, eth.arp(1, PC_MAC, PC_IP, bytes(6), IP)))
    got = pc.receive()
    assert got and got["body"] == eth.frame(PC_MAC, MAC, 0x0806, eth.arp(2, MAC, IP, PC_MAC, PC_IP))[:-4], got
    pc.run(2000)
    pc.send(eth.frame(MAC, PC_MAC, 0x0800, eth.ping(PC_IP, IP, payload)), phase=0.8)
    echo = pc.receive()
    assert echo and echo["body"] == eth.frame(PC_MAC, MAC, 0x0800, eth.ping(IP, PC_IP, payload, kind=0))[:-4], echo
    return [got, echo]


def run_rtl(pc: Station) -> dict:
    """The waveform ``pc`` sent, into the RTL.  Returns its transmit pads."""
    import cosim_replay as cr
    import sim
    from wirespec import host
    ev, now = [], 0
    for t, level in pc.changes:
        ev.append((t - now) << 8 | level)
        now = t
    (cr.TEST / "stim.hex").write_text("\n".join(f"{e:08x}" for e in ev) + "\n")
    cmds, stat = host.build_commands(pc.program.words, pc.m.cycle, [], stream=True)
    (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    proc = sim.run("tb_top.v", sim.TOP_SOURCES, ["+stim", "+ext=00", "+smask=01"], "tb_demo_ethernet")
    pads, packets, resp = [], [], []
    for line in proc.stdout.splitlines():
        p = line.split()
        if p and p[0] == "PKT":
            packets.append(int(p[1], 16))
        elif p and p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p and p[0] == "EDGE":
            pads.append((int(p[1]) + 1, int(p[2], 16) & 0x0C))
    pads = [p for i, p in enumerate(pads) if i == 0 or p[1] != pads[i - 1][1]]
    return {"pads": pads, "packets": packets, "info": host.parse_rec_stat(resp[stat])}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--rtl", action="store_true", help="also run the same waveform into the RTL")
    args = ap.parse_args()
    pc = Station()
    for name, got in zip(("ARP reply", "ping reply"), talk(pc)):
        print(f"{name}: {len(got['body']) + 4} bytes, CRC good, {got['delay_us']:.0f} us after the request")
    if not args.rtl:
        return 0
    rtl = run_rtl(pc)
    same = [p for p in rtl["pads"] if p[1]] == [p for p in pc.pads if p[1]]
    print(f"RTL: {len(rtl['pads'])} changes on the transmit pair, "
          f"{'the same as' if same else 'NOT the same as'} the model on every cycle")
    res = replay.replay(pc.program, replay.decode(rtl["packets"]))
    print(f"record: {len(rtl['packets'])} packets streamed out, overflow {rtl['info']['full']}; "
          f"rebuilds {len(res.states)} cycles")
    return not same


if __name__ == "__main__":
    raise SystemExit(main())
