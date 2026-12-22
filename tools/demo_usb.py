"""Demo: a low-speed USB device endpoint, written after the hardware freeze.

Low-speed USB sends 1.5 Mbit/s of bit-stuffed NRZI on two wires, so a bit is
33.33 core cycles at 50 MHz, and the chip has no USB hardware.  This firmware
is an interrupt endpoint of a mouse, on pins 0 (D-) and 1 (D+).  It

  * finds the SYNC of each packet and samples 24 bits in mid-bit;
  * undoes NRZI and compares PID, address, endpoint and CRC5 with the IN token
    it answers, ignoring every other packet (it re-arms on the packet's EOP);
  * turns the bus around within the 2 to 6.5 bit times USB allows, and sends
    a DATA0 packet: SYNC, PID, a 3-byte report, CRC16, bit stuffing, EOP.

It uses 63 of the 64 instruction words.  It is one endpoint, not a USB device
stack: no enumeration (the address is a constant), always DATA0, fixed report.

The host is a testbench waveform the replay never sees: a keep-alive, an IN
token for another device, one for this device, and an ACK.  The reply is
decoded from the pad trace by wirespec/usb.py, which checks SYNC, stuffing,
PID, CRC16, EOP and edge timing.  From the record alone the demo then shows
where in each bit the firmware sampled.

Usage: python tools/demo_usb.py [--error 0.0]   (host clock error, percent)
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from wirespec import isa, usb  # noqa: E402
from wirespec.timetravel import Timeline  # noqa: E402
import cosim_replay as cr  # noqa: E402
import sim  # noqa: E402

BIT = 50e6 / 1.5e6       # 33.33 core cycles per bit
SYNC = 2                 # input synchroniser latency, core steps
ADDR, ENDP = 5, 1
REPORT = bytes([0x01, 0x05, 0xFB])     # left button, x + 5, y - 5
IDLE = 400


def firmware(addr: int = ADDR, endp: int = ENDP, report: bytes = REPORT) -> list[str]:
    want = usb.transitions(usb.token("IN", addr, endp))
    assert usb.stuff(usb.SYNC + usb.token("IN", addr, endp)) == usb.SYNC + usb.token("IN", addr, endp), \
        "this address needs bit stuffing in the token; the receiver does not unstuff"
    first, second = (int("".join(map(str, want[k:k + 12])), 2) for k in (0, 12))
    # An EOP inside a 12-bit half leaves a shorter value, which must not match.
    assert first >> 8 and second >> 11
    send = usb.transitions(usb.stuff(usb.SYNC + usb.data_packet("DATA0", report)))
    head = len(send) - 45
    assert 1 <= head <= 15
    chunks = [send[:head]] + [send[head + 15 * k:head + 15 * (k + 1)] for k in range(3)]
    c = [sum(b << i for i, b in enumerate(bits)) for bits in chunks]    # sent LSB first
    return [
        "release:",
        "setp 0x01",             # J; from reset nothing is driven yet
        "dlyi 32",
        "setm 0",                # off the bus
        "start:",
        "li r1, 3",
        "li r2, 2",
        "li r3, 1",
        "waitp r3, r3, 0",       # bus idle (D- high)
        "waitp r2, r2, 0",       # D+ high: first K of SYNC
        "dlyi 254",              # to the middle of the first bit after SYNC
        "li r7, 0",              # SYNC ends in K: D- low
        f"li r3, {first}",
        "call rx",               # PID, address[3:0]
        "jnz skip",
        f"li r3, {second}",
        "call rx",               # address[6:4], endpoint, CRC5
        "skip:",
        "waitp r1, r0, 0",       # EOP
        "jnz start",             # not our IN token (Z is still rx's compare)
        "dlyi 160",              # turnaround
        "setm 3",
        f"li r4, {c[0]}",
        f"li r1, {c[1]}",
        f"li r2, {c[2]}",
        f"li r3, {c[3]}",
        f"li r5, {head}",
        "li r7, 4",
        "tx:",                   # 33 cycles per bit on every path
        "mov r6, r4",
        "andi r6, 1",
        "jz same",
        "tog1 3",                # J <-> K
        "jmp sent",
        "same:",
        "dlyi 2",
        "sent:",
        "shr r4, 1",
        "addi r5, -1",
        "jz next",
        "dlyi 24",
        "jmp tx",
        "next:",                 # next 15 bits, without a gap on the wire
        "mov r4, r1",
        "mov r1, r2",
        "mov r2, r3",
        "li r5, 15",
        "addi r7, -1",
        "dlyi 18",
        "jz eop",
        "jmp tx",
        "eop:",
        "dlyi 4",
        "setp 0",                # SE0 for two bits
        "dlyi 65",
        "jmp release",
        "rx:",                   # 12 bits into r4, 1 = level change; Z = equals r3
        "li r5, 12",
        "li r4, 0",
        "rxbit:",
        "dlyi 23",
        "in r6",
        "andi r6, 3",
        "jz rxend",              # SE0: the packet ended early
        "andi r6, 1",
        "xor r7, r6",
        "shl r4, 1",
        "or r4, r7",
        "mov r7, r6",
        "addi r5, -1",
        "jnz rxbit",
        "rxend:",
        "cmp r4, r3",
        "ret",
    ]


def host(error_pct: float = 0.0, addr: int = ADDR, endp: int = ENDP) -> dict:
    """The host's side of the bus as (step, state) changes."""
    bit = BIT / (1 + error_pct / 100)
    out, marks = [(0, usb.J)], {}
    t = float(IDLE)

    def put(states):
        nonlocal t
        for s in states:
            if s != out[-1][1]:
                out.append((round(t), s))
            t += bit

    put([usb.SE0, usb.SE0, usb.J])                       # low-speed keep-alive
    t += 4 * bit
    marks["other"] = round(t)
    put(usb.line_states(usb.token("IN", addr + 1, endp)))
    t += 20 * bit                                        # no reply: host times out
    marks["ours"] = round(t)
    put(usb.line_states(usb.token("IN", addr, endp)))
    marks["idle"] = round(t - bit)                       # SE0 to J: turnaround starts
    t += 74 * bit                                        # room for the reply
    marks["ack"] = round(t)
    put(usb.line_states(usb.pid_bits("ACK")))
    marks["end"] = round(t) + 300
    return {"changes": out, "marks": marks, "bit": bit}


def reply(pads: list[tuple[int, int]], marks: dict) -> tuple[dict, float]:
    """Decode the packet between our token and the ACK; turnaround in bit times."""
    seg = [(t, s & 3) for t, s in pads if marks["idle"] + 3 < t < marks["ack"] - 3]
    got = usb.decode(seg, BIT)
    return got, (got["time"] - marks["idle"]) / BIT


def run_model(error_pct: float = 0.0, **kw) -> dict:
    from wirespec import replay
    from wirespec.model import Machine, Pin
    program = isa.assemble(firmware(**kw))
    h = host(error_pct)
    pins = [Pin(f"p{i}", "in", idle=1 if i == 0 else 0, index=i) for i in range(8)]
    m = Machine(program, pins, [])
    events, ext, pads = dict(h["changes"]), usb.J, []
    clash = 0
    for t in range(h["marks"]["end"]):
        if t in events:
            ext = events[t]
            m.set_external(ext)
        pad = (m.out_shadow & m.oe | ext & ~m.oe) & 3
        if m.oe & 3 and ext != usb.J:
            clash += 1
        if not pads or pads[-1][1] != pad:
            pads.append((t, pad))
        m.step()
    words = replay.encode(replay.model_record(m))
    return {"program": program, "timeline": Timeline.from_record(program, words), "words": words,
            "machine": m, "pads": pads, "host": h, "clash": clash}


def run_rtl(error_pct: float = 0.0, **kw) -> dict:
    program = isa.assemble(firmware(**kw))
    h = host(error_pct)
    ev, now = [], 0
    for t, s in h["changes"]:
        ev.append((t - now) << 8 | s)
        now = t
    (cr.TEST / "stim.hex").write_text("\n".join(f"{e:08x}" for e in ev) + "\n")
    cmds, stat_idx = cr.build_commands(program.words, h["marks"]["end"], [], depth=80)
    (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    proc = sim.run("tb_top.v", sim.TOP_SOURCES, ["+stim", "+ext=01", "+smask=03"], "tb_demo_usb")
    resp, pads = [], []
    for line in proc.stdout.splitlines():
        p = line.split()
        if p and p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p and p[0] == "EDGE":
            pads.append((int(p[1]), int(p[2], 16)))
    words, info = cr.read_record(resp, stat_idx)
    return {"program": program, "timeline": Timeline.from_record(program, words), "words": words,
            "info": info, "pads": pads, "host": h}


def sample_phases(tl: Timeline, program: isa.Program) -> list[list[float]]:
    """Per packet, where in its bit each IN sampled, from the record alone:
    the WAITP that caught the first K gives the packet's start exactly."""
    k_pc = next(pc for pc, w in enumerate(program.words) if isa.disasm(w) == "waitp r2, r2, 0")
    out, start = [], None
    for i in tl.inputs():
        if i.kind == "wait" and i.pc == k_pc:
            start = i.cycle - SYNC
            out.append([])
        elif i.kind == "in" and start is not None:
            out[-1].append((i.cycle - SYNC - start) / BIT % 1)
    return [p for p in out if p]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--error", type=float, default=0.0, help="host clock error in percent")
    args = ap.parse_args()
    r = run_rtl(args.error)
    tl, prog = r["timeline"], r["program"]
    print(f"firmware: {len(prog.words)} of {isa.IMEM_WORDS} words; record: {len(r['words'])} packets, {r['info']}")
    try:
        got, turn = reply(r["pads"], r["host"]["marks"])
    except usb.UsbError as e:
        print(f"no valid reply on the pads: {e}")
        return 1
    print(f"reply on the pads: {got['pid']} {got['data'].hex(' ')}, CRC16 good, "
          f"{turn:.2f} bit times after the token (USB allows 2 to 6.5)")
    print(f"worst edge is {got['worst_edge']:.2f} bit from an ideal 1.5 Mbit/s grid "
          f"over {got['bits']} bits")
    print("from the record alone, assuming a nominal host clock:")
    for n, p in enumerate(sample_phases(tl, prog)):
        print(f"  packet {n + 1}: {len(p):2d} samples, at {min(p):.2f} .. {max(p):.2f} of a bit (0.5 = middle)")
    (ROOT / "build").mkdir(exist_ok=True)
    tl.to_vcd(str(ROOT / "build" / "demo_usb.vcd"))
    print("VCD of every rebuilt cycle: build/demo_usb.vcd")
    return 0 if got["data"] == REPORT and got["pid"] == "DATA0" else 1


if __name__ == "__main__":
    raise SystemExit(main())
