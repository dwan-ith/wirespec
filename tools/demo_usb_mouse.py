"""Demo: a complete low-speed USB mouse in firmware, enumeration included.

demo_usb.py answers one kind of token with one precomputed packet, which is all
that fits in 64 words.  With 256 words and LDW/STW the chip does the whole
device side itself.  The only constants worked out in advance are descriptors,
packet identifiers and the CRC start and end values; the rest is on the chip:

  * clock recovery: it re-times itself on every edge, so a host clock 1.5% off
    is fine even over the 100 or so bits of a SETUP data packet;
  * NRZI, bit stuffing, CRC5 and CRC16, in both directions, one bit at a time
    as the bits go past (33 core cycles each);
  * SETUP/IN/OUT transactions, data toggles, retries, ACK, NAK and STALL;
  * GET_DESCRIPTOR (device, configuration, HID report), SET_ADDRESS,
    SET_CONFIGURATION and the HID class requests a host sends to a mouse;
  * bus reset.

The pointer's motion comes from the host mailbox ({dy, dx}, 0 for "not moving"),
so the RP2350 on the demo board can steer it.

Pins: 0 is D- (with the 1.5 kohm pull-up that marks a low-speed device), 1 is
D+.  ``Bus`` below is the USB host.  It runs against the reference model, reacts
to what the device sends, and logs its own waveform; the same waveform then
drives the RTL, whose replies are decoded again from the pads.

Usage: python tools/demo_usb_mouse.py [--error 0.0]   (host clock error, percent)
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from wirespec import isa, replay, usb  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402

BIT = 50e6 / 1.5e6       # 33.33 core cycles per bit
TX_BIT = 33              # what the firmware sends
MOTION = 0xFB05          # mailbox: x + 5, y - 5

DEVICE = bytes([18, 1, 0x10, 0x01, 0, 0, 0, 8,
                0x09, 0x12, 0x01, 0x00,             # pid.codes test VID/PID 1209:0001
                0x00, 0x01, 0, 0, 0, 1])
REPORT_DESC = bytes([
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00,   # mouse, pointer
    0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01,   # three buttons
    0x95, 0x03, 0x75, 0x01, 0x81, 0x02, 0x95, 0x01, 0x75, 0x05, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F,   # x, y: -127..127
    0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xC0, 0xC0])
CONFIG = bytes([9, 2, 34, 0, 1, 1, 0, 0x80, 50,                   # bus powered, 100 mA
                9, 4, 0, 0, 1, 3, 1, 2, 0,                        # HID, boot, mouse
                9, 0x21, 0x11, 0x01, 0, 1, 0x22, len(REPORT_DESC), 0,
                7, 5, 0x81, 3, 8, 0, 10])                         # interrupt IN 1, 10 ms


# ---------------------------------------------------- constants for the firmware
def crc_step(crc: int, bit: int) -> int:
    """One bit of the reflected CRC16, as the firmware does it."""
    return (crc >> 1) ^ (0xA001 if (crc ^ bit) & 1 else 0)


def crc_before(bits: list[int], after: int = 0xFFFF) -> int:
    """The CRC state that becomes ``after`` once ``bits`` have gone through.

    The firmware runs every bit through the CRC, the PID (and on transmit the
    SYNC) included; starting from this value makes that harmless."""
    for bit in reversed(bits):
        fed = after >> 15                      # the polynomial sets the top bit
        old = ((after ^ (0xA001 if fed else 0)) << 1) & 0xFFFF
        after = old | (fed ^ bit)
    return after


def residue(name: str, data: bytes) -> int:
    """The receiver's CRC register after a good packet, and after the extra 0
    it takes the end-of-packet for before it notices."""
    crc = crc_before(usb.pid_bits("DATA0"))
    for bit in usb.data_packet(name, data) + [0]:
        crc = crc_step(crc, bit)
    return crc


def token_word(addr: int, endp: int) -> int:
    return sum(b << i for i, b in enumerate(usb.token("IN", addr, endp)[8:]))


def words(data: bytes) -> str:
    return ".word " + " ".join(str(b) for b in data)


def first_word(name: str) -> int:
    """SYNC and PID, the first 16 bits sent."""
    return sum(b << i for i, b in enumerate(usb.SYNC + usb.pid_bits(name)))


PIDS = {n: sum(b << i for i, b in enumerate(usb.pid_bits(n))) for n in usb.PID}


def firmware() -> str:
    code = f"""
        setp 0x01                 # J, when driven; r0 stays 0 throughout
    main:
        call rx
    dispatch:                     # a packet is in buf
        ldw r1, r0, buf
        ldw r2, r0, buf+1
        ldw r4, r0, buf+2
        shl r4, 8
        or r4, r2                 # address, endpoint and CRC5 as one number ...
        ldw r2, r0, token
        xor r4, r2                # ... which is now 0 for endpoint 0 at our address
        li r2, {PIDS['IN']}
        cmp r1, r2
        jz in
        or r4, r4
        jnz main                  # not for us

    # ---- SETUP or OUT: the data packet follows
        call rx
        ldw r4, r0, ack_word
        ldw r2, r0, good_setup
        cmp r5, r2
        jz setup
        ldw r2, r0, good_out      # the empty DATA1 that ends a control read
        cmp r5, r2
        jnz main                  # bad CRC: stay silent, the host tries again
        jmp reply
    setup:
        call handshake
        li r6, 1
        stw r6, r0, toggle0       # the answer starts with DATA1
        stw r6, r0, ptr           # by default it is an empty packet
        stw r0, r0, left
        ldw r3, r0, buf+2         # bRequest
        li r6, 5
        cmp r3, r6
        jnz not_address
        ldw r6, r0, buf+3
        stw r6, r0, new_address   # takes effect after the status stage
        jmp main
    not_address:
        ldw r1, r0, buf+1         # bmRequestType
        andi r1, 0x80
        jz main                   # SET_CONFIGURATION, SET_IDLE, SET_PROTOCOL ...
        ldw r6, r0, buf+4
        shl r6, 8
        or r3, r6                 # request and descriptor type
        stw r3, r0, table_end     # so the search always ends; that entry is a STALL
        li r7, table-3
    search:
        addi r7, 3
        ldw r6, r7
        cmp r6, r3
        jnz search
        ldw r2, r7, 1
        ldw r7, r7, 2
        stw r7, r0, ptr
        ldw r3, r0, buf+8         # send at most wLength bytes
        or r3, r3
        jnz all
        ldw r3, r0, buf+7
        cmp r2, r3
        jc all
        mov r2, r3
    all:
        stw r2, r0, left
        jmp main

    # ---- IN
    in:
        or r4, r4
        jz in0
        ldw r2, r0, token_ep1
        cmp r4, r2                # the CRC is linear: endpoint 1 is a fixed difference
        jnz main
        li r4, {first_word('NAK')}
        host r1                   # {{dy, dx}}
        or r1, r1
        jz reply                  # nothing to report
        stw r1, r0, motion+1      # only the low byte of a word is sent
        shr r1, 8
        stw r1, r0, motion+2
        li r1, 3
        li r7, motion
        li r3, toggle1
        call send
        jz main
        jmp dispatch              # no ACK: this is already the next packet
    in0:
        ldw r7, r0, ptr
        li r4, {first_word('STALL')}
        or r7, r7
        jnz in0_data
    reply:
        call handshake
        jmp main
    in0_data:
        ldw r1, r0, left
        li r2, 8
        cmp r1, r2
        jc in0_send
        mov r1, r2
    in0_send:
        li r3, toggle0
        call send
        jnz dispatch
        ldw r6, r0, left
        addi r6, -8
        jc in0_left
        li r6, 0
    in0_left:
        stw r6, r0, left
        ldw r6, r0, ptr
        addi r6, 8
        stw r6, r0, ptr
        ldw r4, r0, new_address
        or r4, r4
        jz main
        stw r0, r0, new_address
        call set_address
        jmp main

    # ---- send r1 bytes from r7 with the toggle at r3; Z = the host took them
    send:
        stw r3, r0, toggle_ptr
        ldw r2, r3
        ldw r4, r2, data_word
        ldw r5, r2, data_crc
        addi r1, 1
        call tx
        call rx
        ldw r1, r0, buf
        li r2, {PIDS['ACK']}
        cmp r1, r2
        jnz no_ack
        ldw r3, r0, toggle_ptr
        ldw r2, r3
        li r6, 1
        xor r2, r6
        stw r2, r3
        and r2, r0                # Z
    no_ack:
        ret

    # ---- transmit SYNC and PID from r4, then r1 - 1 bytes from r7 and the CRC16
    handshake:
        li r1, 0                  # nothing after the PID
    tx:
        dlyi {TURN}
        setm 3
        li r3, 16
        li r2, 6
    tx_bit:                       # always 33 cycles: 1% fast (1.5% is allowed), no jitter
        li r6, 1
        and r6, r4
        jz tx_zero
        addi r2, -1               # a 1 is none, but after six comes a stuffed 0
        jnz tx_crc
        dlyi 31
    tx_zero:
        tog1 3                    # a 0 is a change of level
        li r2, 6
    tx_crc:
        shr r4, 1
        xor r6, r5
        shr r5, 1
        andi r6, 1
        jz tx_crc0
        ldw r6, r0, poly
        xor r5, r6
    tx_next:
        addi r3, -1
        jz tx_more
        dlyi 17
        jmp tx_bit
    tx_crc0:
        dlyi 2
        jmp tx_next
    tx_more:
        addi r1, -1
        jz tx_end
        jc tx_byte
        dlyi 18
        setp 0                    # SE0 for two bits, then J
        dlyi 65
        setp 1
        dlyi 32
        setm 0
        ret
    tx_byte:
        ldw r4, r7
        addi r7, 1
        li r3, 8
        dlyi 10
        jmp tx_bit
    tx_end:                       # the CRC, inverted
        ldw r4, r0, ones
        xor r4, r5
        li r3, 16
        dlyi 11
        jmp tx_bit

    # ---- receive one packet into buf, CRC in r5
    rx_reset:
        li r4, 0
        call set_address
    rx:
        li r1, 1
        waitp r1, r1, 0           # J
    rx_idle:
        waitp r1, r0, 0           # no longer J
        dlyi 9
        in r6
        andi r6, 2
        jnz rx_start
        waitp r1, r1, 500         # SE0: 1.3 us is a keep-alive, 10 us a reset
        in r6
        andi r6, 1
        jnz rx_idle
        jmp rx_reset
    rx_start:
        li r1, 2                  # r1 = the line that is high now: D+ in K
    rx_sync:                      # SYNC ends with the first bit without an edge
        waitp r1, r0, {T_SYNC}
        in r6
        and r6, r1
        jnz rx_synced
        li r6, 3
        xor r1, r6
        jmp rx_sync
    rx_synced:                    # take that bit as the last of a byte 0
        li r2, 6
        li r3, 1
        li r4, 0
        li r7, buf-1
        ldw r5, r0, rx_crc
    rx_one:
        addi r2, -1               # six 1s: the next 0 is stuffing
        li r6, 0x101
        call rx_push
        waitp r1, r0, {T_ONE}     # an edge, or 0.3 into the next bit
    rx_bit:
        in r6
        and r6, r1
        jnz rx_one
        li r6, 3
        xor r1, r6
        or r2, r2
        li r2, 6
        jz rx_stuffed
        li r6, 0
        call rx_push
        in r6
        andi r6, 3
        jz rx_done                # SE0: end of packet
    rx_zero:
        waitp r1, r0, {T_ZERO}
        jmp rx_bit
    rx_stuffed:
        dlyi {D_STUFF}
        jmp rx_zero

    rx_push:                      # one bit (r6 = 0 or 0x101) into r4 and the CRC
        or r4, r6
        shr r4, 1
        xor r6, r5
        shr r5, 1
        andi r6, 1
        jz rx_crc0
        ldw r6, r0, poly
        xor r5, r6
    rx_count:
        addi r3, -1
        jnz rx_same
        stw r4, r7
        addi r7, 1
        li r3, 8
        ret
    rx_same:
        dlyi 4
        ret
    rx_crc0:
        dlyi 2
        jmp rx_count

    # ---- the token word for address r4: a CRC5 over address and endpoint 0
    set_address:
        stw r0, r0, toggle1
        mov r5, r4
        li r6, 11
    crc5:
        mov r7, r5
        shr r5, 1
        andi r7, 1
        jz crc5_next
        li r7, 0x14
        xor r5, r7
    crc5_next:
        addi r6, -1
        jnz crc5
        shl r5, 11
        or r4, r5
        ldw r7, r0, token0        # linear again: the word for address 0
        xor r4, r7
        stw r4, r0, token
    rx_done:
        ret
    """
    data = {
        "poly": [0xA001], "ones": [0xFFFF],
        "rx_crc": [crc_before([1] + usb.pid_bits("DATA0"))],
        "good_setup": [residue("DATA0", bytes(8))], "good_out": [residue("DATA1", b"")],
        "ack_word": [first_word("ACK")],
        "data_word": [first_word("DATA0"), first_word("DATA1")],
        "data_crc": [crc_before(usb.SYNC + usb.pid_bits("DATA0")),
                     crc_before(usb.SYNC + usb.pid_bits("DATA1"))],
        "token0": [token_word(0, 0)], "token_ep1": [token_word(0, 1) ^ token_word(0, 0)],
        "device": DEVICE, "config": CONFIG, "report": REPORT_DESC, "status": [0, 0],
        # request and descriptor type, length, address
        "table": [0x0106, len(DEVICE), "device", 0x0206, len(CONFIG), "config",
                  0x2206, len(REPORT_DESC), "report", 0x0000, 2, "status",
                  0x0101, 3, "motion"],
        "table_end": [0, 0, 0],
        # variables
        "token": [token_word(0, 0)], "toggle0": [0], "toggle1": [0], "toggle_ptr": [0],
        "left": [0], "ptr": [1], "new_address": [0], "motion": [0] * 3, "buf_1": [0], "buf": [0] * 12,
    }
    where, at = {}, isa.CODE_WORDS
    for name, vals in data.items():
        where[name] = at
        at += len(vals)
    code = re.sub(r"\b(" + "|".join(sorted(data, key=len, reverse=True)) + r")([+-]\d+)?(?=\s*(#.*)?$)",
                  lambda m: str(where[m[1]] + int(m[2] or 0)), code, flags=re.M)
    n = len(isa.assemble(code).words)
    if n > isa.CODE_WORDS:
        raise ValueError(f"{n} code words")
    vals = [where.get(v, v) for vs in data.values() for v in vs]
    return code + f"\n.space {isa.CODE_WORDS - n}\n.word " + " ".join(map(str, vals)) + "\n"


# Timing, in core cycles.  A bit without an edge is called 10 cycles (0.3 bit)
# after the edge would have come: the work for it takes 22 cycles, and must be
# done before the next edge can arrive or the lateness would build up.
TURN = 95
T_SYNC = 32
T_ZERO = 13
T_ONE = 9
D_STUFF = 20


# ---------------------------------------------------------------- the USB host
class Bus:
    """A USB host on the pads of the reference model.

    Times are core cycles.  ``changes`` logs what the host did, for replaying
    the same waveform into the RTL; ``pads`` is what both sides did together."""

    def __init__(self, error_pct: float = 0.0, motion: int = MOTION, program: isa.Program | None = None):
        self.program = program or isa.assemble(firmware())
        pins = [Pin(f"p{i}", "in", idle=1 if i == 0 else 0, index=i) for i in range(8)]
        self.m = Machine(self.program, pins, [])
        self.m.host_data = motion
        self.bit = BIT / (1 + error_pct / 100)
        self.t = 0.0                      # host time; the machine runs up to it
        self.changes, self.pads = [(0, usb.J)], []
        self.state = usb.J
        self.clash = 0
        self.packets: list[tuple[str, dict]] = []     # everything on the bus, in order
        self.turnaround: list[float] = []
        self.worst_edge = 0.0
        self.drive(usb.J, 12)

    def _step(self) -> int:
        m = self.m
        pad = (m.out_shadow & m.oe | self.state & ~m.oe) & 3
        if m.oe & 3 and self.state != usb.J:
            self.clash += 1               # both ends driving
        if not self.pads or self.pads[-1][1] != pad:
            self.pads.append((m.cycle, pad))
        m.step()
        return pad

    def drive(self, state: int, bits: float) -> None:
        if state != self.state:
            self.state = state
            self.changes.append((self.m.cycle, state))
            self.m.set_external(state)
        self.t += bits * self.bit
        while self.m.cycle < round(self.t):
            self._step()

    def send(self, packet: list[int], what: str = "", spoil: int | None = None) -> None:
        """One packet; ``spoil`` flips that bit of it."""
        self.drive(usb.J, 3)
        if spoil is not None:
            packet = packet[:spoil] + [1 - packet[spoil]] + packet[spoil + 1:]
        for s in usb.line_states(packet):
            self.drive(s, 1)
        self.eop = self.m.cycle - self.bit           # its SE0-to-J edge
        self.packets.append(("host", {"pid": what}))

    def receive(self) -> dict | None:
        """The device's packet, or None if it says nothing for 18 bit times."""
        first = len(self.pads)
        start = self.m.cycle
        while True:
            self.drive(usb.J, 1)
            new = self.pads[first:]
            if not new and self.m.cycle - start > 18 * self.bit:
                return None
            if len(new) > 1 and new[-1][1] == usb.J and new[-2][1] == usb.SE0 \
                    and self.m.cycle - new[-1][0] > self.bit:
                break
            if self.m.cycle - start > 150 * self.bit:
                raise usb.UsbError("the device does not stop sending")
        got = usb.decode(new, TX_BIT)
        self.turnaround.append((got["time"] - self.eop) / self.bit)
        self.worst_edge = max(self.worst_edge, got["worst_edge"])
        self.packets.append(("device", got))
        return got

    def reset(self) -> None:
        self.drive(usb.SE0, 30)           # 20 us; a real one is 10 ms or more
        self.drive(usb.J, 10)

    def keep_alive(self) -> None:
        self.drive(usb.SE0, 2)
        self.drive(usb.J, 5)

    # ---- transactions; each retries a silent device, as a host does
    def token(self, pid: str, addr: int, endp: int) -> None:
        self.send(usb.token(pid, addr, endp), pid)

    def write(self, pid: str, addr: int, data: bytes, toggle: int, spoil: int | None = None) -> int:
        """SETUP or OUT; returns how often it had to be sent."""
        for attempt in range(1, 4):
            self.token(pid, addr, 0)
            self.send(usb.data_packet(f"DATA{toggle}", data), f"DATA{toggle}",
                      spoil if attempt == 1 else None)
            got = self.receive()
            if got:
                assert got["pid"] == "ACK", got
                return attempt
        raise usb.UsbError(f"no answer to {pid}")

    def read(self, addr: int, endp: int, toggle: int, lose_ack: bool = False) -> bytes | str:
        """IN: the data, or "NAK" or "STALL"."""
        for _ in range(3):
            self.token("IN", addr, endp)
            got = self.receive()
            if got is None:
                continue
            if not got["pid"].startswith("DATA"):
                return got["pid"]
            assert got["pid"] == f"DATA{toggle}", (got, toggle)
            if lose_ack:                  # the device must send the same again
                lose_ack = False
                continue
            self.send(usb.pid_bits("ACK"), "ACK")
            return got["data"]
        raise usb.UsbError(f"no answer to IN {addr}.{endp}")

    def control_read(self, addr: int, setup: bytes, **faults) -> bytes | str:
        self.write("SETUP", addr, setup, 0, faults.get("spoil"))
        want, out, toggle = setup[6] | setup[7] << 8, b"", 1
        while len(out) < want:
            got = self.read(addr, 0, toggle, faults.get("lose_ack", False))
            if isinstance(got, str):
                return got
            assert len(got) <= min(8, want - len(out)), "the device sent more than was asked for"
            out, toggle = out + got, toggle ^ 1
            if len(got) < 8:
                break
        self.write("OUT", addr, b"", 1)
        return out

    def control_write(self, addr: int, setup: bytes) -> None:
        self.write("SETUP", addr, setup, 0)
        assert self.read(addr, 0, 1) == b""


def setup(kind: int, request: int, value: int, index: int, length: int) -> bytes:
    return bytes([kind, request, value & 255, value >> 8, index & 255, index >> 8, length & 255, length >> 8])


GET_DEVICE_8 = setup(0x80, 6, 0x0100, 0, 8)


def enumerate_mouse(bus: Bus, addr: int = 5, reports: int = 2) -> dict:
    """What a PC does when a mouse is plugged in, in the order Linux does it."""
    bus.keep_alive()
    bus.reset()
    out = {"device8": bus.control_read(0, GET_DEVICE_8)}
    bus.control_write(0, setup(0, 5, addr, 0, 0))
    bus.drive(usb.J, 20)                                          # 2 ms on a real bus
    out["device"] = bus.control_read(addr, setup(0x80, 6, 0x0100, 0, 18))
    out["config9"] = bus.control_read(addr, setup(0x80, 6, 0x0200, 0, 9))
    out["config"] = bus.control_read(addr, setup(0x80, 6, 0x0200, 0, 34))
    bus.control_write(addr, setup(0, 9, 1, 0, 0))                 # SET_CONFIGURATION
    bus.control_write(addr, setup(0x21, 10, 0, 0, 0))             # SET_IDLE
    out["report_desc"] = bus.control_read(addr, setup(0x81, 6, 0x2200, 0, len(REPORT_DESC)))
    out["reports"] = [bus.read(addr, 1, k & 1) for k in range(reports)]
    return out


def first_contact(bus: Bus, addr: int = 5) -> bytes:
    """The start of an enumeration, short enough for a gate-level simulation:
    reset, a control read, SET_ADDRESS, and a mouse report from the new address."""
    bus.reset()
    assert bus.control_read(0, GET_DEVICE_8) == DEVICE[:8]
    bus.control_write(0, setup(0, 5, addr, 0, 0))
    return bus.read(addr, 1, 0)


def _padding(program: isa.Program) -> int:
    n = 0
    while program.words[isa.CODE_WORDS - 1 - n] == 0:
        n += 1
    return n


def run_rtl(bus: Bus, motion: int = MOTION) -> dict:
    """Drive the RTL with the waveform ``bus`` logged and return its pads."""
    import cosim_replay as cr
    import sim
    from wirespec import host
    ev, now = [], 0
    for t, s in bus.changes:
        ev.append((t - now) << 8 | s)
        now = t
    (cr.TEST / "stim.hex").write_text("\n".join(f"{e:08x}" for e in ev) + "\n")
    cmds, stat_idx = host.build_commands(bus.program.words, bus.m.cycle, [], mailbox=motion)
    (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
    proc = sim.run("tb_top.v", sim.TOP_SOURCES, ["+stim", "+ext=01", "+smask=03"], "tb_demo_usb_mouse")
    resp, pads = [], []
    for line in proc.stdout.splitlines():
        p = line.split()
        if p and p[0] == "RESP":
            resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
        elif p and p[0] == "EDGE":
            # the testbench prints 16 bits of the cycle before the change
            t = int(p[1]) + 1
            while pads and t < pads[-1][0]:
                t += 1 << 16
            pads.append((t, int(p[2], 16) & 3))
    words, info = host.read_record(resp, stat_idx)
    return {"pads": pads, "words": words, "info": info}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--error", type=float, default=0.0, help="host clock error in percent")
    args = ap.parse_args()
    bus = Bus(args.error)
    got = enumerate_mouse(bus)
    print(f"firmware: {isa.CODE_WORDS - _padding(bus.program)} of {isa.CODE_WORDS} code words, "
          f"{len(bus.program.words) - isa.CODE_WORDS} words of tables and buffers")
    for who, p in bus.packets:
        print(f"  {who:6s} {p['pid']:6s} {p['data'].hex(' ') if 'data' in p else ''}".rstrip())
    ok = (got["device"], got["config"], got["report_desc"]) == (DEVICE, CONFIG, REPORT_DESC)
    n = sum(w == "device" for w, _ in bus.packets)
    print(f"enumerated: {ok}; {n} packets sent by the device, all with good CRC and stuffing; "
          f"turnaround {min(bus.turnaround):.2f} to {max(bus.turnaround):.2f} bit times (USB allows 2 to 6.5)")
    rtl = run_rtl(bus)
    same = rtl["pads"] == bus.pads[1:]            # [0] is the idle level at the start
    print(f"the RTL's pads over the same {bus.m.cycle} cycles: "
          f"{'identical, edge for edge' if same else 'DIFFERENT'}; record {rtl['info']}")
    res = replay.replay(bus.program, replay.decode(rtl["words"]))
    print(f"from its record alone: {len(res.states)} cycles rebuilt, up to where the buffer filled")
    return 0 if ok and same else 1


if __name__ == "__main__":
    raise SystemExit(main())
