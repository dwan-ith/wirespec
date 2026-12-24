"""Decoders written by other people, reading the RTL's pins.

Everything else in this repository that judges a waveform was written for it,
so a shared misreading of a protocol could hide.  Here the pins of the RTL go
to sigrok's decoders as a logic analyser capture, and the Ethernet frames go
to Wireshark, which checks their checksums and matches replies to requests.

Needs Icarus Verilog, sigrok-cli and tshark; CI has them.  The PS/2 decoder of
libsigrokdecode 0.5.3 loses a bit after every byte; set SIGROKDECODE_DIR to
the decoders of a current checkout, as CI does.

Usage: python tools/external.py [--captures-only] [name ...]
"""

from __future__ import annotations

import argparse
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from bench import (  # noqa: E402
    Bench, I2cTarget, JtagChain, Ps2Keyboard, SpiTarget, SwdTarget, UartSender, example)
from wirespec import ethernet as eth  # noqa: E402

OUT = ROOT / "build" / "external"
REPLY = bytes([0x00, 0xEF, 0x40, 0x19])


def capture(name: str, pads: list[tuple[int, int]], end: int, first: int) -> Path:
    """One byte per 50 MHz clock, as a logic analyser on the pins would store it."""
    data, now, level = bytearray(), 0, first
    for t, v in pads:
        data += bytes([level]) * (t - now)
        now, level = t, v
    data += bytes([level]) * (end - now)
    path = OUT / f"{name}.bin"
    path.write_bytes(data)
    return path


def bench_capture(name: str, bench: Bench, cycles: int) -> Path:
    if cycles:
        bench.run(cycles)
    assert not bench.m.fault, name
    return capture(name, bench.rtl(name)["pads"], bench.m.cycle, bench.idle)


def uart():
    return bench_capture("uart", Bench(example("uart_echo", BIT=434), [UartSender(0, 434, b"Wire\x00\xff")]), 35_000)


def spi(mode: int):
    return bench_capture(f"spi{mode}", Bench(example("spi_controller", MODE=mode), [SpiTarget(mode, REPLY)]), 5000)


def i2c():
    return bench_capture("i2c", Bench(example("i2c_read"), [I2cTarget(0x48, {5: 0x1A, 6: 0xC3}, stretch=500)]), 20_000)


def jtag():
    return bench_capture("jtag", Bench(example("jtag_scan"), [JtagChain([0x4BA00477])]), 20_000)


def swd():
    return bench_capture("swd", Bench(example("swd_id"), [SwdTarget(0x2BA01477)]), 20_000)


def ps2():
    return bench_capture("ps2", Bench(example("ps2_host"), [Ps2Keyboard(b"\xfa\x1c\xf0\x1c")]), 300_000)


def can():
    import demo_can
    return bench_capture("can", demo_can.scenario()[0], 0)


def usb():
    import demo_usb_mouse as mouse
    bus = mouse.Bus()
    mouse.enumerate_mouse(bus)
    return capture("usb", mouse.run_rtl(bus)["pads"], bus.m.cycle, 1)


def onewire():
    import demo_onewire as ow
    pads = ow.run_rtl(True, 45 * ow.US, nbytes=8)["pads"]      # the whole ID
    return capture("onewire", pads, pads[-1][0] + 5000, 1)


def ethernet() -> Path:
    """What was on the wire, both ways: the requests, and the frames that the
    RTL's transmit pair carried, each with the FCS it came with."""
    import demo_ethernet as demo
    pc, sent = demo.Station(), []
    send = pc.send
    pc.send = lambda data, **kw: (sent.append((pc.m.cycle, data)), send(data, **kw))
    demo.talk(pc)
    pads = [p for p in demo.run_rtl(pc)["pads"]]
    frames, group = [], []
    for t, p in pads:
        if not p and group:                          # both low: the frame is over
            edges = [(a * demo.NS, v >> 2 & 1) for a, v in group + [(t, 0)]]
            if len(edges) > 20:                      # not a link pulse
                got = eth.receive(edges[1:] if edges[0][1] == 0 else edges)
                frames.append((group[0][0], got["body"] + got["fcs"]))
            group = []
        elif p:
            group.append((t, p))
    path = OUT / "ethernet.pcap"
    with path.open("wb") as f:                       # link type Ethernet, 4 bytes of FCS
        f.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1 | 1 << 26 | 2 << 28))
        for t, data in sorted(sent + frames):
            us = round(t * demo.NS / 1000)
            f.write(struct.pack("<IIII", us // 10**6, us % 10**6, len(data), len(data)) + data)
    return path


CAN_WANT = [f"{kind}: {v}" for ident, body in ((0x7E0, b"hello"), (0x100, b"first"), (0x200, b"CAN"), (0x7E1, b"hello"))
            for kind, v in [("Identifier", f"{ident} ({ident:#x})"),
                            *((f"Data byte {i}", f"{b:#04x}") for i, b in enumerate(body)),
                            ("ACK slot", "ACK")]]
# What makes the capture; sigrok's decoders; what the last one must report, in
# this order; and what it must not.
CHECKS = {
    "uart": (uart, "uart:rx=1:baudrate=115200:format=hex", ["57", "69", "72", "65", "00", "FF"], "error"),
    **{f"spi{m}": (lambda m=m: spi(m), f"spi:clk=0:mosi=1:miso=2:cs=3:cpol={m >> 1}:cpha={m & 1}",
                   ["00 EF 40 19", "9F A5 01 FE"], "error") for m in range(4)},
    "i2c": (i2c, "i2c:scl=0:sda=1",
            ["Start", "Address write: 48", "ACK", "Data write: 05", "ACK", "Start repeat", "Address read: 48",
             "ACK", "Data read: 1A", "ACK", "Data read: C3", "NACK", "Stop"], "error"),
    "jtag": (jtag, "jtag:tck=0:tms=1:tdi=2:tdo=3",
             ["TEST-LOGIC-RESET", "CAPTURE-DR", "DR TDO: " + "1" * 33 + f"{0x4BA00477:032b}", "UPDATE-DR"], "error"),
    "swd": (swd, "swd:swclk=0:swdio=1", ["LINERESET", "JTAG->SWD", "LINERESET", "IDCODE", "OK", "0x2ba01477"], "error"),
    "ps2": (ps2, "ps2:clk=0:data=1",
            # and a last 1c, but the program halts, and the capture ends, inside its last clock
            ["Data: f4", "Parity OK", "Data: fa", "Parity OK", "Data: 1c", "Parity OK", "Data: f0", "Parity OK"],
            "error"),
    "onewire": (onewire, "onewire_link:owr=0,onewire_network",
                ["Reset/presence: true", "ROM command: 0x33", "ROM: 0x7800000be1534a28"], "error"),
    "can": (can, "can:can_rx=0:nominal_bitrate=250000", CAN_WANT, "must"),
    "usb": (usb, "usb_signalling:dm=0:dp=1:signalling=low-speed,usb_packet,usb_request",
            ["[ 80 06 00 01 00 00 12 00 ][ 12 01 10 01 00 00 00 08 09 12 01 00 00 01 00 00 00 01 ] : ACK",
             "[ 00 09 01 00 00 00 00 00 ][ ] : ACK", "in: [ 00 05 FB ] : ACK", "in: [ 00 05 FB ] : ACK"], "error"),
}
# Each line of tshark: is the FCS good, IP and ICMP checksums good, who, and what it is
FIELDS = ["eth.fcs.status", "ip.checksum.status", "icmp.checksum.status", "arp.opcode", "icmp.type",
          "arp.src.proto_ipv4", "ip.src", "icmp.resp_to", "_ws.malformed"]
FRAMES = [["1", "", "", "1", "", "192.168.1.10", "", "", ""], ["1", "", "", "2", "", "192.168.1.50", "", "", ""],
          ["1", "1", "1", "", "8", "", "192.168.1.10", "", ""], ["1", "1", "1", "", "0", "", "192.168.1.50", "3", ""]]


def missing(lines: list[str], want: list[str]) -> str | None:
    """The first of ``want`` that does not follow the ones before it."""
    left = iter(lines)
    return next((w for w in want if not any(line == w or len(w) > 3 and w in line for line in left)), None)


def sigrok(path: Path, decoders: str) -> list[str]:
    p = subprocess.run(["sigrok-cli", "-i", str(path), "-I", "binary:numchannels=8:samplerate=50000000",
                        "-P", decoders, "-A", decoders.split(",")[-1].split(":")[0]],
                       capture_output=True, text=True, timeout=300)
    assert p.returncode == 0, p.stderr
    return [line.partition(": ")[2] for line in p.stdout.splitlines()]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--captures-only", action="store_true")
    ap.add_argument("names", nargs="*", help=" ".join([*CHECKS, "ethernet"]))
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    bad = 0
    for name, (make, decoders, want, never) in CHECKS.items():
        if args.names and name not in args.names:
            continue
        path = make()
        if args.captures_only:
            continue
        lines = sigrok(path, decoders)
        lost, wrong = missing(lines, want), [x for x in lines if never in x.lower()]
        bad += bool(lost or wrong)
        print(f"{name}: " + (f"NOT as expected; missing {lost!r}, complaints {wrong}" if lost or wrong
                             else f"sigrok reads all {len(want)} things expected"))
        if lost or wrong:
            print("\n".join("    " + x for x in lines if x not in ("0", "1")))
    if not args.names or "ethernet" in args.names:
        path = ethernet()
        if not args.captures_only:
            p = subprocess.run(["tshark", "-r", str(path), "-o", "eth.check_fcs:TRUE", "-o", "ip.check_checksum:TRUE",
                                "-T", "fields", *(a for f in FIELDS for a in ("-e", f))],
                               capture_output=True, text=True, timeout=120)
            got = [line.split("\t") for line in p.stdout.splitlines()]
            bad += got != FRAMES
            print("ethernet: " + ("Wireshark finds every checksum good and matches the reply to its ping"
                                  if got == FRAMES else f"NOT as expected: {got}\n{p.stderr}"))
    return bool(bad)


if __name__ == "__main__":
    raise SystemExit(main())
