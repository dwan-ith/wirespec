"""Load, run and read back a WireSpec program from the Tiny Tapeout demo board.

MicroPython on the board's RP2350 (TT demo board SDK, ``ttboard``).  Copy two
files to the board, next to your program image:

    wirespec/host.py      ->  /wirespec_host.py   (the host protocol, shared
                                                   with the RTL co-simulation)
    tools/rp2350/wirespec_loader.py -> /wirespec_loader.py

then, at the board's REPL:

    import wirespec_loader as wl
    wl.start()                          # select the project, 50 MHz clock, reset
    rec = wl.run_hex("/blink.hex")      # load, run until HALT, read the record
    wl.save_record(rec, "/blink_rec.hex")

A run that reads more than 256 inputs needs the live stream, which a PIO state
machine and DMA collect in the board's memory, here up to 50,000 packets:

    rec = wl.run_hex("/uart_echo.hex", stream=50000)

Copy ``blink_rec.hex`` back to the PC and rebuild every cycle of the run:

    python -m wirespec replay blink.s blink_rec.hex --inputs --vcd blink.vcd

STATUS: this script has NOT been run on silicon or on a demo board yet.  The
command words come from wirespec/host.py, which the RTL co-simulation drives
through test/tb_top.v on every test run, and the SPI framing below follows
that testbench's spi_xfer task.  The board-specific calls (``ttboard``) follow
the TT MicroPython SDK README.  tests/test_loader.py runs this file under
CPython against a fake chip, and the PIO program in a small emulator against
the stream's timing.  The PIO and DMA set-up follows the MicroPython docs.

Pins: ui_in[0] SCLK, ui_in[1] MOSI, ui_in[2] CS_N, uo_out[0] MISO (SPI mode 0,
MSB first).  The protocol pins uio[7:0] are left to the PMOD; the RP2350 does
not drive them.
"""

try:
    import wirespec_host as host          # on the board
except ImportError:                       # CPython: tests and the PC side
    from wirespec import host

SCLK, MOSI, CS_N = 0x01, 0x02, 0x04
PROJECT = "wirespec"
CLOCK_HZ = 50_000_000


class Board:
    """The demo board's ui_in / uo_out, via the SDK's fast byte calls."""

    def __init__(self, project=PROJECT, clock_hz=CLOCK_HZ):
        from ttboard.demoboard import DemoBoard
        from ttboard.mode import RPMode
        import ttboard.util.platform as platform

        self.tt = DemoBoard.get()
        self.tt.mode = RPMode.ASIC_RP_CONTROL
        self.tt.shuttle.find(project)[0].enable()
        self.tt.uio_oe_pico.value = 0         # never drive the protocol pins
        self.tt.clock_project_PWM(clock_hz)
        self.write = platform.write_ui_in_byte
        self.read = platform.read_uo_out_byte
        self.write(CS_N)
        self.tt.reset_project(True)
        self.tt.reset_project(False)


class Link:
    """48-bit SPI transactions over any object with write(byte) / read()."""

    def __init__(self, port):
        self.port = port

    def xfer(self, word):
        w, r = self.port.write, self.port.read
        w(CS_N)
        w(0)                                   # CS low
        for k in range(23, -1, -1):            # 24 command bits, MSB first
            b = MOSI if (word >> k) & 1 else 0
            w(b)
            w(b | SCLK)                        # chip samples on the rising edge
            w(b)
        resp = 0
        for _ in range(24):                    # 24 response bits
            resp = (resp << 1) | (r() & 1)     # MISO is valid before the edge
            w(SCLK)
            w(0)
        w(CS_N)
        return resp

    def run(self, words, mailbox=0x1234, timeout_polls=100000, capture=None):
        """Load and run ``words``; poll until HALT; return (record words, info).
        With a ``capture`` (see Stream) the record comes from the live stream."""
        for c in host.load_commands(words):
            self.xfer(c)
        self.xfer(host.cmd(host.WR_DATA, mailbox))
        mode = 0
        if capture:
            # Stream first and run second: until then the strobe pin is a
            # heartbeat, which the state machine would take for data.
            mode = host.CTRL_STREAM
            self.xfer(host.cmd(host.CTRL, mode))
            capture.start()
        self.xfer(host.cmd(host.CTRL, mode | host.CTRL_RUN))
        status = None
        for _ in range(timeout_polls):
            status = host.parse_status(self.xfer(host.cmd(host.RD_STATUS)))
            if status["halted"]:
                break
        if capture:
            info = host.parse_rec_stat(self.xfer(host.cmd(host.RD_REC_STAT)))
            words_out = capture.stop()
            info["count"] = len(words_out)
        else:
            resp = [self.xfer(c) for c in host.record_read_commands()]
            words_out, info = host.read_record(resp, 0)
        info["status"] = status
        return words_out, info


def _pio_receive():
    """Four bits at each rising edge of the strobe; IN_BASE is uo_out[4].  The
    strobe, uo_out[2], is two pins below it, and pin numbers wrap at 32."""
    wait(1, pin, 30)                           # noqa: F821  (PIO assembler)
    in_(pins, 4)                               # noqa: F821
    wait(0, pin, 30)                           # noqa: F821


class Stream:
    """Collects the live record with a PIO state machine and DMA.

    Demo board v3 (RP2350B): uo_out[0] is GPIO 33, so the PIO block is
    switched to GPIOs 16 to 47.  The strobe is high for one chip clock and low
    for one, 20 ns each, so the RP2350 must run at 100 MHz or more."""

    UO_OUT0 = 33
    PIO, SM = 2, 0

    def __init__(self, packets):
        import array
        import machine
        import rp2

        assert machine.freq() >= 100_000_000, "system clock too slow for the stream"
        self.size = packets
        self.buf = array.array("I", (0 for _ in range(packets)))
        program = rp2.asm_pio(in_shiftdir=rp2.PIO.SHIFT_LEFT, autopush=True, push_thresh=32,
                              fifo_join=rp2.PIO.JOIN_RX)(_pio_receive)
        rp2.PIO(self.PIO).gpio_base(machine.Pin(16))
        self.sm = rp2.StateMachine(4 * self.PIO + self.SM, program, freq=machine.freq(),
                                   in_base=machine.Pin(self.UO_OUT0 + 4))
        self.dma = rp2.DMA()
        self.ctrl = self.dma.pack_ctrl(size=2, inc_read=False, inc_write=True,
                                       treq_sel=(self.PIO << 3) + 4 + self.SM)

    def start(self):
        self.dma.config(read=self.sm, write=self.buf, count=self.size, ctrl=self.ctrl, trigger=True)
        self.sm.active(1)

    def stop(self):
        got = self.size - self.dma.count
        self.sm.active(0)
        self.dma.active(0)
        self.dma.close()
        return list(self.buf[:got])


_link = None


def start(project=PROJECT, clock_hz=CLOCK_HZ):
    global _link
    _link = Link(Board(project, clock_hz))
    return _link


def read_hex(path):
    out = []
    with open(path) as f:
        for line in f:
            line = line.split("#")[0].strip()
            if line:
                out.append(int(line, 16))
    return out


def run_hex(path, mailbox=0x1234, stream=0, timeout_polls=100000):
    words, info = _link.run(read_hex(path), mailbox, timeout_polls, Stream(stream) if stream else None)
    st = info["status"]
    print("halted" if st and st["halted"] else "did not halt", "fault", hex(st["fault"]) if st else "?",
          "record", info["count"], "packets", "(full)" if info["full"] else "")
    return words


def save_record(words, path):
    with open(path, "w") as f:
        for w in words:
            f.write("%08x\n" % w)
