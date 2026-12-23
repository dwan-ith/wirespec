"""Closed-loop test bench: devices written in Python on the chip's pins.

The reference model runs one cycle at a time, and each device sees the pins
and answers.  What the devices drove is logged, so the same waveform can then
go into the RTL, whose pins must match the model's on every cycle.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from wirespec import isa  # noqa: E402
from wirespec.decoders import Waveform  # noqa: E402
from wirespec.model import Machine, Pin  # noqa: E402


class Bench:
    """``devices`` are callables ``f(cycle, pins) -> pins they pull or drive``.

    A device returns {pin: level}; lines nobody drives rest at ``idle``.  On an
    open-drain line a 0 from anyone wins."""

    def __init__(self, program: isa.Program, devices=(), idle: int = 0xFF):
        self.program, self.devices, self.idle = program, list(devices), idle
        self.m = Machine(program, [Pin(f"p{i}", "in", index=i) for i in range(8)], [])
        self.changes = [(0, idle)]
        self.pads: list[tuple[int, int]] = []
        self.m.set_external(idle)

    def step(self) -> None:
        m = self.m
        pins = m._compute_wire()
        drive = self.idle
        for f in self.devices:
            for pin, level in (f(m.cycle, pins) or {}).items():
                drive = drive & ~(1 << pin) | (level << pin if self.idle >> pin & 1 == 0 or level else 0)
        if drive != self.changes[-1][1]:
            self.changes.append((m.cycle, drive))
            m.set_external(drive)
            pins = m._compute_wire()
        if not self.pads or self.pads[-1][1] != pins:
            self.pads.append((m.cycle, pins))
        m.step()

    def run(self, cycles: int, until=None) -> None:
        end = self.m.cycle + cycles
        while self.m.cycle < end and not self.m.halted and not (until and until(self)):
            self.step()

    def wave(self, pin: int) -> Waveform:
        """The level of a pin, for wirespec.decoders."""
        out, last = [], None
        for t, pins in self.pads:
            v = pins >> pin & 1
            if v != last:
                out.append((t, v))
                last = v
        return Waveform(out[1:], out[0][1])

    def rtl(self, name: str) -> dict:
        """The same input into the RTL: pads, streamed record, and its status."""
        import cosim_replay as cr
        import sim
        from wirespec import host
        ev, now = [], 0
        for t, level in self.changes:
            ev.append((t - now) << 8 | level)
            now = t
        (cr.TEST / "stim.hex").write_text("\n".join(f"{e:08x}" for e in ev) + "\n")
        cmds, stat = host.build_commands(self.program.words, self.m.cycle, [], stream=True)
        (cr.TEST / "host_cmds.hex").write_text("\n".join(f"{c & 0xFFFFFF:06x}" for c in cmds) + "\n")
        proc = sim.run("tb_top.v", sim.TOP_SOURCES,
                       ["+stim", f"+ext={self.idle:02x}", "+smask=ff"], f"tb_bench_{name}")
        pads, packets, resp = [], [], []
        for line in proc.stdout.splitlines():
            p = line.split()
            if p and p[0] == "PKT":
                packets.append(int(p[1], 16))
            elif p and p[0] == "RESP":
                resp.append(int(p[2].replace("x", "0").replace("z", "0"), 16))
            elif p and p[0] == "EDGE":
                pads.append((int(p[1]) + 1, int(p[2], 16)))
        return {"pads": pads, "packets": packets, "info": host.parse_rec_stat(resp[stat])}


def example(name: str, **defines: int) -> isa.Program:
    path = ROOT / "examples" / "asm" / f"{name}.s"
    return isa.assemble(path.read_text(encoding="utf-8"), path.name, defines)


# ---- the devices

class UartSender:
    """Sends bytes on ``pin``; ``bit`` is in cycles and need not be whole."""

    def __init__(self, pin: int, bit: float, data: bytes, start: int = 1000, gap: float = 0):
        self.pin, self.bit, self.start, self.period = pin, bit, start, bit * (10 + gap)
        self.frames = [[0] + [b >> i & 1 for i in range(8)] + [1] for b in data]

    def __call__(self, t: int, pins: int) -> dict:
        if t < self.start:
            return {}
        n, rest = divmod(t - self.start, self.period)
        if n >= len(self.frames) or rest >= 10 * self.bit:
            return {}
        return {self.pin: self.frames[int(n)][int(rest / self.bit)]}


class SpiTarget:
    """Shifts ``reply`` out and keeps what it gets, in any mode."""

    def __init__(self, mode: int, reply: bytes, sclk=0, mosi=1, miso=2, cs=3, delay: int = 1):
        self.cpol, self.cpha = mode >> 1, mode & 1
        self.bits = [b >> i & 1 for b in reply for i in range(7, -1, -1)]
        self.pin = (sclk, mosi, miso, cs)
        self.got: list[int] = []
        self.prev, self.sent, self.out, self.delay = None, 0, 0, delay
        self.queue: list[tuple[int, int]] = []

    def _next(self, t: int) -> None:
        self.queue.append((t + self.delay, self.bits[self.sent] if self.sent < len(self.bits) else 0))
        self.sent += 1

    def __call__(self, t: int, pins: int) -> dict:
        sclk, mosi, miso, cs = (pins >> p & 1 for p in self.pin)
        if self.prev is None:
            self.prev = (sclk, cs)
        was, was_cs = self.prev
        self.prev = (sclk, cs)
        if was_cs and not cs and not self.cpha:
            self._next(t)
        if not cs and sclk != was:
            leading = sclk != self.cpol
            if leading == (not self.cpha):
                self.got.append(mosi)
            else:
                self._next(t)
        while self.queue and self.queue[0][0] <= t:
            self.out = self.queue.pop(0)[1]
        return {} if cs else {self.pin[2]: self.out}

    def bytes(self) -> bytes:
        return bytes(int("".join(map(str, self.got[i:i + 8])), 2) for i in range(0, len(self.got) - 7, 8))


class I2cTarget:
    """A register device: write a register number, read from there on."""

    def __init__(self, addr: int, regs: dict[int, int], scl=0, sda=1, stretch: int = 0):
        self.addr, self.regs, self.stretch = addr, regs, stretch
        self.scl_pin, self.sda_pin = scl, sda
        self.prev = (1, 1)
        self.state, self.n, self.sh, self.ptr = "idle", 0, 0, 0
        self.pull = self.shown = False
        self.hold = self.change = 0

    def __call__(self, t: int, pins: int) -> dict:
        scl, sda = pins >> self.scl_pin & 1, pins >> self.sda_pin & 1
        was_scl, was_sda = self.prev
        self.prev = (scl, sda)
        if scl and was_scl and sda != was_sda:                   # START or STOP
            self.state, self.n, self.sh, self.pull = ("idle" if sda else "addr"), 0, 0, False
        elif scl and not was_scl and self.state != "idle":
            if self.n < 8:
                self.sh = self.sh << 1 | sda
            elif self.state == "send" and sda:
                self.state = "idle"                              # the controller has had enough
            self.n += 1
        elif not scl and was_scl and self.state != "idle":
            self._fall(t)
        if t >= self.change:                     # SDA moves 200 ns after SCL falls
            self.shown = self.pull
        out = {}
        if self.shown:
            out[self.sda_pin] = 0
        if t < self.hold:
            out[self.scl_pin] = 0
        return out

    def _fall(self, t: int) -> None:
        self.change = t + 10
        self.pull = False
        if self.n == 8:                                          # the acknowledge clock is next
            self.hold = t + self.stretch
            if self.state == "addr":
                self.read = self.sh & 1
                self.pull = self.sh >> 1 == self.addr
                self.after = ("send" if self.read else "ptr") if self.pull else "idle"
            elif self.state in ("ptr", "write"):
                if self.state == "ptr":
                    self.ptr = self.sh & 0xFF
                else:
                    self.regs[self.ptr] = self.sh & 0xFF
                    self.ptr += 1
                self.pull, self.after = True, "write"
            else:
                self.after = "send"
                self.ptr += 1
        elif self.n == 9:
            self.state, self.n, self.sh = self.after, 0, 0
        if self.state == "send" and self.n < 8:
            self.pull = not self.regs.get(self.ptr, 0xFF) >> (7 - self.n) & 1


class JtagChain:
    """TAP controllers in a row, TDI to TDO.  ``ids``: an IDCODE for each
    device, or None for one that has only a bypass register."""

    #         state: (next with TMS 0, next with TMS 1), IEEE 1149.1 figure 6-1
    NEXT = {"reset": ("idle", "reset"), "idle": ("idle", "sel-dr"),
            "sel-dr": ("cap-dr", "sel-ir"), "cap-dr": ("shift-dr", "exit1-dr"),
            "shift-dr": ("shift-dr", "exit1-dr"), "exit1-dr": ("pause-dr", "update-dr"),
            "pause-dr": ("pause-dr", "exit2-dr"), "exit2-dr": ("shift-dr", "update-dr"),
            "update-dr": ("idle", "sel-dr"),
            "sel-ir": ("cap-ir", "reset"), "cap-ir": ("shift-ir", "exit1-ir"),
            "shift-ir": ("shift-ir", "exit1-ir"), "exit1-ir": ("pause-ir", "update-ir"),
            "pause-ir": ("pause-ir", "exit2-ir"), "exit2-ir": ("shift-ir", "update-ir"),
            "update-ir": ("idle", "sel-dr")}

    def __init__(self, ids, pins=(0, 1, 2, 3), delay: int = 8):
        self.ids, self.pins, self.delay = ids, pins, delay
        self.state, self.prev, self.dr = "pause-ir", 0, []
        self.tdo, self.shown, self.change = 1, 1, 0

    def __call__(self, t: int, pins: int) -> dict:
        tck, tms, tdi = (pins >> p & 1 for p in self.pins[:3])
        if tck and not self.prev:
            if self.state == "cap-dr":           # the device next to TDO is first out
                self.dr = [b for i in self.ids for b in ([0] if i is None else [i >> k & 1 for k in range(32)])]
            elif self.state == "shift-dr" and self.dr:
                self.dr = self.dr[1:] + [tdi]
            self.state = self.NEXT[self.state][tms]
        elif self.prev and not tck:
            self.tdo = (self.dr[0] if self.dr else tdi) if self.state == "shift-dr" else 1
            self.change = t + self.delay
        self.prev = tck
        if t >= self.change:
            self.shown = self.tdo
        return {self.pins[3]: self.shown}


class SwdTarget:
    """A debug port that wakes up in JTAG mode and answers reads of DPIDR."""

    def __init__(self, dpidr: int, ack: int = 1, flip: int = 0, delay: int = 8):
        self.data = [ack >> i & 1 for i in range(3)]
        if ack == 1:
            word = [dpidr >> i & 1 for i in range(32)]
            self.data += word + [(sum(word) + flip) & 1]
        self.delay, self.prev = delay, 0
        self.bits: list[int] = []                # everything sampled while listening
        self.swd = self.ready = False
        self.out: list[int] = []
        self.drive = self.shown = None
        self.change = 0
        self.requests: list[int] = []
        self.turn = False

    def __call__(self, t: int, pins: int) -> dict:
        clk, dio = pins & 1, pins >> 1 & 1
        if clk and not self.prev:
            self._rise(t, dio)
        self.prev = clk
        if t >= self.change:
            self.shown = self.drive
        return {} if self.shown is None else {1: self.shown}

    def _rise(self, t: int, dio: int) -> None:
        if self.out or self.drive is not None:   # answering: a new bit after each rise
            self.drive = self.out.pop(0) if self.out else None
            self.change = t + self.delay
            self.turn = self.drive is None       # the next clock is the turnaround
            return
        if self.turn:
            self.turn = False
            return
        self.bits.append(dio)
        if self.bits[-16:] == [0xE79E >> i & 1 for i in range(16)] and all(self.bits[-66:-16]):
            self.swd = True
        if self.swd and len(self.bits) >= 52 and self.bits[-52:] == [1] * 50 + [0, 0]:
            self.ready, self.bits = True, []
        if self.ready and len(self.bits) >= 8 and self.bits[-8]:
            request = sum(b << i for i, b in enumerate(self.bits[-8:]))
            self.requests.append(request)
            self.bits = []
            if request == 0xA5:
                self.out = list(self.data)       # from the next rise on, the turnaround's


class Ps2Keyboard:
    """Answers each command with ``reply`` and keeps the clock (12.5 kHz)."""

    HALF = 2000

    def __init__(self, reply: bytes, flip: int = -1):
        self.reply, self.flip = reply, flip      # flip: which byte goes out with wrong parity
        self.commands: list[tuple[int, bool]] = []
        self.low = 0
        self.plan: list[tuple[int, int, int]] = []           # (when, clk, data)
        self.clk = self.data = 1
        self.sample: list[int] = []
        self.got: list[int] = []

    def __call__(self, t: int, pins: int) -> dict:
        clk, dat = pins & 1, pins >> 1 & 1
        if self.clk and not clk:
            self.low += 1                        # the host holds the clock
        elif self.clk:
            if self.low > 5000 and not dat and not self.plan:
                self._receive(t)                 # released after 100 us, with a start bit
            self.low = 0
        if self.sample and t >= self.sample[0]:
            self.sample.pop(0)
            self.got.append(dat)
            if len(self.got) == 10:
                byte = sum(b << i for i, b in enumerate(self.got[:8]))
                self.commands.append((byte, sum(self.got[:9]) % 2 == 1 and self.got[9] == 1))
        while self.plan and t >= self.plan[0][0]:
            _, self.clk, self.data = self.plan.pop(0)
        return {p: 0 for p, v in ((0, self.clk), (1, self.data)) if not v}

    def _receive(self, t: int) -> None:
        h, self.got = self.HALF, []
        t += h
        for i in range(10):                      # 8 data, parity, stop
            self.plan += [(t, 0, 1), (t + h, 1, 1)]
            self.sample.append(t + h)
            t += 2 * h
        self.plan += [(t - h // 2, 1, 0), (t, 0, 0), (t + h, 1, 0), (t + h + h // 2, 1, 1)]
        t += 6 * h
        for n, byte in enumerate(self.reply):
            data = [byte >> i & 1 for i in range(8)]
            for b in [0, *data, (sum(data) + 1 + (n == self.flip)) & 1, 1]:
                self.plan += [(t - h // 2, 1, b), (t, 0, b), (t + h, 1, b)]
                t += 2 * h
            t += 5 * h
