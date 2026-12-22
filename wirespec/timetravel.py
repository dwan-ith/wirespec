"""Time-travel debugging over a replay record.

``wirespec.replay`` rebuilds every cycle the chip executed from the program and
the record it read back over SPI.  This module puts a debugger on top of that
history: look at the state on any cycle, search backwards for the last cycle
where something held, find the instruction that last wrote a register, and
export the whole run as a VCD for a waveform viewer.

Nothing here needs the chip to be stopped at the interesting moment, and
nothing needs a breakpoint set in advance: the whole run is already known.
That is the point of recording only the nondeterministic inputs (the idea
behind the ``rr`` debugger).

    tl = Timeline.from_record(program, words)
    bad = tl.reverse_find(lambda s: s.regs[1] == 0x4A, before=tl.end)
    w = tl.last_write(1, before=bad)
    print(tl.describe(w))
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Iterable, Sequence

from . import isa
from .model import RecPacket
from .replay import CycleState, ReplayResult, decode, replay


@dataclass
class Input:
    """One value the chip read from outside, as the record has it."""

    cycle: int          # core step on which it was taken
    kind: str           # "in", "host", "wait" or "rx"
    pc: int | None      # where in the program (None for HOST)
    value: int


class Timeline:
    """The full history of one run, rebuilt from its record."""

    def __init__(self, program: isa.Program, packets: Sequence[RecPacket], result: ReplayResult):
        self.program = program
        self.packets = list(packets)
        self.result = result
        # states[i] is the state *after* core step i (cycle i + 1).
        self.states: list[CycleState] = result.states

    @classmethod
    def from_record(cls, program: isa.Program, words: Iterable[int]) -> "Timeline":
        packets = decode(words)
        return cls(program, packets, replay(program, packets))

    # ------------------------------------------------------------- basics
    @property
    def end(self) -> int:
        """One past the last rebuilt step."""
        return len(self.states)

    def at(self, step: int) -> CycleState:
        """State after core step ``step`` (0-based)."""
        return self.states[step]

    def before(self, step: int) -> CycleState | None:
        """State as core step ``step`` began (None for step 0: reset)."""
        return self.states[step - 1] if step > 0 else None

    def pc_at(self, step: int) -> int:
        prev = self.before(step)
        return 0 if prev is None else prev.pc

    def instruction(self, step: int) -> str:
        """Disassembly of the instruction that occupied step ``step``."""
        prev = self.before(step)
        if prev is not None and prev.delay_left > 0:
            return f"(delay, {prev.delay_left} left)"
        if prev is not None and prev.waiting:
            return "(waiting on pins)"
        pc = self.pc_at(step)
        if pc >= len(self.program.words):
            return "<outside program>"
        return isa.disasm(self.program.words[pc])

    def label_of(self, pc: int) -> str:
        names = [n for n, a in self.program.labels.items() if a == pc and not n.startswith("__")]
        return names[0] if names else ""

    # ------------------------------------------------------------- inputs
    def inputs(self) -> list[Input]:
        out = []
        for p in self.packets:
            if p.kind == "in":
                out.append(Input(p.step, "in", p.payload >> 8, p.payload & 0xFF))
            elif p.kind == "wait":
                out.append(Input(p.step, "wait", p.payload >> 8, p.payload & 1))
            elif p.kind in ("host", "rx"):
                out.append(Input(p.step, "host", None, p.payload))
        return out

    # ------------------------------------------------- reverse execution
    def reverse_find(self, pred: Callable[[CycleState], bool], *, before: int) -> int | None:
        """Latest step < ``before`` whose resulting state satisfies ``pred``."""
        for step in range(min(before, self.end) - 1, -1, -1):
            if pred(self.states[step]):
                return step
        return None

    def forward_find(self, pred: Callable[[CycleState], bool], *, after: int = -1) -> int | None:
        for step in range(after + 1, self.end):
            if pred(self.states[step]):
                return step
        return None

    def last_write(self, reg: int, *, before: int) -> int | None:
        """Latest step < ``before`` on which register ``reg`` changed.

        This is a reverse watchpoint: run backwards until ``reg`` changes.
        """
        for step in range(min(before, self.end) - 1, -1, -1):
            prev = self.before(step)
            old = 0 if prev is None else prev.regs[reg]
            if self.states[step].regs[reg] != old:
                return step
        return None

    def input_at(self, step: int) -> Input | None:
        return next((i for i in self.inputs() if i.cycle == step), None)

    def describe(self, step: int) -> str:
        s = self.at(step)
        pc = self.pc_at(step)
        lab = self.label_of(pc)
        regs = " ".join(f"r{i}={v:04x}" for i, v in enumerate(s.regs))
        where = f"{pc:3d}{(' <' + lab + '>') if lab else ''}"
        line = f"step {step:6d}  pc {where:14s} {self.instruction(step):22s} | {regs}"
        inp = self.input_at(step)
        if inp is not None:
            line += f"  <- read {inp.kind} {inp.value:#x}"
        return line

    # ---------------------------------------------------------------- VCD
    def to_vcd(self, path: str, *, timescale_ns: int = 20,
               extra: dict[str, list[tuple[int, int]]] | None = None) -> None:
        """Write the rebuilt run as a VCD (one timestep per core step).

        ``extra`` adds signals that did not come from the chip, for example the
        real waveform a scope saw, as ``{name: [(step, value), ...]}`` (1 bit).
        """
        sigs = [("pc", 8), *[(f"r{i}", 16) for i in range(8)], ("z", 1), ("c", 1),
                ("pins_out", 8), ("oe", 8), ("fault", 8), ("waiting", 1),
                ("input_read", 1), ("input_value", 16)]
        extra = extra or {}
        ids = {}
        code = 33
        for name, _ in sigs:
            ids[name] = chr(code)
            code += 1
        for name in extra:
            ids[name] = chr(code)
            code += 1
        reads = {i.cycle: i for i in self.inputs()}
        extra_at: dict[int, list[tuple[str, int]]] = {}
        for name, events in extra.items():
            for step, value in events:
                extra_at.setdefault(step, []).append((name, value))

        def fmt(name: str, width: int, value: int) -> str:
            if width == 1:
                return f"{value & 1}{ids[name]}"
            return f"b{value:b} {ids[name]}"

        with open(path, "w") as f:
            f.write(f"$timescale {timescale_ns}ns $end\n$scope module wirespec $end\n")
            for name, width in sigs:
                f.write(f"$var wire {width} {ids[name]} {name} $end\n")
            for name in extra:
                f.write(f"$var wire 1 {ids[name]} {name} $end\n")
            f.write("$upscope $end\n$enddefinitions $end\n")
            last: dict[str, int] = {}
            for step in range(self.end + 1):
                lines = []
                s = self.states[step - 1] if step > 0 else None
                vals = {"pc": 0, "z": 0, "c": 0, "pins_out": 0, "oe": 0, "fault": 0,
                        "waiting": 0, **{f"r{i}": 0 for i in range(8)}}
                if s is not None:
                    vals.update(pc=s.pc, z=s.z, c=s.c, pins_out=s.out_shadow, oe=s.oe,
                                fault=s.fault, waiting=s.waiting,
                                **{f"r{i}": v for i, v in enumerate(s.regs)})
                inp = reads.get(step)
                vals["input_read"] = 1 if inp is not None else 0
                if inp is not None:
                    vals["input_value"] = inp.value
                for name, width in sigs:
                    if name in vals and last.get(name) != vals[name]:
                        lines.append(fmt(name, width, vals[name]))
                        last[name] = vals[name]
                for name, value in extra_at.get(step, []):
                    if last.get(name) != value:
                        lines.append(fmt(name, 1, value))
                        last[name] = value
                if lines:
                    f.write(f"#{step}\n" + "\n".join(lines) + "\n")
