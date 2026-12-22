"""Cycle-accurate WS-24 reference model.

This model is written from the ISA and monitor specification, not from the RTL.
It is the oracle used for differential simulation and for the protocol tests.

Pin semantics
-------------
``pins_wire`` is the actual value on the eight pads.  The chip drives a pin when
its output-enable bit is set:

* push-pull: the pad is driven to ``out_shadow``;
* open-drain: a 0 drives the pad low, a 1 releases it to the external level.

``pins_sync`` is what the core and the monitor actually see.  Pins the chip
drives come straight from its own output registers.  Externally driven values
(inputs, and released open-drain pins) pass through a two-flop synchroniser,
so they are seen two core steps late.  The synchroniser shifts only on steps
the core executes (and during reset), which keeps a run deterministic per
step.  ``IN``, ``WAITP`` and every monitor rule read ``pins_sync``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Iterable, Sequence

from . import isa


@dataclass
class Shifters:
    """The TX and RX shifters: what ``src/ws_core.v`` holds for them."""

    tx_period: int = 1
    tx_pin: int = 0
    tx_diff: bool = False
    tx_msb: bool = False
    tx_cnt: int = 0                 # steps until the bit on the pin ends
    tx_left: int = 0                # bits of the current word still to come
    tx_word: tuple[int, int] = (0, 0)              # value, bits
    tx_hold: tuple[int, int] | None = None         # the next word
    rx_period: int = 0              # 0: off
    rx_pin: int = 0
    rx_msb: bool = False
    rx_bits: int = 1
    rx_cnt: int = 0
    rx_left: int = 0                # bits - 1 still to come
    rx_word: int = 0
    rx_hold: int = 0
    rx_full: bool = False
    # what the instruction of this step sees and does
    was_full: tuple[bool, bool] = (False, False)
    rx_seen: int = 0
    rx_taken: bool = False

    @property
    def tx_idle(self) -> bool:
        return not (self.tx_cnt or self.tx_left or self.tx_hold)

    def begin(self, pins: int) -> tuple[int, int, bool]:
        """Advance one step; returns (pin mask, pin values, RX word finished)."""
        self.was_full = (self.tx_hold is not None, self.rx_full)
        self.rx_seen, self.rx_taken = self.rx_hold, False
        mask = value = 0
        if self.tx_cnt:
            self.tx_cnt -= 1
        elif self.tx_left or self.tx_hold:
            if not self.tx_left:
                self.tx_word, self.tx_hold = self.tx_hold, None
                self.tx_left = self.tx_word[1]
            word, bits = self.tx_word
            index = self.tx_left - 1 if self.tx_msb else bits - self.tx_left
            bit = word >> index & 1
            other = self.tx_pin ^ 1
            mask = 1 << self.tx_pin | (1 << other if self.tx_diff else 0)
            value = (1 << self.tx_pin if bit else 1 << other) & mask
            self.tx_left -= 1
            self.tx_cnt = self.tx_period - 1
        done = False
        if self.rx_period:
            if self.rx_cnt:
                self.rx_cnt -= 1
            else:
                index = self.rx_left if self.rx_msb else self.rx_bits - 1 - self.rx_left
                self.rx_word |= (pins >> self.rx_pin & 1) << index
                self.rx_cnt = self.rx_period - 1
                if self.rx_left:
                    self.rx_left -= 1
                else:
                    done = True
                    self.rx_hold, self.rx_word = self.rx_word, 0
                    self.rx_left = self.rx_bits - 1
                    self.rx_full = True
        return mask, value, done


class UnloadedMemory(Exception):
    """LDW/STW outside the loaded image, where the chip's memory is undefined."""


@dataclass
class Pin:
    name: str
    mode: str = "in"  # "in", "out", "io"
    idle: int = 0
    open_drain: bool = False
    index: int = 0


@dataclass
class Trigger:
    mask: int
    edge: str = "change"  # "change", "rise", "fall"

    def matches(self, before: int, after: int) -> bool:
        changed = (before ^ after) & self.mask
        if not changed:
            return False
        if self.edge == "change":
            return True
        if self.edge == "rise":
            return bool(after & changed) and not bool(before & changed)
        if self.edge == "fall":
            return bool(before & changed) and not bool(after & changed)
        raise ValueError(f"unknown edge {self.edge!r}")


@dataclass
class Rule:
    """A temporal contract rule.

    ``mode``:
      * ``"edge"``  — an expected edge must occur within ``[win_min, win_max]``;
      * ``"hold"``  — the expected pin levels must hold for every cycle in the
        window;
      * ``"end"``   — the expected levels must hold at ``win_max``.

    ``exp_pol`` is ``"low"``, ``"high"`` (level modes) or ``"rise"``, ``"fall"``
    (edge mode).
    """

    name: str
    trigger: Trigger
    exp_mask: int
    exp_pol: str
    win_min: int
    win_max: int
    mode: str = "edge"
    qual_mask: int = 0
    qual_val: int = 0
    pre_mask: int = 0
    pre_val: int = 0
    pre_delay: int = 0
    action: str = "flag"  # "flag", "halt", "irq"
    index: int = 0
    enabled: bool = True
    chain_next: bool = False
    handoff_only: bool = False
    stage: int | None = None

    def __post_init__(self) -> None:
        if self.win_min < 0 or self.win_max < self.win_min:
            raise ValueError(f"bad window {self.win_min}..{self.win_max}")
        if self.win_max > 0xFFF:
            raise ValueError("rule window exceeds 12 bits")
        if self.mode not in ("edge", "hold", "end"):
            raise ValueError(f"bad mode {self.mode!r}")
        if self.exp_pol not in ("low", "high", "rise", "fall", "change", "stable"):
            raise ValueError(f"bad exp_pol {self.exp_pol!r}")
        if self.pre_delay > 3:
            raise ValueError("pre_delay exceeds 3 (4-cycle pin history)")


@dataclass
class MonitorFailure:
    rule: int
    name: str
    cycle: int
    kind: str
    pins: int
    expected: str
    trigger_cycle: int = -1


@dataclass
class TraceEvent:
    cycle: int
    pc: int
    pins: int
    kind: str  # "edge", "emit", "mon"
    detail: int = 0


@dataclass
class RecPacket:
    """One replay-record event.  ``step`` is the core cycle at which it occurred.

    kinds: ``in`` (payload = pc<<8 | value), ``host`` (payload = data),
    ``wait`` (payload = pc<<8 | matched), ``rx`` (payload = word), ``stop`` (payload = pc<<8 | fault).
    """

    step: int
    kind: str
    payload: int


@dataclass
class RuleState:
    armed: bool = False
    passed: bool = False
    trigger_cycle: int = -1
    trigger_pins: int = 0
    timer: int = 0
    handoff_cycle: int = -1


@dataclass
class SimResult:
    events: list[TraceEvent] = field(default_factory=list)
    failures: list[MonitorFailure] = field(default_factory=list)
    cycles: int = 0
    halted: bool = False
    fault: int = 0

    def pin_changes(self) -> list[TraceEvent]:
        return [e for e in self.events if e.kind == "edge"]

    def tx_edges(self, pin: int) -> list[tuple[int, int]]:
        """Return (cycle, level) for every change of ``pin``."""
        out = []
        for event in self.events:
            if event.kind != "edge":
                continue
            if (event.detail >> pin) & 1:
                out.append((event.cycle, (event.pins >> pin) & 1))
        return out


class Machine:
    def __init__(
        self,
        program: isa.Program | Sequence[int],
        pins: Sequence[Pin],
        rules: Sequence[Rule] = (),
        *,
        clock_hz: int = 50_000_000,
        history_depth: int = 4,
    ) -> None:
        self.program = program if isinstance(program, isa.Program) else isa.Program(list(program))
        self.pins = list(pins)
        if len(self.pins) > 8:
            raise ValueError("WS-24 has 8 pins")
        for i, pin in enumerate(self.pins):
            pin.index = i
        self.rules = list(rules)
        if len(self.rules) > isa.RULE_COUNT:
            raise ValueError(f"at most {isa.RULE_COUNT} rules")
        for i, rule in enumerate(self.rules):
            rule.index = i
        # Instruction memory, private to this machine: STW writes it.
        self.mem = list(self.program.words)
        self.clock_hz = clock_hz
        self.history_depth = max(history_depth, 1)

        self.pc = 0
        self.regs = [0] * isa.REG_COUNT
        self.z = False
        self.c = False
        self.out_shadow = 0
        self.oe = 0
        self.od = 0
        self.halted = False
        self.fault = 0
        self.cycle = 0
        self.call_stack: list[int] = []
        self.host_data = 0
        self.monitor_enabled = True
        # Host-owned lock: once set, firmware MON can neither disable the
        # monitor nor clear its sticky failures.  Only reset clears the lock.
        self.monitor_locked = False
        self.delay_left = 0
        self.ld_busy: tuple[int, int] | None = None   # second cycle of LDW/STW: (rd or -1, value)
        self.shifter = Shifters()
        self.waiting = False
        self.wait_mask = 0
        self.wait_value = 0
        self.wait_timeout = 0
        self.wait_count = 0
        self.external = 0
        for pin in self.pins:
            if pin.mode in ("in", "io"):
                self.external |= (pin.idle & 1) << pin.index
        self.pins_wire = self._compute_wire()
        # Two-flop input synchroniser; filled with the pad value during reset.
        self.ext_s1 = self.external
        self.ext_s2 = self.external
        self.pins_sync = self._compute_wire(self.ext_s2)
        self.prev_wire = self.pins_sync
        self.history: list[int] = [self.pins_sync] * self.history_depth
        self.rule_state = [RuleState() for _ in self.rules]
        self.chain_stage = 0
        self.chain_length = max(
            (r.stage + 1 for r in self.rules if r.stage is not None), default=0
        )
        self.events: list[TraceEvent] = []
        self.failures: list[MonitorFailure] = []
        # Replay record: every nondeterministic input the core consumed, in
        # the order the on-chip recorder (src/ws_rec.v) writes it.
        self.record: list[RecPacket] = []
        self._last_trace_pc = 0
        self._trace_kind = 0

    # ------------------------------------------------------------------ pins
    def _compute_wire(self, external: int | None = None) -> int:
        if external is None:
            external = self.external
        wire = 0
        for pin in self.pins:
            i = pin.index
            ext = (external >> i) & 1
            if (self.oe >> i) & 1:
                if (self.od >> i) & 1:
                    value = 0 if ((self.out_shadow >> i) & 1) == 0 else ext
                else:
                    value = (self.out_shadow >> i) & 1
            else:
                value = ext
            wire |= value << i
        return wire

    def _external_changed(self) -> None:
        self.pins_wire = self._compute_wire()
        if self.cycle == 0:
            # Before the first step the pads are held through reset, which
            # fills the synchroniser with their value.
            self.ext_s1 = self.ext_s2 = self.external
            self.pins_sync = self._compute_wire(self.ext_s2)
            self.prev_wire = self.pins_sync
            self.history = [self.pins_sync] * self.history_depth

    def set_external(self, value: int) -> None:
        self.external = value & 0xFF
        self._external_changed()

    def set_pin(self, pin: int, value: int) -> None:
        if value:
            self.external |= 1 << pin
        else:
            self.external &= ~(1 << pin)
        self._external_changed()

    # --------------------------------------------------------------- monitor
    def _level_ok(self, pins: int, mask: int, pol: str) -> bool:
        if pol == "low":
            return (pins & mask) == 0
        if pol == "high":
            return (pins & mask) == mask
        raise ValueError(f"{pol} is not a level")

    def _expected_edge(self, rule: Rule, before: int, after: int) -> bool:
        changed = (before ^ after) & rule.exp_mask
        if not changed:
            return False
        if rule.exp_pol == "change":
            return True
        if rule.exp_pol == "rise":
            return bool(after & changed)
        if rule.exp_pol == "fall":
            return bool(before & changed)
        raise ValueError(f"{rule.exp_pol} is not an edge")

    def _fail(self, rule: Rule, kind: str, expected: str, trigger_cycle: int) -> None:
        if len(self.failures) >= 64:
            return
        if rule.stage is not None:
            self.chain_stage = 0
        self.fault |= 0x4
        self.failures.append(
            MonitorFailure(
                rule=rule.index,
                name=rule.name,
                cycle=self.cycle,
                kind=kind,
                pins=self.pins_sync,
                expected=expected,
                trigger_cycle=trigger_cycle,
            )
        )
        self.events.append(
            TraceEvent(self.cycle, self.pc, self.pins_sync, "mon", rule.index)
        )
        if rule.action == "halt":
            self.halted = True

    def _pass(self, rule: Rule, state: RuleState) -> None:
        state.armed = False
        state.passed = True
        state.handoff_cycle = -1
        if rule.stage is not None:
            self.chain_stage = rule.stage + 1
            if self.chain_stage >= self.chain_length:
                self.chain_stage = 0
        if rule.chain_next and rule.index + 1 < len(self.rules):
            nxt = self.rule_state[rule.index + 1]
            nxt.armed = True
            nxt.passed = False
            nxt.trigger_cycle = self.cycle
            nxt.handoff_cycle = self.cycle
            nxt.timer = 0

    def _check_expectation(self, rule: Rule, state: RuleState, before: int, after: int) -> None:
        delta = self.cycle - state.trigger_cycle
        state.timer = delta
        if rule.mode == "edge":
            if self._expected_edge(rule, before, after):
                if rule.win_min <= delta <= rule.win_max:
                    self._pass(rule, state)
                else:
                    self._fail(
                        rule,
                        "early",
                        f"{rule.exp_pol} within {rule.win_min}..{rule.win_max}",
                        state.trigger_cycle,
                    )
                    state.armed = False
                    state.handoff_cycle = -1
            elif delta > rule.win_max:
                self._fail(
                    rule,
                    "timeout",
                    f"{rule.exp_pol} within {rule.win_min}..{rule.win_max}",
                    state.trigger_cycle,
                )
                state.armed = False
                state.handoff_cycle = -1
        elif rule.mode == "hold":
            if rule.exp_pol == "stable":
                if (after & rule.exp_mask) != (state.trigger_pins & rule.exp_mask):
                    self._fail(
                        rule,
                        "changed",
                        f"stable on 0x{rule.exp_mask:02x}",
                        state.trigger_cycle,
                    )
                    state.armed = False
                    state.handoff_cycle = -1
                elif delta >= rule.win_max and state.armed:
                    self._pass(rule, state)
                return
            if rule.win_min <= delta <= rule.win_max:
                if not self._level_ok(after, rule.exp_mask, rule.exp_pol):
                    self._fail(
                        rule,
                        "level",
                        f"{rule.exp_pol} on 0x{rule.exp_mask:02x}",
                        state.trigger_cycle,
                    )
                    state.armed = False
                    state.handoff_cycle = -1
            if delta >= rule.win_max and state.armed:
                self._pass(rule, state)
        else:  # end
            if delta >= rule.win_max:
                if not self._level_ok(after, rule.exp_mask, rule.exp_pol):
                    self._fail(
                        rule,
                        "end",
                        f"{rule.exp_pol} on 0x{rule.exp_mask:02x}",
                        state.trigger_cycle,
                    )
                else:
                    state.passed = True
                state.armed = False
                state.handoff_cycle = -1

    def _monitor_step(self, before: int, after: int) -> None:
        if not self.monitor_enabled:
            return
        for rule, state in zip(self.rules, self.rule_state):
            if not rule.enabled:
                continue
            if rule.stage is not None and self.chain_stage != rule.stage:
                continue
            if state.armed and state.handoff_cycle == self.cycle:
                # The previous rule handed off on this edge.  Do not let the
                # same edge satisfy this rule's expectation.
                continue
            triggered = rule.trigger.matches(before, after)
            if triggered and not rule.handoff_only:
                qual_ok = (after & rule.qual_mask) == (rule.qual_val & rule.qual_mask)
                pre_ok = True
                if rule.pre_mask:
                    idx = len(self.history) - 1 - rule.pre_delay
                    old = self.history[max(0, idx)]
                    pre_ok = (old & rule.pre_mask) == (rule.pre_val & rule.pre_mask)
                if not qual_ok:
                    self._fail(
                        rule,
                        "qual",
                        f"mask=0x{rule.qual_mask:02x} val=0x{rule.qual_val:02x}",
                        self.cycle,
                    )
                    continue
                if not pre_ok:
                    self._fail(
                        rule,
                        "pre",
                        f"mask=0x{rule.pre_mask:02x} val=0x{rule.pre_val:02x}",
                        self.cycle,
                    )
                    continue
                # A periodic rule can use its own retrigger as the expected
                # edge; check the elapsed interval, then restart the window.
                if state.armed and rule.mode == "edge" and self._expected_edge(rule, before, after):
                    delta = self.cycle - state.trigger_cycle
                    if rule.win_min <= delta <= rule.win_max:
                        state.passed = True
                state.armed = True
                state.passed = False
                state.trigger_cycle = self.cycle
                state.trigger_pins = after
                state.handoff_cycle = -1
                state.timer = 0
                continue

            if not state.armed:
                continue
            self._check_expectation(rule, state, before, after)

    # ------------------------------------------------------------------- CPU
    def _flags_sub(self, a: int, b: int) -> int:
        result = (a - b) & 0xFFFF
        self.z = result == 0
        self.c = a < b
        return result

    def _flags_add(self, a: int, b: int) -> int:
        full = a + b
        result = full & 0xFFFF
        self.z = result == 0
        self.c = full > 0xFFFF
        return result

    def _read_pin(self, pin: int) -> int:
        return (self.pins_sync >> pin) & 1

    def _execute(self) -> None:
        if self.pc >= len(self.mem):
            self.fault |= 0x8
            self.halted = True
            return
        word = self.mem[self.pc]
        op, rd, rs, imm = isa.decode(word)
        next_pc = (self.pc + 1) & 0xFF
        a = self.regs[rd]
        b = self.regs[rs]

        if op == isa.NOP:
            pass
        elif op == isa.LI:
            self.regs[rd] = imm & 0xFFFF
        elif op == isa.MOV:
            self.regs[rd] = b
        elif op == isa.ADD:
            self.regs[rd] = self._flags_add(a, b)
        elif op == isa.SUB:
            self.regs[rd] = self._flags_sub(a, b)
        elif op == isa.AND:
            self.regs[rd] = a & b
            self.z = self.regs[rd] == 0
        elif op == isa.OR:
            self.regs[rd] = a | b
            self.z = self.regs[rd] == 0
        elif op == isa.XOR:
            self.regs[rd] = a ^ b
            self.z = self.regs[rd] == 0
        elif op == isa.SHL:
            self.regs[rd] = (a << (imm & 0xF)) & 0xFFFF
            self.z = self.regs[rd] == 0
        elif op == isa.SHR:
            self.regs[rd] = (a >> (imm & 0xF)) & 0xFFFF
            self.z = self.regs[rd] == 0
        elif op == isa.ADDI:
            # The immediate is sign-extended to 16 bits and added unsigned, so
            # C is the carry out of bit 15 (as in the RTL).  ADDI r, -1 sets C
            # unless r was 0.
            self.regs[rd] = self._flags_add(a, isa.signed12(imm) & 0xFFFF)
        elif op == isa.ANDI:
            self.regs[rd] = a & imm
            self.z = self.regs[rd] == 0
        elif op == isa.ORI:
            self.regs[rd] = a | imm
            self.z = self.regs[rd] == 0
        elif op == isa.CMP:
            self._flags_sub(a, b)
        elif op == isa.JMP:
            next_pc = imm & 0xFF
        elif op == isa.JZ:
            if self.z:
                next_pc = imm & 0xFF
        elif op == isa.JNZ:
            if not self.z:
                next_pc = imm & 0xFF
        elif op == isa.JC:
            if self.c:
                next_pc = imm & 0xFF
        elif op == isa.CALL:
            if len(self.call_stack) >= 8:
                self.fault |= 0x2
                self.halted = True
                return
            self.call_stack.append(next_pc)
            next_pc = imm & 0xFF
        elif op == isa.RET:
            if not self.call_stack:
                self.fault |= 0x2
                self.halted = True
                return
            next_pc = self.call_stack.pop()
        elif op == isa.SETP:
            self.out_shadow = imm & 0xFF
        elif op == isa.SETM:
            self.oe = imm & 0xFF
        elif op == isa.SETOD:
            self.od = imm & 0xFF
        elif op == isa.SET1:
            self.out_shadow |= imm & 0xFF
        elif op == isa.CLR1:
            self.out_shadow &= ~(imm & 0xFF) & 0xFF
        elif op == isa.TOG1:
            self.out_shadow ^= imm & 0xFF
        elif op == isa.IN:
            value = self._read_in() & 0xFF
            self.regs[rd] = value
            self._rec("in", (self.pc << 8) | value)
        elif op == isa.DLYI:
            n = imm & 0xFFF
            self.delay_left = max(1, n) - 1
        elif op == isa.DLYR:
            n = self.regs[rd] & 0xFFFF
            self.delay_left = max(1, n) - 1
        elif op == isa.TIME:
            self.regs[rd] = self.cycle & 0xFFFF
        elif op == isa.WAITP:
            self.wait_mask = a & 0xFF
            self.wait_value = b & 0xFF
            self.wait_timeout = imm & 0xFFF
            self.wait_count = 0
            if self._wait_initial():
                self._rec("wait", (self.pc << 8) | 1)
            else:
                self.waiting = True
                next_pc = self.pc  # hold
        elif op == isa.EMIT:
            self.events.append(
                TraceEvent(self.cycle + 1, self.pc, self.pins_wire, "emit", imm & 0xFF)
            )
        elif op == isa.MON:
            if imm & 1:
                self.monitor_enabled = True
            if imm & 2 and not self.monitor_locked:
                self.failures.clear()
                for st in self.rule_state:
                    st.armed = False
            if not (imm & 1) and not self.monitor_locked:
                self.monitor_enabled = False
        elif op == isa.HOST:
            value = self._read_host() & 0xFFFF
            self.regs[rd] = value
            self._rec("host", value)
        elif op == isa.HALT:
            self.halted = True
        elif op == isa.GETP:
            self.regs[rd] = self.out_shadow
        elif op == isa.TCFG:
            sh = self.shifter
            sh.tx_period = a or 0x10000
            sh.tx_pin, sh.tx_diff, sh.tx_msb = imm & 7, bool(imm & 8), bool(imm & 16)
        elif op == isa.TX:
            sh, bits = self.shifter, imm & 0x1F
            if (not self.tx_was_idle) if bits == 0 else sh.was_full[0]:
                next_pc = self.pc                    # not yet: try again
            elif bits:
                sh.tx_hold = (a, bits)
        elif op == isa.RCFG:
            sh = self.shifter
            sh.rx_period = a
            sh.rx_pin, sh.rx_msb, sh.rx_bits = imm & 7, bool(imm & 16), (imm >> 5 & 15) + 1
            sh.rx_left, sh.rx_cnt, sh.rx_word, sh.rx_full = sh.rx_bits - 1, 0, 0, False
        elif op == isa.RX:
            sh = self.shifter
            if sh.was_full[1]:
                value = self._read_rx()
                self.regs[rd] = value
                self._rec("rx", value)
                sh.rx_taken = True
            elif not sh.rx_period:
                self.fault |= 0x8                    # it would wait forever
                self.halted = True
                return
            else:
                next_pc = self.pc
        elif op in (isa.LDW, isa.STW):
            # First cycle: the memory access.  Second: LDW writes its register.
            addr = (b + imm) & (isa.IMEM_WORDS - 1)
            if addr >= len(self.mem):
                raise UnloadedMemory(
                    f"cycle {self.cycle} pc {self.pc}: {isa.OP_NAMES[op]} at address {addr}, "
                    f"past the {len(self.mem)} loaded words (reserve room with .space)")
            if op == isa.LDW:
                self.ld_busy = (rd, self.mem[addr] & 0xFFFF)
            else:
                self.mem[addr] = a & 0xFFFF
                self.ld_busy = (-1, 0)
        else:
            self.fault |= 0x8
            self.halted = True
            return
        self.pc = next_pc & 0xFF

    # ---------------------------------------------------------- input hooks
    # Every value the core reads from outside the chip passes through one of
    # these.  The replay machine (wirespec/replay.py) overrides them to feed
    # recorded values instead of pins.
    def _read_in(self) -> int:
        return self.pins_sync

    def _read_host(self) -> int:
        return self.host_data

    def _read_rx(self) -> int:
        return self.shifter.rx_seen

    def _wait_initial(self) -> bool:
        return (self.pins_sync & self.wait_mask) == (self.wait_value & self.wait_mask)

    def _wait_poll(self) -> str | None:
        if (self.pins_sync & self.wait_mask) == (self.wait_value & self.wait_mask):
            return "match"
        if self.wait_timeout and self.wait_count >= self.wait_timeout:
            return "timeout"
        return None

    def _rec(self, kind: str, payload: int) -> None:
        self.record.append(RecPacket(self.cycle, kind, payload & 0xFFFF))

    # ------------------------------------------------------------------ step
    def step(self) -> None:
        if self.halted:
            self.cycle += 1
            return
        observed = self.pins_sync
        self._monitor_step(self.prev_wire, observed)
        self.prev_wire = observed
        self.history.append(observed)
        if len(self.history) > self.history_depth:
            self.history.pop(0)

        self.tx_was_idle = self.shifter.tx_idle
        drive, value, rx_done = self.shifter.begin(self.pins_sync)
        if self.ld_busy is not None:
            rd, value_ld = self.ld_busy
            self.ld_busy = None
            if rd >= 0:
                self.regs[rd] = value_ld
        elif self.delay_left > 0:
            self.delay_left -= 1
        elif self.waiting:
            self.wait_count += 1
            outcome = self._wait_poll()
            if outcome == "match":
                # Matches the RTL: the WAITP retires on the matching cycle.
                self.waiting = False
                self._rec("wait", (self.pc << 8) | 1)
                self.pc = (self.pc + 1) & 0xFF
            elif outcome == "timeout":
                self.waiting = False
                self.fault |= 0x1
                self._rec("wait", (self.pc << 8) | 0)
                self.pc = (self.pc + 1) & 0xFF
        else:
            self._execute()

        sh = self.shifter
        if sh.rx_taken and not rx_done:
            sh.rx_full = False
        elif rx_done and sh.was_full[1] and not sh.rx_taken:
            self.fault |= 0x10                       # RX overrun: a word was lost
        self.out_shadow = self.out_shadow & ~drive | value    # the shifter wins

        self.cycle += 1
        # Synchroniser shift at the end of this step: s1 takes the pad value
        # present during the step, s2 takes s1.
        self.ext_s2, self.ext_s1 = self.ext_s1, self.external
        old_wire = self.pins_wire
        self.pins_wire = self._compute_wire()
        self.pins_sync = self._compute_wire(self.ext_s2)
        if self.pins_wire != old_wire:
            changed = self.pins_wire ^ old_wire
            self.events.append(
                TraceEvent(self.cycle, self.pc, self.pins_wire, "edge", changed)
            )

    def run(
        self,
        max_cycles: int = 100_000,
        *,
        external: int | None = None,
        on_cycle: Callable[["Machine"], None] | None = None,
        stop_when: Callable[["Machine"], bool] | None = None,
    ) -> SimResult:
        if external is not None:
            self.set_external(external)
        for _ in range(max_cycles):
            if on_cycle is not None:
                on_cycle(self)
            if stop_when is not None and stop_when(self):
                break
            if self.halted:
                break
            self.step()
        return SimResult(
            events=self.events,
            failures=self.failures,
            cycles=self.cycle,
            halted=self.halted,
            fault=self.fault,
        )
