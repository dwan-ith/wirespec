"""Trace to contract: infer an executable contract from observed wire traffic.

This is the inverse of the compiler.  Given a capture (a list of ``(cycle,
pins)`` points, one per pin change) it

1. builds the per-pin edge sequences,
2. mines the interval between consecutive edges on a pin,
3. emits a chained interval rule per edge pair, and
4. rebuilds a frame from the capture so the same source can be lowered to
   firmware again.

The result is a :class:`~wirespec.compiler.Compilation` whose monitor can be run
against *any* firmware, including a hand-written or buggy one.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

from . import compiler, lang
from .model import Rule, SimResult, Trigger


@dataclass
class Trace:
    pins: list[str]
    points: list[tuple[int, int]]  # (cycle, wire value)

    @property
    def start(self) -> int:
        return self.points[0][0] if self.points else 0


def trace_from_result(result: SimResult, pins: Sequence[str]) -> Trace:
    points = [(event.cycle, event.pins) for event in result.events if event.kind == "edge"]
    return Trace(pins=list(pins), points=points)


def infer_rules(
    trace: Trace,
    *,
    tolerance: int = 1,
    max_rules: int = 8,
) -> list[Rule]:
    """Infer a chain of interval rules, one per visible edge pair per pin."""
    pin_index = {name: i for i, name in enumerate(trace.pins)}
    edges: dict[str, list[tuple[int, str]]] = {name: [] for name in trace.pins}
    current = trace.points[0][1] if trace.points else 0
    for cycle, wire in trace.points:
        for name in trace.pins:
            bit = 1 << pin_index[name]
            before = (current >> pin_index[name]) & 1
            after = (wire >> pin_index[name]) & 1
            if before != after:
                edges[name].append((cycle, "rise" if after else "fall"))
        current = wire

    ordered: list[Rule] = []
    for name in trace.pins:
        seq = edges[name]
        prev_cycle = seq[0][0] if seq else 0
        prev_edge = seq[0][1] if seq else None
        for cycle, edge in seq[1:]:
            delta = cycle - prev_cycle
            mask = 1 << pin_index[name]
            ordered.append(
                Rule(
                    name=f"infer_{name}_{len(ordered)}",
                    trigger=Trigger(mask, prev_edge or "change"),
                    exp_mask=mask,
                    exp_pol=edge,
                    win_min=max(0, delta - tolerance),
                    win_max=delta + tolerance,
                    mode="edge",
                )
            )
            prev_cycle = cycle
            prev_edge = edge
    ordered = ordered[:max_rules]
    for i, rule in enumerate(ordered):
        rule.index = i
        rule.stage = i
        rule.handoff_only = i > 0
        rule.chain_next = i < len(ordered) - 1
    return ordered


def device_from_trace(trace: Trace, name: str = "inferred") -> lang.Device:
    """Rebuild a frame device from a capture.

    The first point establishes the idle level of every pin; the remaining
    points become frame events at their relative cycles.
    """
    if not trace.points:
        raise ValueError("empty trace")
    first_cycle, first_wire = trace.points[0]
    pin_decls = []
    for i, pin_name in enumerate(trace.pins):
        idle = (first_wire >> i) & 1
        pin_decls.append(lang.PinDecl(name=pin_name, mode="out", idle=idle))
    events: list[lang.FrameEvent] = []
    for cycle, wire in trace.points[1:]:
        for i, pin_name in enumerate(trace.pins):
            value = (wire >> i) & 1
            events.append(
                lang.FrameEvent(pin=pin_name, value=str(value), time=str(cycle - first_cycle))
            )
    # Collapse to changes only.
    collapsed: list[lang.FrameEvent] = []
    prev = {pin.name: pin.idle for pin in pin_decls}
    for event in sorted(events, key=lambda e: (int(e.time), e.pin)):
        value = int(event.value)
        if value != prev[event.pin]:
            collapsed.append(event)
            prev[event.pin] = value
    return lang.Device(name=name, pins=pin_decls, frame=collapsed)


def infer_from_trace(
    trace: Trace,
    *,
    name: str = "inferred",
    tolerance: int = 1,
) -> compiler.Compilation:
    device = device_from_trace(trace, name=name)
    compilation = compiler.compile_device(device, tolerance=tolerance)
    inferred = infer_rules(trace, tolerance=tolerance)
    if inferred:
        compilation.rules = inferred
    return compilation
