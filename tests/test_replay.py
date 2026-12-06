"""Replay record: codec, model-level exactness, and fault detection.

These run without a simulator.  The RTL leg (the record read back from the
chip over SPI, replayed against the RTL's own per-cycle state) is in
tests/test_cosim.py.
"""

from __future__ import annotations

import random
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from cosim_replay import PROGRAMS  # noqa: E402
from wirespec import isa, replay  # noqa: E402
from wirespec.model import Machine, Pin, RecPacket  # noqa: E402


def _run_model(name: str, seed: int, max_cycles: int = 60_000):
    """Run a program on the model with random black-box inputs."""
    rng = random.Random(seed)
    program = isa.assemble(PROGRAMS[name])
    m = Machine(program, [Pin(f"p{i}", "in") for i in range(8)], [])
    states = []
    period = rng.randint(5, 60)
    for cycle in range(max_cycles):
        if m.halted:
            break
        if cycle % period == 0:
            m.set_external(rng.randrange(256) & 0x0E)
            m.host_data = rng.randrange(1 << 16)
        m.step()
        states.append(replay.snapshot(m).as_tuple())
    return program, m, states


def test_codec_roundtrip_inserts_time_packets():
    pkts = [RecPacket(0, "in", 0x0301), RecPacket(9000, "host", 0xBEEF),
            RecPacket(30000, "wait", 0x0701), RecPacket(30001, "stop", 0x0800)]
    words = replay.encode(pkts)
    kinds = [(w >> 29) & 7 for w in words]
    assert kinds.count(replay.KIND_TIME) == 1 + 2  # 9000 > 8191; 21000 > 2*8191
    assert replay.decode(words) == pkts


@pytest.mark.parametrize("name", ["inputs", "waits", "overflow"])
@pytest.mark.parametrize("seed", range(8))
def test_replay_rebuilds_every_model_cycle(name, seed):
    program, m, states = _run_model(name, seed)
    record = replay.decode(replay.encode(replay.model_record(m)))
    res = replay.replay(program, record)
    assert res.stopped
    assert [s.as_tuple() for s in res.states] == states


def test_waits_program_exercises_every_wait_outcome():
    outcomes = set()
    for seed in range(8):
        _, m, _ = _run_model("waits", seed)
        for pkt in m.record:
            if pkt.kind == "wait":
                outcomes.add(pkt.payload & 1)
    assert outcomes == {0, 1}


def _mutants(words):
    """Single-fault corruptions of a record, as a faulty recorder might make."""
    for i, w in enumerate(words):
        kind = (w >> 29) & 7
        if kind == replay.KIND_STOP:
            continue
        for bit in (0, 3, 16, 17, 24):  # payload bits and dt bits
            yield f"flip bit {bit} of packet {i}", words[:i] + [w ^ (1 << bit)] + words[i + 1:]
        yield f"drop packet {i}", words[:i] + words[i + 1:]


@pytest.mark.parametrize("name,seed", [("inputs", 3), ("waits", 1), ("overflow", 2)])
def test_every_single_fault_in_the_record_is_detected(name, seed):
    """Flip payload and dt bits, or drop packets: replay must notice every one,
    either as a divergence or as rebuilt state that differs from the run."""
    program, m, states = _run_model(name, seed)
    words = replay.encode(replay.model_record(m))
    escaped = []
    total = 0
    for label, bad in _mutants(words):
        total += 1
        try:
            res = replay.replay(program, replay.decode(bad))
        except (replay.Divergence, ValueError):
            continue
        if [s.as_tuple() for s in res.states] == states:
            escaped.append(label)
    assert total > 100
    assert escaped == []


def test_monitor_lock_blocks_firmware_disable_and_clear():
    program = isa.assemble(["mon 0", "mon 2", "halt"])
    m = Machine(program, [Pin("p0", "in")], [])
    m.monitor_locked = True
    m.failures.append(object())  # a sticky failure recorded earlier
    m.run(10)
    assert m.monitor_enabled
    assert m.failures

    m = Machine(program, [Pin("p0", "in")], [])
    m.run(10)
    assert not m.monitor_enabled
