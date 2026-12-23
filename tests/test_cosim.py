"""RTL co-simulation tests.

These are gated on environment variable WIRESPEC_RTL=1 and on the presence of
WSL + Icarus Verilog, because they shell out to a separate simulator.  The
Python model is the oracle; the RTL must agree cycle for cycle.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(0, str(ROOT / "tools"))
import sim  # noqa: E402
from wirespec import isa  # noqa: E402

pytestmark = pytest.mark.skipif(
    os.environ.get("WIRESPEC_RTL") != "1" or not sim.available(),
    reason="set WIRESPEC_RTL=1 with Icarus Verilog installed to run RTL co-sim",
)

CASES = [
    ("tools/cosim_core.py", "examples/uart_tx.ws"),
    ("tools/cosim_core.py", "examples/spi_mode0.ws"),
    ("tools/cosim_core.py", "examples/i2c_start_stop.ws"),
    ("tools/cosim_soc.py", "examples/i2c_start_stop.ws"),
    ("tools/cosim_soc.py", "examples/spi_mode0.ws"),
    ("tools/cosim_soc.py", "examples/i2c_glitch.ws"),
]


@pytest.mark.parametrize("tool,example", CASES)
def test_rtl_matches_model(tool, example):
    proc = subprocess.run(
        [sys.executable, tool, example],
        cwd=ROOT, capture_output=True, text=True,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr


TOP_CASES = [
    "examples/uart_tx.ws",
    "examples/spi_mode0.ws",
    "examples/i2c_start_stop.ws",
    "examples/i2c_glitch.ws",
]


@pytest.mark.parametrize("example", TOP_CASES)
def test_top_host_spi(example):
    proc = subprocess.run(
        [sys.executable, "tools/cosim_top.py", example],
        cwd=ROOT, capture_output=True, text=True,
    )
    assert proc.returncode == 0, proc.stdout + proc.stderr


# --------------------------------------------------------------- replay
# The chip records every value its core reads from outside; the host reads the
# record back over SPI and wirespec.replay rebuilds every cycle.  These tests
# compare the rebuilt state with the RTL's real state on every cycle, under
# random pin stimulus and mailbox writes the replay never sees.
sys.path.insert(0, str(ROOT / "tools"))


@pytest.mark.parametrize("seed", [1, 5])
@pytest.mark.parametrize("name", ["inputs", "waits", "idle", "long_delays", "overflow"])
def test_replay_is_exact_against_rtl(name, seed):
    import cosim_replay

    if name in ("idle", "long_delays") and seed != 1:
        pytest.skip("long run; one seed is enough")
    out = cosim_replay.run_case(name, seed)
    assert out.ok, (out.divergence, out.mismatches)
    if name == "overflow":
        assert out.truncated and out.rtl_info["full"]
    else:
        assert out.stopped and out.cycles == len(out.rtl_states)


def test_corrupted_rtl_record_is_detected():
    import cosim_replay
    from wirespec import replay

    def flip_first_input(words):
        for i, w in enumerate(words):
            if (w >> 29) & 7 == replay.KIND_IN:
                words[i] = w ^ 0x0002
                return words
        raise AssertionError("no IN packet")

    out = cosim_replay.run_case("inputs", 1, corrupt=flip_first_input)
    assert not out.ok


@pytest.mark.parametrize("lock", [False, True])
def test_monitor_lock_over_spi(lock):
    import cosim_replay
    from wirespec import isa

    words = isa.assemble(["mon 1", "mon 0", "mon 2", "halt"]).words
    cmds = [0x6 << 20 | 0x2, 0x1 << 20 | (len(words) << 7)] + list(words)
    cmds += [0x6 << 20 | (0x11 if lock else 0x01)] + [0x8 << 20] * 3
    resp, _ = cosim_replay.run_rtl(cmds, 1, 0, 0)
    status = resp[-1]
    assert (status >> 15) & 1, "core did not halt"
    assert ((status >> 13) & 1) == int(lock), "monitor enable after firmware MON 0"
    assert (status & 1) == int(lock), "lock status bit"


def test_uart_rx_time_travel_demo_on_rtl():
    """Buggy receiver passes at 0%, fails at -3%; fixed passes; all on the RTL."""
    proc = subprocess.run([sys.executable, "tools/demo_uart_rx.py"], cwd=ROOT,
                          capture_output=True, text=True, timeout=1800)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-2000:]
    assert "read the wrong bit" in proc.stdout


def test_onewire_time_travel_demo_on_rtl():
    """1-Wire, a protocol the chip has no hardware for: the late-sampling master
    passes against a 45 us device, fails against an 18 us one, and the fixed
    master passes; the record alone shows the sample point (25 us vs 13 us)."""
    proc = subprocess.run([sys.executable, "tools/demo_onewire.py"], cwd=ROOT,
                          capture_output=True, text=True, timeout=1800)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-2000:]
    assert "read the wrong bit" in proc.stdout
    assert "25.02 .. 25.02 us after the master's own falling edge" in proc.stdout
    assert "13.02 .. 13.02 us after the master's own falling edge" in proc.stdout


def test_i2c_target_demo_on_rtl():
    """Post-freeze firmware on the frozen RTL: an I2C target with clock
    stretching, and the stretch-release bug found by stepping back."""
    import demo_i2c as demo
    good = demo.run_rtl(False, demo.GOOD)
    bad = demo.run_rtl(False, demo.BAD)
    fixed = demo.run_rtl(True, demo.BAD)
    nack = demo.run_rtl(True, demo.BAD, addr_byte=0x91)
    for r, err in ((good, False), (bad, True), (fixed, False)):
        assert len(r["words"]) <= 64
        assert demo.address_received(r["timeline"], r["program"]) == 0xA1
        assert r["ctl"]["byte"] in (demo.GOOD, demo.BAD)
        assert (r["ctl"]["error"] is not None) is err
        assert len(demo.stretches(r["timeline"])) == 1
    assert nack["ctl"]["nack"] is not None
    rel, mv = demo.sda_moves_after_release(bad["timeline"])
    assert "set1 0x01" in bad["timeline"].instruction(rel)
    assert "set1 0x02" in bad["timeline"].instruction(mv)
    delta = bad["ctl"]["chip"][0][0] - demo.drive_changes(bad["timeline"])[0][0]
    assert bad["ctl"]["error"] - delta == mv
    assert demo.sda_moves_after_release(fixed["timeline"]) is None


def test_spi_target_demo_on_rtl():
    """Post-freeze firmware on the frozen RTL: a mode-0 SPI target, and the
    late-MISO bug found by its timing in the record."""
    import demo_spi as demo
    cases = {(False, demo.SLOW): demo.ID, (False, demo.FAST): 0xDA, (True, demo.FAST): demo.ID}
    for (fixed, half), want in cases.items():
        r = demo.run_rtl(fixed, half)
        assert len(r["words"]) <= 64
        assert r["ctl"]["rx"] == want
        assert demo.reply_byte(r["timeline"], r["program"]) == demo.ID
        bits = demo.bit_timing(r["timeline"], r["program"])
        assert (bits[0]["margin"] > 0) is (want == demo.ID)
    assert demo.run_rtl(True, demo.SLOW, demo.READ_STATUS)["ctl"]["rx"] == demo.STATUS


def test_usb_low_speed_endpoint_on_rtl():
    """Post-freeze firmware on the frozen RTL: a low-speed USB endpoint answers
    an IN token with a CRC-valid DATA0 inside the turnaround window, and the
    record rebuilds the same pad drive the testbench saw."""
    import demo_usb as demo
    for error in (-1.5, 0.0, 1.5):
        r = demo.run_rtl(error)
        got, turnaround = demo.reply(r["pads"], r["host"]["marks"])
        assert got["pid"] == "DATA0" and got["data"] == demo.REPORT
        assert 2 <= turnaround <= 6.5
        assert not r["info"]["full"]


FAULT_CASES = {"call_overflow": 0x02, "ret_underflow": 0x02, "illegal_op": 0x08,
               "rx_overrun": 0x10, "rx_off": 0x08, "shifters": 0x10}


@pytest.mark.parametrize("name", ["memory", "memory_high", "calls", "shift_fast", *FAULT_CASES])
def test_memory_calls_and_faults_replay_exactly(name):
    """LDW/STW, the full call depth, the shifters, and every core fault."""
    import cosim_replay as cr
    out = cr.run_case(name, 3)
    assert out.ok, (out.divergence, out.mismatches[:2])
    assert out.stopped
    assert out.rtl_states[-1][8] == FAULT_CASES.get(name, 0)


def test_host_reads_memory_while_the_core_runs():
    """The host and the core share the memory port.  A host read pauses the
    core; it must not corrupt what the core fetches or loads."""
    import cosim_replay as cr
    out = cr.run_case("memory", 5, peek=True)
    assert out.ok and out.stopped, (out.divergence, out.mismatches[:2])
    words = isa.assemble(cr.PROGRAMS["memory"]).words
    first = 2 + len(words) + 2
    peeks = out.resp[first:]
    assert 4 <= len(peeks) <= 24                # all in code that is not patched
    assert peeks == words[:len(peeks)]


def test_usb_mouse_enumerates_on_rtl():
    """A whole USB enumeration: the RTL's pads must match the model's edge for
    edge, and its record must replay up to where the buffer filled."""
    import demo_usb_mouse as demo
    from wirespec import replay
    bus = demo.Bus()
    assert demo.enumerate_mouse(bus)["config"] == demo.CONFIG
    rtl = demo.run_rtl(bus)
    assert rtl["pads"] == bus.pads[1:]
    assert rtl["info"]["full"] and len(rtl["words"]) == 256
    res = replay.replay(bus.program, replay.decode(rtl["words"]))
    assert res.truncated and len(res.states) > 5000


def test_live_stream_outlasts_the_buffer():
    """Streamed out while the program runs, the record has no length limit."""
    import cosim_replay as cr
    out = cr.run_case("overflow", 3, stream=True)
    assert out.ok and out.stopped, (out.divergence, out.mismatches[:2])
    assert out.packets > 256 and not out.rtl_info["full"]


@pytest.mark.parametrize("seed", [1, 3, 4, 13])
def test_random_programs_replay_exactly(seed):
    """tools/fuzz_core.py.  Seed 1 found the SHL zero flag bug, 3 is hostile,
    13 overflows the stream FIFO, after which the replay must simply end."""
    import fuzz_core
    r = fuzz_core.run(seed, 6000)
    assert r["out"].ok, (r["out"].divergence, r["out"].mismatches[:1])
    assert r["out"].cycles > (50 if seed % 3 == 0 else 2000)


def test_ethernet_answers_ping_on_rtl():
    """ARP and ping at 10 Mbit/s: the same pads as the model on every cycle,
    and a record longer than the buffer, streamed out and replayed."""
    import demo_ethernet as eth
    from wirespec import replay
    pc = eth.Station(ppm=100, jitter=5)
    eth.talk(pc)
    rtl = eth.run_rtl(pc)
    assert [p for p in rtl["pads"] if p[1]] == [p for p in pc.pads if p[1]]
    assert len(rtl["packets"]) > 256 and not rtl["info"]["full"]
    assert len(replay.replay(pc.program, replay.decode(rtl["packets"])).states) >= pc.m.cycle - 5000


def _example_benches():
    from bench import (Bench, I2cTarget, JtagChain, Ps2Keyboard, SpiTarget, SwdTarget,
                       UartSender, example)
    reply = bytes([0x00, 0xEF, 0x40, 0x19])
    for bit in (54, 434):
        yield f"uart_{bit}", Bench(example("uart_echo", BIT=bit), [UartSender(0, bit * 1.01, b"Wire\x00\xff")]), 70 * bit
    for mode in range(4):
        yield f"spi_{mode}", Bench(example("spi_controller", MODE=mode), [SpiTarget(mode, reply)]), 5000
    yield "i2c", Bench(example("i2c_read"), [I2cTarget(0x48, {5: 0x1A, 6: 0xC3}, stretch=500)]), 20_000
    yield "jtag", Bench(example("jtag_scan"), [JtagChain([0x16410041, None, 0x4BA00477])]), 20_000
    yield "swd", Bench(example("swd_id"), [SwdTarget(0x2BA01477)]), 20_000
    yield "ps2", Bench(example("ps2_host"), [Ps2Keyboard(b"\xfa\x1c\xf0\x1c")]), 300_000
    yield "three", Bench(example("three_at_once"), [
        I2cTarget(0x48, {i: i * 73 + 11 & 0xFF for i in range(256)}),
        UartSender(2, 438.4, b"\x05\xf0", start=9_000, gap=10)]), 40_000


@pytest.mark.parametrize("name", ["uart_54", "uart_434", "spi_0", "spi_1", "spi_2", "spi_3", "i2c",
                                  "jtag", "swd", "ps2", "three"])
def test_examples_on_rtl(name):
    """examples/asm: the RTL's pins equal the model's on every cycle, and the
    streamed record rebuilds the run."""
    from wirespec import replay
    [(bench, cycles)] = [(b, c) for n, b, c in _example_benches() if n == name]
    bench.run(cycles)
    assert not bench.m.fault
    rtl = bench.rtl(name)
    end = bench.m.cycle - 3
    want = [p for p in bench.pads if 3 < p[0] < end]
    assert len(want) > 20 and [p for p in rtl["pads"] if 3 < p[0] < end] == want
    assert not rtl["info"]["full"]
    rebuilt = replay.replay(bench.program, replay.decode(rtl["packets"]))
    assert len(rebuilt.states) >= bench.m.cycle * 0.8


def test_can_node_on_rtl():
    """The CAN node answering, and losing arbitration: the RTL drives TXD as
    the model did on every cycle."""
    import demo_can
    from wirespec import replay
    bench, (a, b) = demo_can.scenario()
    assert not bench.m.fault
    rtl = bench.rtl("can")
    end = bench.m.cycle - 3
    want = [p for p in bench.pads if 3 < p[0] < end]
    assert len(want) > 100 and [p for p in rtl["pads"] if 3 < p[0] < end] == want
    assert not rtl["info"]["full"]
    assert len(replay.replay(bench.program, replay.decode(rtl["packets"])).states) >= bench.m.cycle * 0.8
