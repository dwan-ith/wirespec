"""examples/asm on the reference model, against devices in tools/bench.py and
the independent decoders."""

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from bench import Bench, I2cTarget, SpiTarget, UartSender, example  # noqa: E402
from wirespec import isa  # noqa: E402
from wirespec.decoders import decode_i2c, decode_spi, decode_uart  # noqa: E402

RATES = [9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600]


@pytest.mark.parametrize("baud", RATES)
@pytest.mark.parametrize("error", [-0.02, 0, 0.02])
def test_uart_echo_full_duplex(baud, error):
    """Back to back bytes from a sender 2% off, echoed while the next arrive."""
    data = b"\x00\xffU" if baud < 57600 else b"\x00\xffWireSpec\x55\xaa"
    bit = round(50e6 / baud)
    # A sender that is faster than us must leave a gap, or no echo can keep up.
    bench = Bench(example("uart_echo", BIT=bit),
                  [UartSender(0, 50e6 / baud / (1 + error), data, gap=0.5 if error > 0 else 0)])
    bench.run(int(1000 + (len(data) + 2.5) * 10.6 * bit))
    frames = decode_uart(bench.wave(1), bit)
    assert bytes(f.byte for f in frames) == data and all(f.stop_ok for f in frames)
    assert not bench.m.fault


@pytest.mark.parametrize("mode", range(4))
@pytest.mark.parametrize("half", [1, 10, 200])
def test_spi_controller_modes(mode, half):
    reply = bytes([0x00, 0xEF, 0x40, 0x19])
    target = SpiTarget(mode, reply)
    bench = Bench(example("spi_controller", MODE=mode, HALF=half), [target])
    bench.run(60_000)
    assert bench.m.halted and not bench.m.fault
    got = bench.program.words.index(0xFE) + 1
    assert bytes(bench.m.mem[got:got + 4]) == reply
    assert target.bytes() == b"\x9f\xa5\x01\xfe"
    [xfer] = decode_spi(bench.wave(0), bench.wave(1), bench.wave(3), cpol=mode >> 1, cpha=mode & 1)
    assert bytes(xfer.words) == b"\x9f\xa5\x01\xfe"
    assert len(bench.wave(0).transitions()) in (64, 65)      # 32 clocks; CPOL may set the idle level first


# UM10204, table 10: SCL rate, minimum low and high, data setup, in ns
I2C = {400: (71, 41, 1300, 600, 100), 100: (262, 225, 4700, 4000, 250)}


@pytest.mark.parametrize("khz", I2C)
@pytest.mark.parametrize("stretch", [0, 3000])
def test_i2c_read(khz, stretch):
    low, high, min_low, min_high, setup = I2C[khz]
    target = I2cTarget(0x48, {5: 0x1A, 6: 0xC3}, stretch=stretch)
    bench = Bench(example("i2c_read", LOW=low, HIGH=high), [target])
    bench.run(120_000)
    assert bench.m.halted and not bench.m.fault
    assert [w & 0xFFFF for w in bench.m.mem[len(bench.program.words) - 3:len(bench.program.words)]] == [0x1A, 0xC3, 0]
    items = decode_i2c(bench.wave(1), bench.wave(0))
    assert [(i.kind, i.value, i.ack) for i in items if i.kind == "byte"] == [
        ("byte", 0x90, 0), ("byte", 5, 0), ("byte", 0x91, 0), ("byte", 0x1A, 0), ("byte", 0xC3, 1)]
    assert [i.kind for i in items if i.kind != "byte"] == ["start", "start", "stop"]
    scl, sda = bench.wave(0).transitions(), bench.wave(1).transitions()
    widths = {v: [b - a for (a, x), (b, _) in zip(scl, scl[1:]) if x == v] for v in (0, 1)}
    assert min(widths[0]) * 20 >= min_low and min(widths[1]) * 20 >= min_high
    rises = [t for t, v in scl if v]
    fastest = min(b - a for a, b in zip(rises, rises[1:]))
    assert 0.9 * khz < 50e3 / fastest <= khz
    for t in rises:
        last = max((s for s, _ in sda if s <= t), default=0)
        assert (t - last) * 20 >= setup


def test_i2c_no_device():
    bench = Bench(example("i2c_read"), [I2cTarget(0x23, {})])
    bench.run(60_000)
    assert bench.m.halted and bench.m.mem[len(bench.program.words) - 1] == 1


def test_equ():
    assert isa.assemble(".equ N 5\nli r1, N").words == isa.assemble("li r1, 5").words
    assert isa.assemble(".equ N 5\nli r1, N", defines={"N": 7}).words == isa.assemble("li r1, 7").words
    for bad, defs in ((".equ N 5\n.equ N 6", None), ("nop", {"N": 1}), (".equ 5 N", None)):
        with pytest.raises(isa.AsmError):
            isa.assemble(bad, defines=defs)


def three(cycles=150_000):
    """Register numbers go in over UART; readings come out."""
    regs = {i: (i * 73 + 11) & 0xFF for i in range(256)}
    picks = b"\x05\xf0\x37\x80\xff\x01"
    sender = UartSender(2, 50e6 / 115200 * 1.01, picks, start=9_000, gap=40)
    bench = Bench(example("three_at_once"), [I2cTarget(0x48, regs), sender])
    bench.run(cycles)
    return bench, regs, picks


def test_three_protocols_at_once():
    bench, regs, picks = three()
    assert not bench.m.fault and not bench.m.halted
    out = decode_uart(bench.wave(3), 434)
    assert all(f.stop_ok for f in out)
    # every reading is of the register asked for last
    seen = [f.byte for f in out]
    order = [seen[0]] + [b for a, b in zip(seen, seen[1:]) if a != b]
    assert order == [regs[0]] + [regs[p] for p in picks]
    items = decode_i2c(bench.wave(1), bench.wave(0))
    asked = [b.value for a, b in zip(items, items[1:]) if a.kind == "byte" and a.value == 0x90 and b.kind == "byte"]
    assert set(asked) == {0} | set(picks)
    # and the three really overlap: SCL moves while both UART lines are busy
    clocks = [t for t, v in bench.wave(0).transitions() if v]
    sending = [(f.start, f.start + 4340) for f in out]
    hearing = [(f.start, f.start + 4383) for f in decode_uart(bench.wave(2), 438)]
    assert len(hearing) == len(picks)
    both = [t for t in clocks if any(a <= t < b for a, b in sending) and any(a <= t < b for a, b in hearing)]
    assert len(both) > 30
    # the UARTs never disturb SCL: every period is 2.5 us, but for the repeated START
    gaps = [b - a for a, b in zip(clocks, clocks[1:])]
    assert min(gaps) == 125 and {g for g in gaps if g < 300} <= {125, 126, 127, 197}
