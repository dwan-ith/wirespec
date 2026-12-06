"""Tests for the independent protocol decoders.

The decoders see only pin waveforms (transition lists), never the compiler's
intent, the ISA, or the monitor state.  These tests run compiled firmware in the
reference model, hand the resulting wire trace to a decoder, and require the
decoder to recover what the protocol says was transmitted.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from wirespec import compiler
from wirespec.decoders import Waveform, decode_i2c, decode_spi, decode_uart
from wirespec.model import Machine

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples"


def idle_external(comp) -> int:
    ext = 0
    for pin in comp.pins:
        if pin.mode in ("in", "io"):
            ext |= (pin.idle & 1) << pin.index
    return ext


def run_example(name: str, max_cycles: int = 20000):
    comp = compiler.compile_file(str(EXAMPLES / name))
    machine = Machine(comp.program, list(comp.pins), list(comp.rules))
    result = machine.run(max_cycles, external=idle_external(comp))
    return comp, result


def pin_index(comp, name: str) -> int:
    for pin in comp.pins:
        if pin.name == name:
            return pin.index
    raise KeyError(name)


def wave(comp, result, name: str, idle: int) -> Waveform:
    return Waveform.from_result(result, pin_index(comp, name), idle)


def test_uart_tx_decodes_byte():
    comp, result = run_example("uart_tx.ws")
    bit = int(comp.device.params["BIT"])
    data = int(comp.device.params["DATA"])
    assert result.failures == []

    frames = decode_uart(wave(comp, result, "tx", 1), bit)
    assert frames, "no UART frame decoded"
    assert frames[0].byte == data
    assert frames[0].stop_ok


def test_uart_decoder_rejects_bad_stop_bit():
    # Synthetic 8N1 frame with a low stop bit must decode as a framing error.
    bit = 10
    edges = [(0, 0)]  # start bit
    payload = 0b1010_0101
    for k in range(8):
        edges.append((bit * (1 + k), (payload >> k) & 1))
    edges.append((bit * 9, 0))  # stop bit stays low
    frames = decode_uart(Waveform(edges, initial=1), bit)
    assert len(frames) == 1
    assert frames[0].byte == payload
    assert not frames[0].stop_ok


def test_spi_mode0_decodes_byte():
    comp, result = run_example("spi_mode0.ws")
    data = int(comp.device.params["DATA"])
    assert result.failures == []

    transfers = decode_spi(
        wave(comp, result, "sclk", 0),
        wave(comp, result, "mosi", 0),
        wave(comp, result, "cs_n", 1),
        bits_per_word=8,
    )
    words = [w for t in transfers for w in t.words]
    assert data in words, f"0x{data:02x} not in decoded words {words}"


def test_i2c_start_stop_decodes_conditions():
    comp, result = run_example("i2c_start_stop.ws")
    assert result.failures == []

    items = decode_i2c(wave(comp, result, "sda", 1), wave(comp, result, "scl", 1))
    kinds = [item.kind for item in items]
    assert kinds == ["start", "stop"], kinds


def test_i2c_decoder_reports_bytes_and_ack():
    # START, then 0xA5 with a low ACK, then STOP, all 10 cycles per bit.
    per = 10
    sda = [(0, 0)]  # START: SDA falls while SCL high
    scl = []
    value = 0xA5
    t = per
    for k in range(8):
        scl.append((t, 0))
        sda.append((t + 1, (value >> (7 - k)) & 1))
        scl.append((t + per // 2, 1))
        t += per
    scl.append((t, 0))
    sda.append((t + 1, 0))  # ACK low
    scl.append((t + per // 2, 1))
    t += per
    sda.append((t + 1, 1))  # STOP: SDA rises while SCL is still high
    scl.append((t + per // 2, 0))

    items = decode_i2c(Waveform(sda, initial=1), Waveform(scl, initial=1))
    kinds = [i.kind for i in items]
    assert kinds == ["start", "byte", "stop"], kinds
    assert items[1].value == value
    assert items[1].ack == 0
