# WireSpec

**A protocol emulator chip that records what it reads, so its firmware can be
debugged backwards.** Built for the Jane Street protocol emulator ASIC
competition (Tiny Tapeout IHP SG13CMOS5L, 8x4 tiles, 50 MHz, top module
`tt_um_wirespec`).

WireSpec drives eight protocol pins from a small deterministic processor
(WS-24) whose firmware is loaded over SPI. The protocol is whatever the
firmware says: UART, SPI, I2C, low-speed USB, or one the chip was never
designed for.

The core is fully deterministic: no interrupts, fixed instruction timing. So
the only things that can make one run differ from another are the values it
reads from outside. The chip **records exactly those values** (pin samples,
host mailbox reads, how each pin wait ended), each with the cycle and PC it
was taken at. From that record and the program, the host **rebuilds every
cycle the chip executed**: PC, all registers, flags and pin outputs. It is the
idea behind the `rr` debugger, in silicon.

**Start here: [docs/writeup.md](docs/writeup.md)**, a short account of what
the chip does, the evidence, the build, the limits and how AI was used. To
write a program for it, see [docs/isa.md](docs/isa.md).

**Status:** hardened and green at 8x4 tiles. Timing is met at all three
sign-off corners (57.7 MHz at the slow corner against the 50 MHz target), and
precheck and the gate-level test pass. The RTL is frozen at the tag
`hw-freeze`. The I²C, SPI and low-speed USB protocols below were written after
the freeze, as firmware only.

## See it work

[docs/onewire.md](docs/onewire.md): **1-Wire, which the chip has no hardware
for.** 45 words of firmware act as a 1-Wire master: open-drain bus reset,
presence check, Read ROM. The firmware samples each read slot 25 µs after its
own falling edge, though a device only has to hold a 0 for 15 µs. Against a
device that holds a 0 for 45 µs it works. Against one that holds it for 18 µs
it reads `ff ff ff ...`. The record alone (no logic analyser) shows the
25.02 µs sample point, even on the run that passed. A reverse step goes from
the bad bit to its `IN`, then back to the edge that opened the slot. On its
first run, the demo also caught a real RTL bug: `DLYR` was truncated to 12
bits on the chip.

[docs/protocols.md](docs/protocols.md): **I²C and SPI targets and a low-speed
USB endpoint, written after the hardware freeze.** The USB firmware, 63 words,
answers an IN token with a CRC-valid DATA0 packet inside USB's turnaround
window, on a chip with no USB hardware (one endpoint, no enumeration). An I²C target at 0x50 ACKs its address, NACKs others,
and stretches the clock while it fetches the reply. Its bug, releasing SCL
before setting SDA, puts a STOP condition in the middle of a byte, but only
when bit 7 is 1. Stepping back from the controller's bus error lands on the
instruction that released SCL. A mode-0 SPI target answers READ ID: correct
at 1 MHz, wrong at 1.79 MHz. The record gives each reply bit's setup margin
before the controller's sampling edge.

[docs/demo.md](docs/demo.md): a UART receiver with a classic bug. It passes
against an exact sender and returns garbage against a 3% slow one. A reverse
search from the first bad byte lands on the exact `IN` that read the wrong
bit, and shows that it sampled 9 cycles *before* the sender's bit began.

```sh
python tools/demo_onewire.py        # full chip RTL under Icarus; writes VCDs to build/
python tools/demo_i2c.py
python tools/demo_spi.py
python tools/demo_usb.py
python tools/demo_uart_rx.py
```

## Write your own program

```sh
python -m wirespec asm  prog.s -o prog.hex -l   # assemble, with a listing
python -m wirespec run  prog.s --pins 01        # run on the reference model
python -m wirespec cmds prog.s -o cmds.hex      # the host SPI command stream
python -m wirespec replay prog.s record.hex --inputs --vcd run.vcd
```

[docs/isa.md](docs/isa.md) has every instruction with its cycle count, the
pin model and the host protocol. [examples/asm/blink.s](examples/asm/blink.s)
is a seven-line start. On the Tiny Tapeout demo board,
[tools/rp2350/wirespec_loader.py](tools/rp2350/wirespec_loader.py) loads a
`.hex`, runs it and saves the record (written against the board SDK and
tested against a bit-level fake chip; **not yet run on a board**).

## Why trust "every cycle"

- **Exact against the gates.** Tiny Tapeout's gate-level test now includes a
  replay check: the record read back from the hardened netlist rebuilds the
  run, and the rebuilt output pin must match the netlist's, change for change.
- **Exact against the RTL.** The record read back over SPI rebuilds the RTL's
  full state on *every* cycle. This holds under random pin stimulus and
  mailbox writes the replay never sees, across all `WAITP` outcomes, runs of
  more than 8,191 cycles, long `DLYR` delays, and a full buffer.
- **Corruption is caught.** Each of 564 single-fault corruptions of a record
  (bit flips, dropped packets) is detected.
- **It already found real bugs.** Replay compares full state where the older
  co-simulation compared only pins. It found three mismatches between the RTL
  and the reference model that the older co-simulation missed: `ADDI` carry,
  the `WAITP` retire cycle, and a `DLYR` the chip ran short (12-bit counter;
  found by the 1-Wire demo). It also found a hole in the packet format.
- **The monitor can't be silenced.** A host-owned lock means firmware cannot
  disable the on-chip contract monitor or clear its failures.

Details, format and the honest list of limits: [docs/replay.md](docs/replay.md).

## Also on the chip: a contract monitor

The `.ws` language generates both the pin-driving firmware and a set of
temporal rules describing the waveform it should produce. `wirespec/infer.py`
recovers rules from firmware alone, and `wirespec/certcheck.py` proves the
frame scheduler's timing with Z3. On chip, `ws_monitor` checks the pads every
cycle against up to six rules, and latches the first violation with its rule,
kind and trigger cycle.

## Architecture

| Block | File | Role |
|---|---|---|
| Core | `src/ws_core.v` | 24-bit WS-24 ISA, 64x24 instruction memory, 8 registers, 16-bit cycle counter, 8-deep call stack |
| Recorder | `src/ws_rec.v` | replay record: 32-bit packets for every external input the core consumes (64 entries in flip-flops), registered one cycle behind the core |
| Monitor | `src/ws_monitor.v` | 6 rules x 96 bits, edge/hold/end modes, 4-cycle pre-delay history, 12-bit windows, rule chaining |
| Host | `src/ws_host.v` | SPI mode-0 command engine with streaming program/rule loads |
| Top | `src/tt_um_wirespec.v` | Pads, open-drain handling, host SPI, status/fault outputs |

The reference implementation of the same semantics lives in `wirespec/`
(`model.py`), and the RTL is co-simulated against it instruction by instruction.

## Pinout

| Pin | Signal |
|---|---|
| `ui[0]` | host SPI SCLK |
| `ui[1]` | host SPI MOSI |
| `ui[2]` | host SPI CS_N |
| `uo[0]` | host SPI MISO |
| `uo[1]` | running |
| `uo[2]` | heartbeat |
| `uo[3]` | any fault (sticky) |
| `uo[7:4]` | `fault[3:0]` |
| `uio[7:0]` | eight protocol pins (push-pull or open-drain) |

## Host protocol

24 command bits followed by 24 response bits, SPI mode 0. The full table is
in [docs/isa.md](docs/isa.md#host-interface-spi) and the implementation in
[wirespec/host.py](wirespec/host.py), which is the same code that drives the
RTL co-simulation and the board loader.

## Verification

The project treats verification as a deliverable, not an afterthought.

| Layer | What it proves | Where |
|---|---|---|
| Reference model | ISA and monitor semantics are executable and deterministic | `wirespec/model.py`, `tests/test_model.py` |
| Compiler round-trip | generated firmware reproduces the source intent | `tests/test_frame.py`, `test_protocols.py` |
| RTL == model | core and monitor match the model cycle-for-cycle on real examples | `tools/cosim_core.py`, `tools/cosim_soc.py` |
| Top-level host SPI | the full chip loads, runs, halts, reads back and reports faults over SPI | `tools/cosim_top.py` |
| Independent decoders | a separate UART/SPI/I2C decoder recovers the bytes from the *RTL pad trace* | `wirespec/decoders.py`, `tests/test_decoders.py` |
| Replay exactness | the record read back over SPI rebuilds the RTL's full state on every cycle under random black-box stimulus; every single-fault corruption of a record is detected | `tools/cosim_replay.py`, `tests/test_replay.py`, `tests/test_cosim.py` |
| SMT contract check | inferred rules imply the required timing/ordering | `wirespec/certcheck.py`, `tests/test_cert.py` |
| Tiny Tapeout CI | the same checks run through the real host SPI port under cocotb, plus a record/replay check | `test/tb.v`, `test/test.py` |
| Post-freeze protocols | I²C and SPI targets, USB endpoint, 1-Wire and UART RX: model leg against a Python twin, RTL leg against a Verilog bus model, claims checked from the record or the pads | `tests/test_i2c.py`, `test_spi_target.py`, `test_usb.py`, `test_onewire.py`, `test_cosim.py` |
| Toolchain | assembler syntax and errors, CLI, host command stream, board loader framing | `tests/test_toolchain.py`, `test_loader.py` |
| GDS hardening | LibreLane build, precheck and gate-level test of the hardened netlist | `.github/workflows/gds.yaml` |

Example results: `uart_tx` transmits `0x41`, `spi_mode0` transmits `0xA5`,
`i2c_start_stop` produces START then STOP, and `i2c_glitch` is accepted by the
decoders but correctly rejected by the monitor (fault bit 2).  The cocotb test
loads all four examples over SPI and repeats those assertions on both the RTL
and the hardened netlist, then runs the replay check and the USB exchange.

## Repository layout

```
src/            synthesisable Verilog (top, core, monitor, per-rule unit, replay recorder, host)
wirespec/       Python ISA, model, replay, time-travel debugger, compiler, monitor, inference, SMT checker, decoders
examples/       .ws protocol programs; asm/ hand-written assembly
tests/          pytest suite (model, compiler, monitor, cosim, decoders)
test/           cocotb TT testbench, Icarus co-sim testbenches, generated .hex images
tools/          co-simulation drivers, protocol demos, Icarus runner (sim.py), RP2350 loader, Yosys scripts
.github/        Tiny Tapeout GDS, precheck, gate-level and test workflows
docs/           write-up, ISA reference, replay format, protocol walkthroughs, datasheet
```

## Running the tests

Python-only (no simulator required):

```sh
python -m pytest
```

With RTL co-simulation (needs Icarus Verilog on the PATH, or
`WIRESPEC_IVERILOG` / `WIRESPEC_VVP`; on Windows without a native install it
uses Icarus inside WSL):

```sh
WIRESPEC_RTL=1 python -m pytest
```

Single top-level run:

```sh
python tools/cosim_top.py examples/i2c_glitch.ws
```

Tiny Tapeout cocotb test (RTL, or `GATES=yes` after hardening):

```sh
cd test && make
```

Whole-chip elaboration + generic synthesis (sanity check, no PDK needed):

```sh
yowasp-yosys tools/synth_top.ys
```

## Status

- **Build: green, hardware frozen.** GDS (timing sign-off at all three
  corners, 57.7 MHz at the slow corner), precheck and the gate-level test pass
  at 8x4. The GDS job takes about 5 hours. The path from the first attempt to
  green, including a 128-packet record that would not place and a
  single-cycle path into 2,048 record flops, is in
  [docs/writeup.md](docs/writeup.md#the-build-honestly). The frozen RTL is
  the tag `hw-freeze`.
- **Area.** The record buffer is the point of the chip, so it gets the area.
  It grew from 32 to 64 packets, and the monitor went from 8 rules to 6 to pay
  for it.
- **Tests.** `WIRESPEC_RTL=1 python -m pytest`: 137 passed, 2 skipped (two long replay cases run at one seed only). The cocotb Tiny
  Tapeout harness passes on the RTL (protocols plus record/replay).
- **Not yet done.** Nothing has run on silicon or a demo board. The record
  holds 64 packets (see the limits in the write-up). An SRAM record is
  being tried on a separate branch.

## License

Apache License 2.0; see [LICENSE](LICENSE).
