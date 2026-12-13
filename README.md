# WireSpec

**A protocol emulator chip that records what it reads, so its firmware can be
debugged backwards.** Built for the Jane Street protocol emulator ASIC
competition (Tiny Tapeout IHP SG13CMOS5L, 8x4 tiles, 50 MHz, top module
`tt_um_wirespec`).

WireSpec drives eight protocol pins from a small deterministic processor
(WS-24) whose firmware is loaded over SPI. The protocol is whatever the
firmware says: UART, SPI, I2C, or one the chip was never designed for.

The core is fully deterministic: no interrupts, fixed instruction timing. So
the only things that can make one run differ from another are the values it
reads from outside. The chip **records exactly those values** (pin samples,
host mailbox reads, how each pin wait ended), each with the cycle and PC it
was taken at. From that record and the program, the host **rebuilds every
cycle the chip executed**: PC, all registers, flags and pin outputs. It is the
idea behind the `rr` debugger, in silicon.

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

[docs/demo.md](docs/demo.md): a UART receiver with a classic bug. It passes
against an exact sender and returns garbage against a 3% slow one. A reverse
search from the first bad byte lands on the exact `IN` that read the wrong
bit, and shows that it sampled 9 cycles *before* the sender's bit began.

```sh
python tools/demo_onewire.py        # full chip RTL under Icarus; writes VCDs to build/
python tools/demo_uart_rx.py
```

## Why trust "every cycle"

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
| Recorder | `src/ws_rec.v` | replay record: 32-bit packets for every external input the core consumes (64 entries in flip-flops; SRAM planned) |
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

Each transaction is 24 command bits followed by 24 response bits, mode 0, MSB
first, active-low CS. `[23:20]` selects the operation; `[19:0]` is the argument.

| Op | Name | Argument |
|---|---|---|
| `1` | `SET_IMEM` | `addr[6:0]`, `count[12:0]`; stream `count` raw words |
| `2` | `RD_REC` | replay packet `arg[9:0]`, half `arg[15]` |
| `3` | `SET_RULE` | `ptr[4:0]`, `count[9:0]`; stream `count` raw words |
| `4` | `RD_REC_STAT` | `{stopped, full, count}` |
| `5` | `WR_DATA` | 16-bit host data register |
| `6` | `CTRL` | run / reset / monitor-clear / monitor lock (bit 4, sticky) |
| `7` | `FORCE` | force pad values (bring-up) |
| `8` | `RD_STATUS` | status word |
| `9` | `RD_IMEM` | read one instruction |
| `A` | `RD_RULE` | read one rule word |
| `D` | `RD_TIME` | `{cycle[15:0], pc[7:0]}` |

A rule is four 24-bit words; stream them `w3, w2, w1, w0` for each rule.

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
| Tiny Tapeout CI | the same checks run through the real host SPI port under cocotb | `test/tb.v`, `test/test.py` |
| GDS hardening | LibreLane build, precheck and gate-level test of the hardened netlist | `.github/workflows/gds.yaml` |

Example results: `uart_tx` transmits `0x41`, `spi_mode0` transmits `0xA5`,
`i2c_start_stop` produces START then STOP, and `i2c_glitch` is accepted by the
decoders but correctly rejected by the monitor (fault bit 2).  The cocotb test
loads all four examples over SPI and repeats those assertions on both the RTL
and the hardened netlist.

## Repository layout

```
src/            synthesisable Verilog (top, core, monitor, per-rule unit, replay recorder, host)
wirespec/       Python ISA, model, replay, time-travel debugger, compiler, monitor, inference, SMT checker, decoders
examples/       .ws protocol programs
tests/          pytest suite (model, compiler, monitor, cosim, decoders)
test/           cocotb TT testbench, Icarus co-sim testbenches, generated .hex images
tools/          co-simulation drivers and Yosys area-estimate scripts
.github/        Tiny Tapeout GDS, precheck, gate-level and test workflows
docs/           replay format and verification, the UART demo walkthrough, datasheet
```

## Running the tests

Python-only (no simulator required):

```sh
python -m pytest
```

With RTL co-simulation (needs Icarus Verilog; on Windows this repo drives the
WSL install):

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

- **Build: green.** At 8x4 the full design hardens: GDS (place, route, timing
  signoff at all three corners), Tiny Tapeout precheck, and the gate-level
  cocotb test on the hardened netlist all pass. Getting there: an earlier
  version missed setup at the slow corner (-0.15 ns) on unsynchronised
  pin-input paths, now fixed with a two-flop synchroniser. A 128-packet record
  did not place: nearly every memory flop needs a hold-delay buffer, which took
  utilisation to 78%. At 96 packets it routed cleanly but too slowly for CI's
  6-hour limit. 64 packets builds in under 4 hours. Since that green build,
  the core's delay counter went from 12 to 16 bits (the `DLYR` bug above,
  4 flops). That build routed and passed DRC and LVS but missed setup at the
  slow corner (-1.39 ns). The green build had only +0.45 ns on the same path:
  PC, instruction memory, decode, the `WAITP` pin compare, then straight into
  the write enables of all 2,048 record flops in the same cycle. The recorder
  now registers its inputs and runs one cycle behind the core (same packet
  stream); that build is in progress.
- **Area.** The record buffer is the point of the chip, so it gets the area.
  It grew from 32 to 64 packets, and the monitor went from 8 rules to 6 to pay
  for it. Instruction memory is 64 words: the frame compiler shares one
  deadline routine instead of inlining it, so the UART example went from 98
  words to 46.
- **Tests.** `WIRESPEC_RTL=1 python -m pytest`: 95 passed, 2 skipped (two
  long replay cases run at one seed only). The cocotb Tiny Tapeout harness
  passes.
- **Next.** SRAM for the record and instruction memory, periodic checkpoints
  so the record can wrap, and gate-level replay.

## License

Apache License 2.0; see [LICENSE](LICENSE).
