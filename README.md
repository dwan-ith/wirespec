# WireSpec

**A self-checking protocol emulator for the Jane Street "protocol emulator" ASIC
competition.**

WireSpec drives real UART, SPI and I2C pins from a small, host-reloadable
program, and at the same time checks the wire against a declarative temporal
contract. Firmware is generated from the same source as the contract, so a
functional bug and a contract bug cannot hide behind each other. The contract is
also *inferred* from the firmware and independently checked with SMT before
anything reaches silicon.

**New: replay recorder.** The chip records every value its core reads from
outside (pin samples, host mailbox, how each pin wait ended). From that record
the host rebuilds every cycle the chip executed, and the same record checks the
chip against the reference model. See [docs/replay.md](docs/replay.md).

- Target: Tiny Tapeout IHP SG13CMOS5L, 8x4 tiles, 50 MHz
- Top module: `tt_um_wirespec`
- Host interface: 48-bit SPI transactions (load program/rules, run, read back
  status, replay record and cycle count)

## Why it is different

Most protocol emulators are a fixed set of blocks or a microcoded state machine.
WireSpec makes the *contract* a first-class hardware object:

1. `frame` / `contract` in the `.ws` language emits both the pin-driving
   firmware and the temporal rules that describe the waveform it should produce.
2. `wirespec/infer.py` recovers rules from firmware alone, so the contract can be
   audited against an independent implementation.
3. `wirespec/certcheck.py` discharges the timing/safety obligations with Z3.
4. On chip, `ws_monitor` watches the pads cycle by cycle and raises a sticky,
   attributed failure (`rule`, `kind`, `pins`, trigger cycle) if the wire ever
   violates the contract.

The result is an emulator that can say *"that frame was wrong, on rule 2, at
cycle 159"* instead of silently emitting bad traffic.

## Architecture

| Block | File | Role |
|---|---|---|
| Core | `src/ws_core.v` | 24-bit WS-24 ISA, 64x24 instruction memory, 8 registers, 16-bit cycle counter, 8-deep call stack |
| Recorder | `src/ws_rec.v` | replay record: 32-bit packets for every external input the core consumes (128 entries in flip-flops; SRAM planned) |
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
wirespec/       Python ISA, model, compiler, monitor, inference, SMT checker, decoders
examples/       .ws protocol programs
tests/          pytest suite (model, compiler, monitor, cosim, decoders)
test/           cocotb TT testbench, Icarus co-sim testbenches, generated .hex images
tools/          co-simulation drivers and Yosys area-estimate scripts
.github/        Tiny Tapeout GDS, precheck, gate-level and test workflows
docs/           design notes (replay recorder format and verification)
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

- 2026-12-06: added the replay recorder and replay engine (exact on every
  cycle against the RTL under random stimulus), a host-owned monitor lock, and
  moved `info.yaml` to 8x4. Replay found two model/RTL mismatches (`ADDI`
  carry, `WAITP` retire cycle) that the older co-simulation missed; both are
  fixed. `WIRESPEC_RTL=1 python -m pytest`: 80 passed, 1 skipped. Whole-chip
  generic synthesis is now ~32.5K cells before technology mapping, mostly
  flip-flop memories, so moving them to SRAM is the next hardware step.
- 2026-12-06: first real GDS run at 8x4 placed at 66% utilisation with no
  setup violations at 50 MHz, but hold-fix buffering crowded detailed
  placement (DPL-0033). The 32x40 edge-trace FIFO (`ws_trace.v`, ~4.1K cells,
  1,280 flops) was removed: the replay record already rebuilds every pin the
  chip drives and every value it reads.

- All four examples pass model, RTL core/monitor, and host-SPI top-level
  co-simulation, including rule readback.
- RTL pin traces are decoded by protocol-independent decoders.
- The monitor was restructured into eight `ws_mon_rule` instances.  The old
  monolithic 8x-unrolled block made `proc`/ABC run for minutes and emit a
  ~320k-cell intermediate; the split version runs `proc; opt` in under a second
  and reports **1,492 cells** for the monitor before technology mapping
  (down from 7,371).  Whole-chip `synth` (no ABC) completes in ~11 s at
  **29,798 gate-level cells, 6,170 flip-flops**.  The authoritative area is
  reported by the LibreLane run in `.github/workflows/gds.yaml`.
- The Tiny Tapeout CI testbench (`test/`) loads every example over the real host
  SPI port, records the pads, decodes them independently, and checks status.
- `info.yaml`, the pinout, the GDS/precheck/gate-level workflows, the RTL CI
  workflow and the Apache-2.0 license are in place.  Remaining before
  submission: run the GDS workflow on GitHub and review the reported
  area/timing.

## License

Apache License 2.0; see [LICENSE](LICENSE).
