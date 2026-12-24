# WireSpec

**A protocol emulator chip that records what it reads, so its firmware can be
debugged backwards.** Built for the Jane Street protocol emulator ASIC
competition (Tiny Tapeout IHP SG13CMOS5L, 8x4 tiles, 50 MHz, top module
`tt_um_wirespec`).

WireSpec drives eight protocol pins from a small deterministic processor
(WS-24) whose firmware is loaded over SPI. The protocol is whatever the
firmware says: UART, SPI, I2C, CAN, USB, 10 Mbit/s Ethernet, or one nobody
has thought of yet.

The core is fully deterministic: no interrupts, fixed instruction timing. So
the only things that can make one run differ from another are the values it
reads from outside. The chip **records exactly those values** (pin samples,
host mailbox reads, how each pin wait ended), each with the cycle it was taken on. From that record and the program, the host **rebuilds every
cycle the chip executed**: PC, all registers, flags and pin outputs. It is the
idea behind the `rr` debugger, in silicon.

**Start here: [docs/writeup.md](docs/writeup.md)**, a short account of what
the chip does, the evidence, the build, the limits and how AI was used. To
write a program for it, see [docs/isa.md](docs/isa.md).

## What it speaks

All of it is firmware, 16 to 255 instructions each, with no hardware block for any protocol:

| | |
|---|---|
| **10 Mbit/s Ethernet** | answers ARP and `ping` |
| **CAN 2.0A** | full node at 250 kbit/s: acknowledges, signals errors, arbitrates |
| **Low-speed USB** | a mouse that enumerates |
| **UART** | 9,600 to 921,600 baud, both directions at once |
| **SPI** | controller in modes 0 to 3; target in mode 0 |
| **I²C** | controller at 100 and 400 kHz; target with clock stretching |
| **1-Wire** | controller |
| **JTAG, SWD** | reads the IDs of the devices on a chain, or of a debug port |
| **PS/2** | host: commands the keyboard and reads it |
| **UART in, UART out and I²C together** | one core, no interrupts |

[docs/protocols.md](docs/protocols.md) says how each works and what it lacks. The devices at the
other end are simulated: nothing has run on silicon or a board yet.

```sh
python tools/demo_ethernet.py --rtl   # ping the chip: model, then RTL (needs Icarus Verilog)
python tools/demo_can.py --rtl        # a CAN bus with two other nodes
python tools/demo_usb_mouse.py        # enumerate the mouse
python tools/demo_onewire.py          # find a timing bug by stepping backwards
```

The last one is the point of the chip. The firmware reads a 1-Wire device 25 µs into each slot, though the
device need only hold a 0 for 15. It works with one device and fails with another. From
the record alone, the debugger shows the 25 µs, even on the run that passed.
[Walkthrough](docs/onewire.md); there is a [UART one](docs/demo.md) too.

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

- **Proved on the RTL.** Two copies of the core with unrelated pins that report the same events have the
  same state on every cycle, for any program. So nothing from outside can
  affect the core without being recorded. A second proof covers the recorder.
  `python formal/prove.py` takes half a minute.
- **Compared on every cycle.** The record that leaves the chip's pins rebuilds the RTL's full
  state, for hand-written cases, for random programs, and for the protocols above.
- **Read by others' software.** sigrok and Wireshark decode the RTL's pins in CI.
- **Checked on the gates.** The gate-level test rebuilds two runs from the
  hardened netlist's record, one of them streamed live, and the pins match change for change.
- **It found real bugs**, two of them in the RTL. They are listed in
  [the write-up](docs/writeup.md#what-this-found).

Details, format and limits: [docs/replay.md](docs/replay.md).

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
| Core | `src/ws_core.v` | 24-bit WS-24 ISA, 8 registers, 8-deep call stack, transmit and receive bit shifters |
| Memory | IHP SRAM macros | 512 x 24 bits: code in words 0 to 255, data anywhere |
| Recorder | `src/ws_rec.v` | a 32-bit packet for every external input the core consumes: 256 in SRAM, or streamed live |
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
| `uo[2]` | heartbeat, or the stream's strobe |
| `uo[3]` | any fault (sticky) |
| `uo[7:4]` | `fault[3:0]`, or the stream's data |
| `uio[7:0]` | eight protocol pins (push-pull or open-drain) |

## Host protocol

24 command bits followed by 24 response bits, SPI mode 0. The full table is
in [docs/isa.md](docs/isa.md#host-interface-spi) and the implementation in
[wirespec/host.py](wirespec/host.py), which is the same code that drives the
RTL co-simulation and the board loader.

## Verification

| Layer | What it shows | Where |
|---|---|---|
| Proof | the record is complete; the recorder keeps and sends it correctly; 12 broken versions fail | `formal/` |
| Replay on the RTL | the record rebuilds the full state on every cycle under random stimulus | `tools/cosim_replay.py` |
| Random programs | the same, for programs over the whole instruction set | `tools/fuzz_core.py` |
| Protocols on the RTL | Ethernet, USB, CAN, 1-Wire, SPI, I²C and UART against simulated devices | `tests/test_cosim.py` |
| Protocols on the model | error cases, clock tolerance, jitter, lost packets | `tests/test_*.py` |
| Outside decoders | sigrok reads nine protocols from the RTL's pins, Wireshark the Ethernet frames | `tools/external.py` |
| Fault injection | every one of 564 single corruptions of a record is detected | `tests/test_replay.py` |
| Contract checks | Z3 proves the timing of programs generated from `.ws` files | `wirespec/certcheck.py` |
| Chip testbench | protocols, record, live stream and USB through the chip's ports, on the RTL and the hardened netlist | `test/test.py` |
| Layout | LibreLane build, precheck and gate-level test | `.github/workflows/gds.yaml` |

## Repository layout

```
src/            synthesisable Verilog (top, core, monitor, per-rule unit, replay recorder, host)
wirespec/       Python ISA, model, replay, time-travel debugger, compiler, monitor, inference, SMT checker, decoders
examples/       .ws protocol programs; asm/ hand-written assembly
formal/         proofs about the core and the recorder, with yosys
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
python formal/prove.py --mutants      # needs: pip install yowasp-yosys
python formal/prove_recorder.py --mutants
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

- **Hardware.** The 512-word design is laid out on 8×4 tiles at 50 MHz, with 2.0 ns
  of setup slack in the slow corner. It passes routing, LVS and antenna checks, the
  Tiny Tapeout precheck and the gate-level tests. Details are in the
  [write-up](docs/writeup.md#the-build-honestly).
- **Not yet done.** Nothing has run on silicon or a demo board. That includes
  the board loader, which is tested against a simulated chip.
- **An earlier version** with the record in flip-flops is at the tag `hw-freeze`.

## License

Apache License 2.0; see [LICENSE](LICENSE).
