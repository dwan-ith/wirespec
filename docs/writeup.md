# WireSpec: write-up

## In one paragraph

WireSpec is a protocol emulator whose protocols are firmware. A small deterministic
processor (WS-24) drives eight pins, and a new protocol is a new program loaded over SPI. It has run
UART, SPI in all four modes, I²C at 100 and 400 kHz, 1-Wire, JTAG, SWD, PS/2, CAN, a low-speed USB mouse
and 10 Mbit/s Ethernet that answers `ping`, with no hardware block for any of them. What
makes it different is that **the chip records every value it reads from outside, and
nothing else**. The core is deterministic, so that record and the program are enough to
rebuild every cycle the chip ran: PC, registers, flags and pins. A protocol
bug on real silicon can then be debugged by stepping backwards from the symptom to its cause, with no
logic analyser. That the record is complete is not only tested but **proved on the RTL**.

## The architecture

| Block | What it does |
|---|---|
| **WS-24 core** | 24-bit instructions, eight 16-bit registers, 50 MHz. Every instruction takes a fixed time, most of them one clock. No interrupts, no caches, nothing that varies |
| **Memory** | 512 × 24-bit SRAM. Code in the first 256 words, data anywhere |
| **Bit shifters** | one sends a word on a pin (or a differential pair), one samples a pin, each at a set rate while the program does something else. They know nothing about any protocol |
| **Recorder** | one 32-bit packet for each value read from outside: 256 in SRAM, or streamed off the chip live for as long as it runs (up to one input per 19 clocks on average) |
| **Contract monitor** | up to six timing rules checked against the pins on every cycle. The host can lock it, so firmware cannot switch it off |

Two choices shape everything else. **No protocol hardware**: Manchester code, NRZI, bit stuffing, every CRC,
arbitration and clock recovery are all instructions. That costs speed, and in return
nothing about a protocol was fixed at fabrication. **Determinism as a feature**: anything
that would make timing vary was left out, because it would have to be recorded.

[isa.md](isa.md) is the full reference.

## Why replay works

Two runs of the same program can differ only through what the core reads: `IN` (pin levels), `RX` (sampled
words), `HOST` (the mailbox) and `WAITP` (the cycle on which a pin condition came true, or that it timed
out). The recorder ([`src/ws_rec.v`](../src/ws_rec.v)) stores exactly those, each with the
number of cycles since the last. The replayer
([`wirespec/replay.py`](../wirespec/replay.py)) runs the reference model and feeds it
the recorded values. It also checks that each read happens on the cycle and at the PC the
chip recorded, so a disagreement is reported and not absorbed. On top sits a debugger
([`wirespec/timetravel.py`](../wirespec/timetravel.py)): go to any step, search backwards,
find the last write to a register or pin, export every rebuilt cycle as VCD. Format and
limits: [replay.md](replay.md).

This is the idea of the `rr` debugger, applied to a chip.

## Protocols

| Protocol | Role | Words | What is hard about it |
|---|---|---:|---|
| 10BASE-T Ethernet | answers ARP and `ping` | 244 | 4 samples to a bit at 40 MHz; recovers clock and data, CRC-32 both ways |
| CAN 2.0A, 250 kbit/s | node, without error counters | 255 | stuffing, CRC-15 and arbitration inside each bit; acknowledges one bit after the CRC |
| Low-speed USB mouse | whole device, enumeration included | 252 | must answer within 6.5 bit times; CRC5 and CRC16 as bits go by |
| UART, 9,600 to 921,600 baud | both directions at once | 16 | |
| SPI modes 0 to 3 | controller | 55 | |
| I²C at 100 and 400 kHz | controller, with clock stretching | 87 | |
| JTAG | scans a chain for IDCODEs | 57 | devices without an IDCODE may be on it |
| SWD | connects and reads the ID | 74 | one wire, driven by both ends in turn |
| PS/2 | host, both directions | 67 | the keyboard makes the clock |
| UART in, UART out and I²C together | | 113 | one core, no interrupts |
| I²C | target, stretches the clock | 51 | |
| SPI mode 0 | target | 40 | answers within half a clock of the controller |
| 1-Wire | controller | 45 | |

The I²C and SPI targets, 1-Wire and a one-endpoint USB device were written after an
earlier version of the hardware was frozen (tag `hw-freeze`), and ran on it unchanged.

Four demos carry a bug that shows only under some conditions, and find it from the record:

* **UART receiver** ([demo.md](demo.md)): samples a bit early. Fine with an exact sender, garbage
  with one 3% slow. A reverse search from the bad byte lands on the `IN` that sampled 9 cycles too soon.
* **1-Wire** ([onewire.md](onewire.md)): samples at 25 µs where the spec allows 15. The record shows
  it even on the run that passes.
* **I²C target** ([protocols.md](protocols.md)): releases SCL before setting SDA, which makes a STOP
  inside a byte, but only when bit 7 is 1. Stepping back from the bus error lands on the instruction.
* **SPI target** ([protocols.md](protocols.md)): the first reply bit is late at 1.79 MHz. The record
  gives each bit's setup margin.

The other side of every bus is a model that the replay never sees. The model of a USB host enumerates in the order
Linux does; the CAN nodes have their own clocks and compete for the bus; the Ethernet PC
adds jitter and drift.

## How it was verified

**Proved on the RTL** ([replay.md](replay.md#proof-that-the-record-is-complete)):

1. *The record is complete.* Two copies of the core run the same program with unrelated pins and mailboxes. If they
   report the same events, then all 532 bits of state, every output and
   every memory access agree on every cycle, for any program and any length of run. So no
   outside value can affect the core without being recorded.
2. *The recorder is correct.* Every packet that leaves the chip is the one that was written, in order,
   once, with no gaps, and the stream's strobe lets a receiver rebuild it.

Twelve deliberately broken versions of the RTL each make a proof fail.

**Compared on every cycle.** The testbench dumps the RTL's full state on each cycle, and
the record read out through the chip's own pins has to rebuild it. This is done for
hand-written cases (all `WAITP` outcomes, long delays, full buffer, faults) and for
**random programs** over the whole instruction set with random pins, a third
of them hostile code that ends in faults. The Ethernet, USB, CAN and example programs also run on the RTL, and
the pins must equal the model's on every cycle.

**Read by software written by others.** The other side of each bus was written for this project, so a
misreading of a protocol could hide on both sides. In CI the RTL's pins therefore also go to
[sigrok](https://sigrok.org)'s logic analyser decoders, which read UART, SPI in all four modes, I²C, 1-Wire, JTAG, SWD, PS/2, CAN and
the USB mouse's enumeration as intended. Wireshark finds every checksum of the Ethernet exchange good and pairs the ping
with its reply; the step from Manchester code to bytes is still this project's.

**On the gates.** The Tiny Tapeout gate-level test runs protocols on the hardened netlist, then
reads the record from it, both over SPI and as a live stream, and the pins rebuilt from the record
must match the netlist's, change for change.

**Corruption is caught.** Each of 564 single faults in a record is detected.

### What this found

| Bug | Where | Found by |
|---|---|---|
| `DLYR` cut to 12 bits: a 24,000-cycle delay ran as 3,518 | RTL | replay diverged on the first run of the 1-Wire demo |
| `SHL` set the zero flag from bits already shifted out | RTL | random programs |
| Reset left the call stack and wait registers as they were (harmless) | RTL | the completeness proof |
| `ADDI` carry | model | replay compares flags; the older co-simulation compared pins |
| `WAITP` retired a cycle late | model | replay |
| A released pin read back too early | model | random programs, run freely: replay cannot see this kind |
| A flipped reserved bit went unnoticed | packet format | fault injection |
| Test traffic used CAN identifiers that the standard forbids | simulated bus | sigrok |

The `SHL` bug is in the frozen `hw-freeze` hardware. It had passed every test written by hand.

## What a record costs

| Run | Packets (bytes) | Cycles rebuilt | Cycles per packet | A trace of the full state |
|---|---:|---:|---:|---:|
| 1-Wire Read ROM | 58 (232 B) | 229,994 | 3,965 | 4.6 MB |
| Ethernet, ARP and ping | 325 (1,300 B) | 155,067 | 477 | 3.1 MB |
| I²C one-byte read | 50 (200 B) | 10,929 | 219 | 219 kB |
| CAN, four frames | 504 (2,016 B) | 70,596 | 140 | 1.4 MB |
| UART receiver, 6 bytes | 61 (244 B) | 7,118 | 117 | 142 kB |
| SPI READ ID at 1 MHz | 43 (172 B) | 1,354 | 31 | 27 kB |

A full-state trace is about 160 bits per cycle. Waiting costs almost nothing to
record; a tight loop of `IN` costs one packet each time.

## The build, honestly

8×4 tiles on IHP SG13CMOS5L, through the Tiny Tapeout flow. Each step below changed the design:

1. **The first version kept the record in flip-flops.** 128 packets did not place, 96 routed
   in just under GitHub's 6-hour limit, and 64 fitted.
2. **Widening the `DLYR` counter by 4 bits broke timing** (−1.39 ns, slow corner). The
   cause was one path from the PC through instruction memory and the pin compare to the write enable of every record flop. Tool
   settings did not help; registering the recorder's inputs did. That build is `hw-freeze`, 57.7 MHz.
3. **The record moved into SRAM**, 256 packets, and then the program did, from 64 words to 256 and
   then 512. Placing IHP's macros on Tiny Tapeout's single-layer power grid follows the
   approach of [Ken Pettit's Prism](https://github.com/kdp1965/ihp-um-janestreet-prism),
   whose power-stripe scripts this repository uses. The macros are powered by real metal, added by the
   `ExtendPowerStripes` step. The build also trims an empty keep-out from the macro's LEF, which the tool
   otherwise reports as a short; the power pins are untouched, and LVS and the precheck pass on the result.
4. **The 512-word version failed to route**, with 676 errors, though the chip was only 29% full. Seven wires caused all of them. The placer had
   packed the logic into the left 60% of the die, above the memories, and wires were pushed
   across the macros. Lowering the placement density
   from 60 to 45 left 5 errors, all from one wire; 35 was worse, with 233, because the wires grew longer.
   The scarce resource was the one horizontal routing layer, of which the flow holds back 30% as a margin.
   Holding back 20% removed the congestion and shortened the wiring by 15%.

The 512-word layout, after routing, for a 20 ns clock (50 MHz):

| Corner | Setup slack | Hold slack |
|---|---:|---:|
| Slow, 1.08 V, 125 °C | 1.96 ns | 0.67 ns |
| Typical, 1.20 V, 25 °C | 8.04 ns | 0.33 ns |
| Fast, 1.32 V, −40 °C | 10.83 ns | 0.11 ns |

The slow corner would run at 55.4 MHz. The die is 35% full, with 1,740 flip-flops and four SRAM macros. There are no
routing, LVS or antenna errors. In the slow corner 52 pins exceed the library's limit on signal rise
time, and 7 its limit on load; the flow reports these as warnings, and the slacks above include their effect.

## Writing a program after the chip is made

`python -m wirespec asm | dis | run | cmds | replay`: assemble, run on the reference
model, produce the SPI commands, rebuild a run from a record.
[`examples/asm`](../examples/asm) has commented programs to start from, and
[`tools/bench.py`](../tools/bench.py) connects them to simulated devices.
[`tools/rp2350/wirespec_loader.py`](../tools/rp2350/wirespec_loader.py) loads and runs a program from the
demo board's MicroPython and collects its record, using the same command module that drives the RTL in simulation.

## Limits

* **Nothing here has run on silicon or a demo board.** Every claim is from proof, RTL or
  gate-level simulation, or the reference model. No real PC, CAN bus or network has been connected.
* **The live stream's receiver** for the demo board is written but has run only in an emulator of the
  RP2350's PIO. Without it, the record covers the first 256 inputs of a run.
* **Code is limited to 256 words**, and the largest three programs nearly fill it.
* **The protocols are demonstrations, not complete stacks.** Ethernet takes frames up to 78 bytes, one at a
  time; CAN has no error counters and only 11-bit identifiers; USB has no string descriptors.
  [protocols.md](protocols.md) lists what each one lacks.
* **USB, CAN and Ethernet need line drivers or transceivers** that the board would have to add.
* **The record holds what the chip saw, not what happened.** Edges between two reads are
  invisible, and the tools mark timings that are only bounded.

## How AI was used

This project was built with an AI coding assistant (Anthropic's Claude, through Claude
Code) throughout. The author set the direction and made the decisions: the replay
idea, what to build, what to cut, when to freeze. The assistant wrote most of the
code, tests, proofs and documentation, investigated the build failures and ran the simulations.

The project does not rely on trusting that output. Every claim above is backed by a proof or a test in the
repository, by CI, or by the build logs. AI-written code was wrong many times, and
the table of bugs shows what caught it. Two lessons:

* **An independent check is worth more than another review.** The `SHL` bug had
  passed every hand-written test; random programs found it on their first long run.
* **A model of the other side can be wrong too.** The CAN node passed its tests against a
  simulated node that left 10 bits between frames where CAN requires 11. That, and a frame the chip had missed without
  any test noticing, came to light only by looking at the waveform.
