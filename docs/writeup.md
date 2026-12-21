# WireSpec: write-up

## In one paragraph

WireSpec is a protocol emulator whose protocols are firmware. A small
deterministic processor (WS-24) drives eight pins, and new protocols are new
programs loaded over SPI. What makes it different is that **the chip records
every value it reads from outside, and nothing else**. Because the core is
fully deterministic, that record plus the program is enough for the host to
rebuild every cycle the chip ran: PC, registers, flags and pin outputs. That
means a protocol bug on real silicon can be debugged by stepping backwards
from the symptom to its cause, with no logic analyser and no on-chip trace
memory sized for every cycle. 200 bytes of record rebuild a 4.6 ms 1-Wire
session cycle by cycle.

## Why replay works

The WS-24 has no interrupts, no caches and fixed instruction timing (see
[isa.md](isa.md)). Two runs of the same program can differ only through what
it reads from outside: `IN` (pin levels), `HOST` (the host mailbox) and the
outcome of `WAITP` (which cycle a pin condition came true, or that it timed
out). The recorder ([`src/ws_rec.v`](../src/ws_rec.v)) stores exactly those,
as 32-bit packets with the cycle delta, PC and value, plus `TIME` packets in
long gaps and a `STOP`. The host reads them back over SPI. The replayer
([`wirespec/replay.py`](../wirespec/replay.py)) runs the reference model and,
whenever the program reads from outside, feeds it the recorded value instead.
It also checks that the read happens on the same cycle and PC the chip
recorded. Any disagreement is reported as a divergence rather than silently
absorbed. The time-travel API ([`wirespec/timetravel.py`](../wirespec/timetravel.py))
sits on top: `at(step)`, `reverse_find`, `last_write` (a reverse watchpoint),
and VCD export of every rebuilt cycle. Format and limits:
[replay.md](replay.md).

## Evidence that it works

**Exact against the RTL.** In co-simulation the testbench dumps the RTL's
full architectural state every cycle. The record read back over the host SPI
port has to rebuild that state on every cycle. This is checked under random
pin stimulus and mailbox writes the replay never sees, across all `WAITP`
outcomes, runs longer than the 13-bit delta (8,191 cycles), long `DLYR`
delays, and a full buffer ([`tools/cosim_replay.py`](../tools/cosim_replay.py)).

**Exact on the gates.** The cocotb test that Tiny Tapeout runs on the
hardened netlist (`test/test.py`, `test_replay_record`) loads an
input-dependent program, drives independent stimulus, reads the record back
over SPI, rebuilds the run, and requires the rebuilt output pin to match the
netlist's actual output, change for change. It passes on the
RTL and on the hardened netlist: 26 packets rebuild 1,206 cycles, and all 26
output changes match
([CI run](https://github.com/dwan-ith/wirespec/actions/runs/50450004698)).

**Corruption is caught.** Each of 564 single-fault corruptions of a record
(bit flips, dropped packets) is detected rather than producing a different
but plausible history.

**It found real bugs.** Replay compares the full state, where the older
co-simulation compared only PC, pins and faults. It found three places where
the RTL and the reference model disagreed, all of which the older
co-simulation had passed:

1. **`ADDI` carry (model bug).** The RTL sets C to the carry out of bit 15,
   so `ADDI r, -1` sets C unless r was 0. The model did a signed add and
   cleared C.
2. **`WAITP` retire cycle (model bug).** When a wait ended by match, the RTL
   advanced the PC on the matching cycle; the model ran `WAITP` again one
   cycle later. No earlier test had a `WAITP` that actually waited.
3. **`DLYR` truncated to 12 bits (RTL bug, in the chip).** The model, the
   frame compiler and its Z3 timing proofs all assume a 16-bit delay. The
   1-Wire demo's 480 µs bus reset (24,000 cycles) was the first long delay
   any test used, and the chip ran it as 3,518 cycles. The first replay
   diverged: the record had the presence read at cycle 7,024, and the
   program expected it at 27,504.

Fault injection also found a hole in the packet format: a flipped reserved
bit in a `WAIT` packet went unnoticed. Replay now rejects it.

## Protocols, including ones written after the hardware freeze

The RTL is frozen at the git tag `hw-freeze` (commit `8a97a45`). The I²C and
SPI targets and the USB endpoint below were written after that, as firmware
only, on the frozen RTL. Most demos have a bug that only shows under some
conditions, and the record finds it. The other side of each bus is a testbench model the replay
never sees.

| Protocol | Role | Bug, and how the record finds it | Walkthrough |
|---|---|---|---|
| UART RX | receiver | Samples a whole bit early. It passes against an exact sender and fails against one 3% slow. A reverse search from the first bad byte lands on the `IN` that sampled 9 cycles before the sender's bit began | [demo.md](demo.md) |
| 1-Wire | controller | Samples read slots at 25 µs (the spec allows 15). It works with a device holding a 0 for 45 µs and reads `ff ff ...` against 18 µs. The record shows the 25.02 µs sample point even on the passing run | [onewire.md](onewire.md) |
| I²C | target, clock stretching | Ends the stretch before setting SDA, which puts a STOP in the middle of a byte, but only when bit 7 is 1. Stepping back from the bus error lands on the `set1` that released SCL, five steps before SDA moved | [protocols.md](protocols.md) |
| SPI mode 0 | target | Sets the first reply bit 17 steps after the falling edge. That fits at 1 MHz and fails at 1.79 MHz. The record gives every bit's setup margin, and marks the values it can only bound | [protocols.md](protocols.md) |
| Low-speed USB | device endpoint | No planted bug. 63 words of firmware recover the packet timing, undo NRZI, match an IN token and answer with a CRC16-valid DATA0 packet 3.2 bit times later. The record shows every sample landed between 0.38 and 0.58 of a bit. One endpoint, no enumeration | [protocols.md](protocols.md) |
| UART TX, SPI controller, I²C START/STOP | transmitter | Generated by the `.ws` compiler and checked by independent decoders on the gate-level netlist | `examples/` |

## Benchmarks

The record costs 32 bits per external read. A logic-analyser capture of the
eight pins costs 8 bits per cycle, and a per-cycle trace of the full state
(PC, 8 × 16-bit registers, flags, pin registers) costs about 160 bits per
cycle.

| Run | Firmware words | Record packets (bytes) | Cycles rebuilt | Cycles per packet | Full-state trace instead |
|---|---:|---:|---:|---:|---:|
| 1-Wire Read ROM (fixed) | 45 / 64 | 50 (200 B) | 229,994 | 4,600 | 4.6 MB |
| I²C one-byte read | 51 / 64 | 50 (200 B) | 10,935 | 219 | 219 kB |
| UART RX, 6 bytes | 19 / 64 | 61 (244 B) | 7,158 | 117 | 143 kB |
| Low-speed USB, 3 packets in, 1 out | 63 / 64 | 55 (220 B) | 6,704 | 121 | 134 kB |
| SPI READ ID at 1 MHz | 42 / 64 | 43 (172 B) | 1,354 | 31 | 27 kB |

Cycles rebuilt are at 50 MHz, so 229,994 cycles is 4.6 ms. The ratio
depends on how much of the run is waiting: a protocol that idles in `dlyi`
or `waitp` is almost free to record, while a tight `IN` loop costs one packet
per read. The SPI target is the worst case here.

Chip: the hardened design meets timing at all three sign-off corners, with
57.7 MHz at the slow corner (1.08 V, 125 °C) against the 50 MHz target.

## The build, honestly

The chip is 8×4 Tiny Tapeout tiles on IHP SG13CMOS5L. Getting it green took
several attempts, and each one changed the design:

1. **Setup missed (−0.15 ns, slow corner)** on unsynchronised pin-input
   paths. Fixed with a two-flop input synchroniser. That is why `IN` and
   `WAITP` see external pins two cycles late, which the model and the replay
   both account for.
2. **A 128-packet record did not place.** Almost every memory flop needed a
   hold-delay buffer, and utilisation reached 78%.
3. **96 packets routed cleanly but slowly.** Detailed routing took 3 h 46 m
   and the job hit GitHub's 6-hour limit.
4. **64 packets: green**, with only +0.45 ns of slack (51.2 MHz).
5. **The `DLYR` fix broke timing.** Widening the delay counter from 12 to 16
   bits (4 flops) produced −1.39 ns at the slow corner. Turning on post-route
   repair fixed a small fast-corner hold violation but did nothing for setup.
   The real cause was a single-cycle path: PC → instruction memory → decode
   → `WAITP` pin compare → the write enables of all 2,048 record flops.
6. **The fix was architectural, not a tool setting.** The recorder now
   registers its inputs and runs one cycle behind the core, producing the
   same packet stream. Result: 57.7 MHz at the slow corner, hold clean, DRC
   and LVS clean, precheck and gate-level test green. The GDS job takes
   5 h 06 m, close to the 6-hour limit.

That build is the frozen hardware (tag `hw-freeze`). Everything after it is
firmware, tools and documentation.

## Writing a new program after the chip is made

* ISA, timing rules and host protocol: [isa.md](isa.md).
* Toolchain: `python -m wirespec asm | dis | run | cmds | replay`. It
  assembles with line-numbered errors, runs on the reference model, emits the
  exact SPI command stream, and rebuilds a run from a record file.
* Board: [`tools/rp2350/wirespec_loader.py`](../tools/rp2350/wirespec_loader.py)
  runs under MicroPython on the Tiny Tapeout demo board. It loads a `.hex`,
  runs it, and saves the record for `python -m wirespec replay`. It uses the
  same command module (`wirespec/host.py`) that drives the RTL in every
  co-simulation, and its SPI framing is tested against a bit-level fake chip
  under CPython. **It has not been run on a board or on silicon.**
* Simulation: `WIRESPEC_RTL=1 python -m pytest` with Icarus Verilog on any
  Linux machine, which CI does on every push. On Windows it falls back to
  WSL.

## Limits

* **The record holds 64 packets.** It stops when full, so replay covers the
  start of a run, not a sliding window. It does not limit what protocols the
  chip can run; it limits how much of a run can be rebuilt. A one-byte I²C
  read uses 50 packets, and a register-pointer write plus repeated-start
  read (about 78) does not fit in one recording. Fixes, in order of cost:
  periodic checkpoints so the record can wrap (firmware plus host), and SRAM
  for the record (a bigger hardware change, being tried on a branch).
* **Instruction memory is 64 words.** The demos use 19–63. The USB endpoint
  fills it, so enumeration would need more memory.
* **Speed.** Firmware sets the ceiling: 1.5 Mbit/s USB works, but 10 Mbit
  Ethernet does not (its half-bit is 2.5 cycles at 50 MHz).
* **The record captures inputs, not the outside world.** It shows what the
  chip saw when it looked. Edge times are exact only when a `WAITP` was
  already waiting for them, and the SPI demo marks the values that are only
  bounded. Analog effects and anything between reads are invisible.
* **Untested on hardware.** Nothing here has run on silicon or a demo
  board yet. Every claim above is from RTL simulation, the gate-level
  netlist simulation in CI, or the reference model.
* **The monitor trades area against the record.** It went from 8 rules to 6
  to pay for the larger record.

## How AI was used

This project was built with an AI coding assistant (Anthropic's Claude, via
Claude Code) throughout. The author set the direction and made the design
decisions: the replay idea, what to build, what to cut, and when to freeze.
The assistant wrote most of the code, tests and documentation under that
direction, investigated the build failures, and ran the simulations. The
project does not rely on trusting that output. Every claim in this write-up
is backed by a test in `tests/` or `test/`, by CI on GitHub, or by the
build logs. The bugs above (two in the model, one in the RTL) were found by tests, not
by inspection.
AI-written code was wrong several times along the way; each time it was
caught by the model–RTL comparison, the replay check or the sign-off tools,
and those cases are recorded in the git history.
