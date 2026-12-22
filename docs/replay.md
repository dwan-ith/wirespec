# Replay recorder

WireSpec records everything its core reads from outside the chip. From that
record, the program, and the reference model, the host rebuilds **every cycle
the chip executed**: PC, all eight registers, flags, pin outputs, and delay
and wait state. The same record also checks the silicon against the model:
each packet carries the cycle (and, where it applies, the PC) at which the
chip took the input, and replay must arrive at exactly the same place.

This is the hardware half of a time-travel debugger for protocol firmware.
Firmware for a protocol the chip was never designed for can be debugged
against a real device by stepping backwards from the failure.

## Why a small record is enough

The WS-24 core is deterministic. Instructions take a fixed number of cycles,
there are no interrupts, and the program is fixed while the core runs. After
reset, the only things that can make two runs differ are:

| Source | Instruction | Recorded as |
|---|---|---|
| pin samples | `IN` | `IN` packet: value + PC |
| host mailbox | `HOST` | `HOST` packet: 16-bit data |
| words from the receive shifter | `RX` | `RX` packet: the word, on the cycle it was taken |
| when a pin wait ends, and whether it timed out | `WAITP` | `WAIT` packet: matched flag + PC, on the cycle it retired |
| why and when the core stopped | `HALT`, fault, monitor halt | `STOP` packet: fault bits + PC |

Everything else, including branches, delays, calls and pin outputs, follows
from those. This is the same idea as the `rr` debugger, which records only a
process's nondeterministic inputs. Branch outcomes do not need to be recorded.

## Packet format

Each packet is 32 bits:

```
[31:29] kind      1 IN, 2 HOST, 3 WAIT, 4 RX, 6 TIME, 7 STOP
[28:16] dt        core cycles since the previous packet (13 bits)
[15:0]  payload   IN   {pc[7:0], value[7:0]}
                  HOST data[15:0]
                  RX   data[15:0]
                  WAIT {pc[7:0], 7'b0, matched}
                  STOP {pc[7:0], fault[7:0]}
```

- `dt` counts only cycles on which the core executed. Cycles where the host
  has paused the core (`run` = 0) are invisible to both the record and the
  replay.
- If 8191 cycles pass with no input, the recorder writes a `TIME` packet with
  `dt` = 8191 and starts counting again, so long delays never overflow `dt`.
- `STOP` is written once, on the first clock the core is stopped. Its `dt`
  makes the total cycle count exact.
- Recording starts at reset, so the starting state is known: registers zero and
  the program as loaded. When the buffer is full the recorder stops writing and
  sets `full`. Replay then rebuilds the run exactly up to the last input it has
  and reports that the record was truncated.

The encoder is defined in software (`wirespec.replay.encode`) and must produce
exactly what `src/ws_rec.v` writes.

## Live stream

The buffer holds 256 packets. By default recording stops when it is full, and
the host reads it over SPI afterwards. If the host sets `CTRL` bit 5 when it
starts the core, the buffer becomes a FIFO instead and packets leave the chip
while the program runs:

| Pin | Signal |
|---|---|
| `uo[7:4]` | four bits of the packet, most significant nibble first |
| `uo[2]` | strobe: data is valid from one clock before its rising edge to one after |

A packet is eight nibbles of two clocks, and takes 18 or 19 clocks. A program can
therefore run for any length of time and every cycle of it can be rebuilt, as
long as it averages no more than one input per 19 cycles; the FIFO absorbs
bursts of 256. If it does overflow, `full` is set and recording ends there, so
the packets that came out never have a hole in them. While streaming, these
pins do not show the heartbeat and fault bits.

The receiving side on the demo board (a PIO program that samples on the strobe)
is not written yet. In simulation the testbench plays that part.

## Host interface

| Op | Name | Argument / response |
|---|---|---|
| `2` | `RD_REC` | `arg[9:0]` packet index; `arg[15]` selects the high (1) or low (0) 16 bits |
| `4` | `RD_REC_STAT` | `{stopped, full, 11'b0, count[10:0]}` |
| `6` | `CTRL` bit 4 | monitor lock (sticky until chip reset) |

The record is cleared by the host's core reset (`CTRL` bit 1).

## Replay

`wirespec.replay.replay(program, packets)` runs the reference model with its
input hooks (`_read_in`, `_read_host`, `_wait_initial`, `_wait_poll`) fed from
the record instead of from pins. It raises `Divergence` when:

- the model reaches an input on a different cycle or at a different PC from the
  chip;
- the model needs a kind of input the record doesn't have at that point;
- the model's `WAITP` would time out but the record shows no outcome;
- the chip stopped at a different PC, with different fault bits, or at a
  different cycle from the model;
- a reserved bit is set.

## Verification

| Check | What it shows | Where |
|---|---|---|
| RTL replay exactness | The rebuilt state equals the RTL's real state on **every** cycle, with seeded random pin stimulus and mailbox writes during the run that the replay never sees. Covers `IN`, `HOST`, all three `WAITP` outcomes (immediate, after waiting, timeout), runs of more than 8191 cycles (`TIME` packets), `DLYR` delays longer than 4095 cycles, and a full buffer (exact prefix). | `tools/cosim_replay.py`, `tests/test_cosim.py` |
| Random programs | Programs over the whole instruction set, with random pins and mailbox writes, streamed live: the full state, both shifters included, matches on every cycle. One seed in three is hostile code that ends in faults. | `tools/fuzz_core.py`, `tests/test_cosim.py` |
| Model replay exactness | The same property on the model, 8 seeds × 3 programs | `tests/test_replay.py` |
| Fault detection | Each single corruption of a record (payload and `dt` bit flips, dropped packets) is caught, either as a divergence or as rebuilt state that differs from the run. 564 corruptions across 3 programs, none missed. | `tests/test_replay.py` |
| Corrupted RTL record | Flipping one bit of a real record read back from the RTL is caught | `tests/test_cosim.py` |
| Monitor lock | Once the host sets the lock, firmware `MON 0` / `MON 2` can neither disable the monitor nor clear it. Checked over SPI. | `tests/test_cosim.py` |

### Bugs the replay check has already found

1. **`ADDI` carry.** The RTL sets C to the carry out of bit 15 (for example,
   `ADDI r, -1` sets C unless r was 0). The Python model computed the add as
   signed and cleared C. The old co-simulation compared only PC, pins and
   faults, so it never saw this. Replay compares the full state and found it
   on the first run. The model now matches the RTL.
2. **`WAITP` retire cycle.** When a wait ended by match, the RTL advanced the
   PC on the matching cycle, but the model re-executed `WAITP` one cycle
   later. No earlier test used a `WAITP` that actually waited. The model now
   matches the RTL.
3. **Format hole.** An early fault-injection run found that flipping a
   reserved bit of a `WAIT` packet went unnoticed. Replay now rejects it.
4. **`DLYR` truncated to 12 bits.** The RTL delay counter was 12 bits, so
   `DLYR` with a register above 4095 ran short on silicon (24,000 cycles became
   3,518). The model, the frame compiler and its Z3 timing proofs all assume a
   16-bit delay. Every earlier test used short delays. The 1-Wire demo's 480 us
   bus reset was the first long one, and the replay diverged on its first run
   (record: presence read at cycle 7,024; program: 27,504). This time the RTL
   was wrong: the counter is now 16 bits, and the `long_delays` replay program
   in `tools/cosim_replay.py` fails on the old RTL and passes on the new.
5. **`SHL` zero flag.** The RTL compared the shifted value with zero before
   cutting it to 16 bits, so a shift that pushed every set bit out left Z
   clear. Random programs found it on the first run that lasted; the frozen
   chip has this bug too.

## Known limits (honest list)

- Without the live stream, the buffer holds the first 256 packets of a run and
  then stops. It cannot wrap and keep only the latest part: the program's data
  memory is part of the state, so a checkpoint would have to include it.
- Pins the firmware never reads are not in the record, because they cannot
  affect execution. (The older 32-entry edge-trace FIFO that captured them was
  removed to make room at 8x4; see the README status.)
- Exactness is shown by simulation, not formally. The full state is compared
  on the RTL; on the gate-level netlist only the output pin is compared, for
  one program.
