# Demo: 1-Wire, a protocol the chip was not built for

WireSpec has no 1-Wire hardware. There is no 1-Wire block, no open-drain
timing engine, and no presence detector. Everything here is 45 words of
firmware on the general-purpose core, driving pin 0 as open-drain at
standard-speed 1-Wire timing (50 core cycles per µs at 50 MHz). This
walkthrough runs on the full chip RTL under Icarus Verilog. Every number
below comes from `python tools/demo_onewire.py`, and `tests/test_cosim.py`
checks the outcome.

## The setup

The master firmware resets the bus (480 µs low), checks for a presence
pulse, sends Read ROM (`0x33`), and reads the device's family code and five
serial bytes, 48 read slots in all. The device is a reactive model in the
testbench (`test/tb_top.v`, `+ow`). It sees only the wire, and the replay
never sees it.

The firmware has a classic 1-Wire bug. To read a bit, the master pulls the
line low for 6 µs and releases it. A device sending a 0 keeps the line low,
but the spec only promises that it holds the 0 for **15 µs** from the
master's edge. So the master must sample within 15 µs. This firmware waits too
long:

```diff
   setp 0x00            # open the read slot
   dlyi 300             # low for 6 us
   setp 0x01            # release
-  dlyi 951             # BUG: sample ~25 us after the edge
+  dlyi 351             # sample ~13 us after the edge
   in r2
```

Many devices hold a 0 for much longer than 15 µs, so on the bench this
works.

## The bug that passes on the bench

```
=== buggy firmware, device holds a 0 for 45 us ===
record: 58 packets, {'count': 58, 'full': 0, 'stopped': 1}, replay stopped=True
presence pulse seen: yes
device ROM   28 4a 53 e1 0b 00
master read  28 4a 53 e1 0b 00   (recovered from rebuilt registers; never output)
read slots sampled 25.02 .. 25.02 us after the master's own falling edge (from the record alone; spec: within 15 us)
result: CORRECT
```

The bytes never leave the chip. They exist only in `r1`, and the host
recovers them from the rebuilt register file. The line about sample timing
needs no logic analyser. The master's own falling edges are part of the
rebuilt state (pin outputs on every cycle), and the record gives the exact
cycle of every `IN`. So the distance from edge to sample is known exactly:
25.02 µs, against a spec limit of 15. **The record shows the bug even on the
run that passed.**

## The device that breaks it

A device that holds its 0s for 18 µs is still within spec:

```
=== buggy firmware, device holds a 0 for 18 us ===
master read  ff ff ff ff ff ff   (recovered from rebuilt registers; never output)
result: WRONG
first wrong byte: #0, read 0xff, device sent 0x28; lowest wrong bit is bit 0 (sent 0, read 1)
stepping back to the IN that read it, then to the edge that opened its slot:
   step  74019  pc  30 <rbit>     setp 0x00   | r1=0000 r2=0000 r4=0008 r6=0006 ...   <== master pulls the line low (slot opens)
   ...
   step  75271  pc  34            (delay, 1 left)  | r1=0000 r2=0000 ...
   step  75272  pc  34            in r2            | r1=0000 r2=0001 ...  <- read in 0x1   <== read the wrong bit
   step  75273  pc  35            andi r2, 1       | r1=0000 r2=0001 ...
   the pad was sampled 1251 steps = 25.02 us after the falling edge; a device only has to hold a 0 for 15 us
   device trace: it pulled low at the edge and released after 18.00 us, so the sample read the released line
```

Every 0 bit reads as 1. The debugger starts from the first wrong bit, steps
back to the `IN` that read it, then steps back again to the `setp 0x00` that
opened that slot. The gap between them is the diagnosis. The last line is the
only one that uses the device side (the testbench's trace, standing in for
a logic analyser), and it only confirms what the record already showed.

## The fix

```
=== fixed firmware, device holds a 0 for 18 us ===
master read  28 4a 53 e1 0b 00   (recovered from rebuilt registers; never output)
read slots sampled 13.02 .. 13.02 us after the master's own falling edge (from the record alone; spec: within 15 us)
result: CORRECT
```

## It found a bug in the chip, too

On the very first run, before any of the above worked, the replay stopped:

```
Divergence: cycle 27504 pc 8: model wants in, record has in at cycle 7024
```

The program says the presence check happens at cycle 27,504, after the
480 µs reset. The chip did it at 7,024. 24,000 mod 4,096 is 3,518, and
3,518 + 3,500 + 6 = 7,024. The RTL's delay counter was 12 bits, so
`DLYR` with any value above 4,095 ran short. The reference model, the frame
compiler and its Z3 timing proofs all assume 16 bits. No earlier test had used
a delay that long. The counter is now 16 bits, and a dedicated replay program
(`long_delays`) fails on the old RTL and passes on the new. Without replay,
this would have shown up as a 1-Wire device that "doesn't answer" on
silicon, with no clue why.

## Cost

58 record packets of the 64: 48 read-slot samples, the presence check, 8
`TIME` packets for the long gaps of the reset and the command, and `STOP`.
Writes cost nothing: the master's outputs are deterministic, so they are
rebuilt, not recorded. A VCD of every rebuilt cycle, with the device's drive
overlaid, is written to `build/demo_onewire_*.vcd`.
