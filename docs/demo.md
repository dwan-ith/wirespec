# Demo: debugging a UART receiver backwards

This walkthrough runs on the full chip RTL (host SPI port, pads, input
synchroniser, recorder) under Icarus Verilog. Every number below comes from
`python tools/demo_uart_rx.py`, and `tests/test_cosim.py` checks the outcome.

## The setup

A device sends `"Jane Street"` to WireSpec over UART (8N1, 100 core cycles per
bit). WireSpec's firmware receives it with a 19-instruction program: wait for the
line to go idle, wait for the start edge, then delay, `IN`, shift, eight
times.

The firmware has a classic bug. After the start edge it waits a short, fixed
time ("skip the edge") instead of half a bit. So it samples each bit just
after the bit's edge, not in the middle:

```diff
   waitp r5, r6, 0      # start bit: falling edge
-  dlyi 10              # BUG: "skip the edge", not half a bit
+  dlyi 50              # move to the middle of the bit
```

The chip has no way to say what it received. The bytes only ever exist in
`r1`, and the firmware never writes them to a pin.

## What the record recovers

After the run, the host reads 111 packets over SPI: 2 `WAIT` and 8 `IN` per
byte, plus `STOP`. From those packets and the program it rebuilds every cycle,
including the register file:

```
=== buggy firmware, sender clock +0.0% ===
received b'Jane Street'   (recovered from rebuilt registers; the chip never output it)
where samples landed within a bit, vs the real line: 0.06 .. 0.06
result: CORRECT
```

With a sender whose clock is exact, the buggy firmware works. Each sample lands
6% of the way into its bit, just after the edge but on the right side of it.
This is the bug that passes on the bench.

```
=== buggy firmware, sender clock -3.0% ===
received b'\x96/\xcfw\xb1@\xa7\x8f\xef\xe6\xaf'
where samples landed within a bit, vs the real line: 0.00 .. 0.97
result: WRONG
```

When the sender's clock is 3% slow, as a real device's clock can be, the bytes
come out as garbage.

## Stepping backwards to the cause

The debugger starts from the step at which the first byte was complete. It
works out which bit is wrong (bit 2 of `'J'`) and steps back through the
record's input history to the `IN` that read it:

```
first wrong byte: #0, got 0x96 expected 0x4a ('J'); lowest wrong bit is bit 2
stepping back from step 1114 (byte complete) to the IN that read bit 2:
   step 606  pc 9  (delay, 2 left)   | r1=0080 r2=0080 r3=0006 ...
   step 607  pc 9  (delay, 1 left)   | r1=0080 r2=0080 r3=0006 ...
   step 608  pc 9  in r2             | r1=0080 r2=0001 r3=0006 ...  <- read in 0x1   <== read the wrong bit
   step 609  pc 10 andi r2, 1        | ...
   step 610  pc 11 shl r2, 7         | ...
   the pad was sampled at step 606; the sender's bit 2 starts at step 609,
   so the sample landed 3 steps early, in the previous bit
```

That is the diagnosis. The sample was taken 3 cycles before the sender began
bit 2, so it read the end of bit 1. Every sample in the buggy run sits next to
an edge. With the fix, the samples sit 0.21 to 0.42 of the way into each bit,
and the same 3% slow sender is received correctly:

```
=== fixed firmware, sender clock -3.0% ===
received b'Jane Street'
where samples landed within a bit, vs the real line: 0.21 .. 0.42
result: CORRECT
```

The line itself (where the sender's edges really were) comes from a logic
analyser on `rx`, which here is the testbench waveform. The record supplies the
other half, which no analyser can see: exactly when the firmware sampled and
what it did with each value.

## What a waveform viewer sees

The demo also writes `build/demo_uart_rx_*.vcd`. It holds every rebuilt cycle
(PC, all registers, flags, pin outputs, each input read) with the real `rx`
line overlaid. Open it in GTKWave or Surfer and step through the run.

## Why this needs a recorder on the chip

A logic analyser shows the wire. It cannot show what the firmware did with
the wire: which cycle it sampled on, which branch it took, what was in its
registers. A debugger on a running chip can show that, but only at a
breakpoint, which stops the protocol and changes its timing. The replay record
needs neither. The run executes at full speed and is examined afterwards,
forwards or backwards, at any cycle.

The record has a cost. Here it is 111 packets of 32 bits for an 11-byte
receive, out of a 128-packet buffer. See [replay.md](replay.md) for the
format, the verification behind "every cycle", and the known limits.
