# Protocols written after the hardware freeze

The RTL was frozen at the git tag `hw-freeze` (commit `8a97a45`, the build
that passed GDS, precheck and the gate-level test). Everything on this page
was written later, as firmware only, and runs on that frozen RTL. That is the
competition's test ("can someone write a brand new program for your chip
after it's been made"), applied to ourselves.

Each protocol has the same three parts:

* **firmware** in WS-24 assembly (in the demo script, `firmware()`);
* **a model leg** (`tests/test_*.py`): the reference model plus a Python twin
  of the other side of the bus, no simulator needed;
* **an RTL leg** (`tests/test_cosim.py`): the frozen RTL in Icarus with a
  Verilog model of the other side in `test/tb_top.v`. The host reads the
  replay record back over SPI and every claim is checked from the record.

Every demo also has a bug that only shows under some conditions, and the
debugger finds it by stepping back from the symptom. In each case the other
side of the bus is a testbench model the replay never sees.

| Protocol | Chip role | Pins | Words | Record | Bug the record finds |
|---|---|---|---|---|---|
| 1-Wire ([onewire.md](onewire.md)) | controller | 0 (open-drain) | 45 | 58 / 64 | samples a read slot at 25 µs, the spec allows 15 |
| I²C (below) | target at 0x50 | 0 SCL, 1 SDA (open-drain) | 51 | 50 / 64 | ends a clock stretch before setting SDA: a STOP inside the byte |
| SPI mode 0 (below) | target | 0 SCLK, 1 MOSI, 2 CS_N in; 3 MISO out | 40 / 42 | 43 / 64 | sets the first reply bit after the controller sampled it at 1.8 MHz |

## I²C target with clock stretching

`python tools/demo_i2c.py`

The chip answers a single-byte read at address 0x50. It watches for START,
shifts in the address on SCL edges, ACKs its own address and stays silent for
any other (the controller sees a NACK). It then holds SCL low (clock
stretching) while it fetches the byte to return from the host mailbox, which
takes 8 µs. After that it shifts the byte out MSB first and reads the
controller's ACK/NACK. The controller runs at 100 kHz and waits out the
stretch.

**The bug.** To end the stretch, the buggy firmware releases SCL and only
then puts bit 7 on SDA. SDA is still low from the ACK. If bit 7 is 1, SDA
rises while SCL is high, which on an I²C bus is a STOP condition in the
middle of a byte. The byte still arrives intact, so a lenient bench passes
it. With a data byte whose bit 7 is 0 (0x42) nothing is visible at all. The
testbench controller checks for bus errors, as many controllers do, and flags
the read of 0xA5.

From the record alone, the host recovers:

* the address the target received (0xA1, from the rebuilt `r4`);
* the byte it fetched while stretching (the `HOST` read is in the record);
* the stretch itself: SCL held low for 8.04 µs, steps 5762..6164;
* by stepping back from the bus error, the `set1 0x01` that released SCL at
  step 6164, followed by the `set1 0x02` that moved SDA five steps later. The
  controller's error and the replay land on the same step.

The fix swaps the two instructions: drive the bit, then release SCL.

## SPI peripheral (mode 0)

`python tools/demo_spi.py`

After CS_N falls, the chip shifts in a command byte on the rising edges of
SCLK. It answers READ ID (0x9F) with 0x5A and READ STATUS (0x05) with 0x00,
one byte shifted out on MISO, and leaves MISO idle for any other command.

A bit-banged target is a CPU racing the clock: after each falling edge it has
half a period to put the next bit on MISO. **The bug** is that the firmware
works out each bit after the edge, and for the first reply bit it also
decodes the command there. At 1 MHz that fits. At 1.79 MHz the first bit is
set 17 steps after the falling edge, but the controller samples 14 steps
after it, so READ ID returns 0xDA. The fixed firmware decodes while SCLK is
still high after the eighth bit, and prepares each bit before its edge.

The demo prints, per reply bit, when MISO was set relative to the falling
edge before it and the sampling edge after it. These are setup margins from
the record alone. Edge times come from the `waitp`s that waited for them. If
a `waitp` found its edge had already passed, the record only bounds that edge,
and the table marks the value (`4+`, or "edge came first") instead of
claiming a number it can't know.

```
bit  MISO set   after fall   before sampling edge
 7   step   755     17 steps      none: edge came first
 6   step   774      8 steps      6
```

## Limits

* The on-chip record holds 64 entries, and each `waitp` or `in` uses one. A
  one-byte I²C read uses 50 entries. A register-pointer write followed by a
  repeated-start read needs about 78, so it does not fit in one recording.
  The firmware itself fits easily; only the replay window is limited.
* IMEM is 64 words. These demos use 40–51.
* These targets answer one fixed transaction shape. They are demonstrations
  of the chip and the debugger, not complete I²C or SPI device stacks.
