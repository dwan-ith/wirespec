# Protocols written after the hardware freeze

The RTL was frozen at the git tag `hw-freeze` (commit `8a97a45`, the build
that passed GDS, precheck and the gate-level test). Everything on this page
was written later, as firmware only, and runs on that frozen RTL. That is the
competition's main criterion, "support new protocols after fabrication",
applied to ourselves.

Each protocol has the same three parts:

* **firmware** in WS-24 assembly (in the demo script, `firmware()`);
* **a model leg** (`tests/test_*.py`): the reference model plus a Python twin
  of the other side of the bus, no simulator needed;
* **an RTL leg** (`tests/test_cosim.py`): the frozen RTL in Icarus with a
  Verilog model of the other side in `test/tb_top.v`. The host reads the
  replay record back over SPI and every claim is checked from the record.

The 1-Wire, I²C and SPI demos also have a bug that only shows under some
conditions, and the debugger finds it by stepping back from the symptom. In each case the other
side of the bus is a testbench model the replay never sees.

| Protocol | Chip role | Pins | Words | Record | Bug the record finds |
|---|---|---|---|---|---|
| 1-Wire ([onewire.md](onewire.md)) | controller | 0 (open-drain) | 45 | 58 / 64 | samples a read slot at 25 µs, the spec allows 15 |
| I²C (below) | target at 0x50 | 0 SCL, 1 SDA (open-drain) | 51 | 50 / 64 | ends a clock stretch before setting SDA: a STOP inside the byte |
| SPI mode 0 (below) | target | 0 SCLK, 1 MOSI, 2 CS_N in; 3 MISO out | 40 / 42 | 43 / 64 | sets the first reply bit after the controller sampled it at 1.8 MHz |
| Low-speed USB mouse (below) | complete device | 0 D−, 1 D+ | 252 + data | 256, then full | no planted bug; enumerates, and survives lost and corrupted packets |
| 10BASE-T Ethernet (below) | station: ARP and ping | 0 in; 2, 3 out | 244 + data | 325, streamed | no planted bug; needs the shifters added after the freeze |
| Low-speed USB, minimal (below) | device endpoint | 0 D−, 1 D+ | 63 | 55 / 64 | no planted bug; the record shows where in each bit it sampled |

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

## Low-speed USB mouse, enumeration included

`python tools/demo_usb_mouse.py`

This is the whole device side of low-speed USB in 252 instructions. The chip has
no USB hardware; its firmware does all of this on the chip, as the bits go past:

* **clock recovery**: it re-times itself on every edge, so nothing accumulates
  over the 100 or so bits of a SETUP data packet;
* **line coding**: NRZI, bit stuffing and unstuffing, SYNC, end-of-packet;
* **CRC5 and CRC16**, both ways, one bit per bit time. It also works out the CRC5
  of the tokens it answers when the host gives it an address;
* **transactions**: SETUP, IN and OUT, DATA0/DATA1 toggles, ACK, NAK, STALL, and
  sending again when an ACK is lost;
* **control requests**: device, configuration and HID report descriptors,
  GET_STATUS, SET_ADDRESS, and accepting SET_CONFIGURATION, SET_IDLE and
  SET_PROTOCOL;
* **bus reset**, told apart from a keep-alive by its length.

The motion in each report comes from the host mailbox, so the RP2350 on the demo
board can steer the pointer; with nothing to report the endpoint answers NAK.

The other end is a USB host in Python (`Bus`) that reacts to what the device
sends. It enumerates the chip in the order Linux does. The same waveform then
drives the RTL:

```
enumerated: True; 36 packets sent by the device, all with good CRC and stuffing; turnaround 2.29 to 3.37 bit times (USB allows 2 to 6.5)
the RTL's pads over the same 169700 cycles: identical, edge for edge
```

`tests/test_usb_mouse.py` also covers a host clock 1.5% fast and slow, six
addresses, corrupted SETUP bits (the device must stay silent until the host tries
again), a lost ACK, NAK, STALL, odd and oversized requests, and ten resets in a
row. Bits are sent at a steady 33 cycles, 1.0% fast; USB allows 1.5%.

**What is not proven.** The host is a model: no real PC has enumerated it, and the pads'
electrical behaviour on a USB cable is untested. A board would need the 1.5 kΩ
pull-up on D− that marks a low-speed device. SET_CONFIGURATION is accepted but GET_CONFIGURATION is answered with
STALL, as are string descriptors. The record holds the first 256 inputs, about
5,300 cycles: the bus reset and the start of the first SETUP.

## 10BASE-T Ethernet: ARP and ping

`python tools/demo_ethernet.py --rtl`

The chip answers `ping` at 10 Mbit/s. It runs from a 40 MHz clock, so half a bit is exactly
two cycles. This demo needs the bit [shifters](isa.md#shifters), which are not in the
`hw-freeze` hardware. They only move bits; everything that makes it Ethernet
is firmware:

* **receive**: RX samples the line on every cycle into memory, four samples to a
  bit. Afterwards the program goes through them, finds the preamble and start
  delimiter, and undoes the Manchester code;
* **bit recovery**: each bit is decided by a majority of its four samples, and
  the edges seen steer an estimate of the phase through a 1/8 filter. The estimate moves
  the sampling by a cycle when the clocks have drifted, and settles ties;
* **CRC-32**, checked on receive and generated on send. It also finds where the
  frame ends;
* **ARP and ICMP echo** for its own MAC and IP address, by moving words inside
  the received frame and fixing the ICMP checksum;
* **send**: 32 cycles for each byte, in which the program looks up the Manchester code of
  the next one. The frame ends with the 300 ns pulse, and a 100 ns link pulse
  goes out every 16 ms while idle.

```
ARP reply: 64 bytes, CRC good, 1555 us after the request
ping reply: 78 bytes, CRC good, 1859 us after the request
RTL: 1975 changes on the transmit pair, the same as the model on every cycle
record: 325 packets streamed out, overflow 0; rebuilds 155067 cycles
```

The PC at the other end is [`wirespec/ethernet.py`](../wirespec/ethernet.py). It
decodes from edge times and checks the CRC with zlib. Over 1,500 pings with edges
moved at random by up to 3, 8 or 12 ns, and clocks up to 200 ppm apart, 3 were lost.
`tests/test_ethernet.py` also covers corrupted frames, frames for others, frames too
long for the buffer, every kind of padding, and the checksum's carry.

**Limits.** Frames up to 78 bytes, which is what Windows `ping` sends (Linux:
`ping -s 32`); longer ones are ignored. It is deaf from the end of a request until its
reply is out, about 2 ms, and does not look for collisions, so it needs a switch port. IP options and
fragments are not handled. The pins cannot drive a cable: a board needs a
transformer with a driver, and a line receiver with squelch. None of
this has been tried on a real network.

## Low-speed USB, minimal endpoint

`python tools/demo_usb.py`

Low-speed USB sends 1.5 Mbit/s of bit-stuffed NRZI on two wires. A bit lasts
33.33 core cycles, and the chip has no USB hardware. The firmware is the
interrupt endpoint of a mouse at address 5, endpoint 1. On each packet it:

1. waits for the first K of SYNC and times its samples from that edge, so
   every packet re-synchronises it;
2. samples 24 bits in mid-bit, undoes NRZI, and compares PID, address,
   endpoint and CRC5 with the IN token it answers. It ignores any other
   packet and re-arms on that packet's end-of-packet (EOP);
3. takes the bus 3.2 bit times after the token ends (USB allows 2 to 6.5) and
   sends SYNC, DATA0, a 3-byte report, CRC16 and EOP, 33 cycles per bit on
   every path through the loop, including where it reloads its shift register.

The testbench host sends a keep-alive, a token for another device, a token
for this one, and an ACK. The chip answers only the third. The reply is
decoded from the pads by [`wirespec/usb.py`](../wirespec/usb.py), which works
from run lengths and checks SYNC, stuffing, PID, CRC16 and EOP. It is itself
tested against the two packets that open every USB enumeration. The exchange
also works with the host clock 1.5% fast or slow.

```
reply on the pads: DATA0 01 05 fb, CRC16 good, 3.21 bit times after the token (USB allows 2 to 6.5)
from the record alone, assuming a nominal host clock:
  packet 1: 12 samples, at 0.38 .. 0.49 of a bit (0.5 = middle)
  packet 2: 24 samples, at 0.38 .. 0.58 of a bit (0.5 = middle)
```

**What the chip does and what the host tool does.** The chip does the timing,
clock recovery per packet, NRZI in both directions, token matching and bus
turnaround. The reply's bit stuffing and CRC16, and the CRC5 it expects, are
worked out when the program is built and loaded as constants, so a new report
means loading new constants.

**Not a full USB device.** There is no enumeration, so a PC would not
recognise it: the address is a constant, the PID is always DATA0 (a real
endpoint alternates DATA0 and DATA1), and the ACK is not checked. The mouse
above does all of that. The reply
runs at 1.515 Mbit/s, 1.0% fast, inside the ±1.5% low-speed allows. It was
written for 64 words of instruction memory and uses 63.

## Limits

* The on-chip record holds 64 entries, and each `waitp` or `in` uses one. A
  one-byte I²C read uses 50 entries. A register-pointer write followed by a
  repeated-start read needs about 78, so it does not fit in one recording.
  The firmware itself fits easily; only the replay window is limited.
* IMEM is 64 words. These demos use 40–63.
* These targets answer one fixed transaction shape. They are demonstrations
  of the chip and the debugger, not complete I²C, SPI or USB device stacks.
