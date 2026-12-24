## How it works

WireSpec is a reprogrammable protocol emulator. A small deterministic 24-bit
processor (WS-24) drives eight bidirectional protocol pins from firmware loaded
over SPI, so the protocol it speaks is set by software, not by fixed logic.
Every instruction takes a fixed number of clocks (one, or two for memory
access) except explicit delays and waits, so the firmware controls pin timing
to the cycle. Two shifters send a word on a pin and sample a pin at a set rate
while the program does something else. Program and data share a 512-word SRAM. Pins can be push-pull or
open-drain. External pin inputs pass through a two-flop synchroniser.

Two blocks watch the processor:

- **Replay recorder.** It records every value the processor reads from outside
  the chip: pin samples, words from the receive shifter, host mailbox reads,
  and how each pin wait ended, with the cycle of each. It keeps 256 of them in
  SRAM or streams them off the chip while the program runs. From this record and the program, the
  host rebuilds every cycle the chip executed, including registers, flags and
  pins. The rebuilt run must also match the reference model, which checks the
  silicon against it.
- **Contract monitor.** Six programmable timing rules (edge within a window,
  level hold, level at end) check the pins every cycle and latch the first
  violation. The host can lock the monitor so firmware cannot disable it or
  clear a fault.

## How to test

Use the demo board microcontroller as the SPI host (mode 0, MSB first, active
low chip select). Each transaction is 24 command bits followed by 24 response
bits.

1. `CTRL` reset (`0x600002`).
2. `SET_IMEM` (`0x1` in bits 23:20, word count in bits 19:7), then stream the
   24-bit program words.
3. Optionally `SET_RULE` to load monitor rules, and `CTRL` bit 4 to lock the
   monitor.
4. `CTRL` run (`0x600001`). The protocol pins `uio[7:0]` now follow the
   firmware.
5. Read `RD_STATUS` (`0x8`) for halt and fault bits, and `RD_REC_STAT` (`0x4`) /
   `RD_REC` (`0x2`) for the replay record. Then rebuild the run with
   `python -m wirespec replay` in the repository.

`tools/rp2350/wirespec_loader.py` does steps 1, 2, 4 and 5 from the demo
board's MicroPython. The instruction set, the toolchain and the full host
command table are in `docs/isa.md` in the repository.

`uo[1]` shows run, `uo[2]` a heartbeat, `uo[3]` any fault, and `uo[7:4]` the
fault bits. With `CTRL` bit 5 set, `uo[7:4]` and `uo[2]` carry the record
instead, four bits at a time and a strobe.

## External hardware

Pull-up resistors on any pins used as open-drain (for example I2C SDA/SCL), and
whatever the firmware talks to. USB, CAN and Ethernet also need their line
drivers or transceivers, and the Ethernet program needs a 40 MHz clock in place of
50 MHz. The clock and the SPI host are the demo board's microcontroller.
