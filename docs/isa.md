# WS-24 instruction set and host interface

This is the reference for writing new programs for WireSpec after the chip
is made. The executable definition is the reference model,
[`wirespec/model.py`](../wirespec/model.py). The RTL
([`src/ws_core.v`](../src/ws_core.v)) is checked against it on every cycle
(see [replay.md](replay.md)).

To assemble, list, run on the model, or produce the SPI command stream that
loads a program, use `python -m wirespec` (see [Toolchain](#toolchain) below).

## Machine state

| State | Width | Notes |
|---|---|---|
| `r0`..`r7` | 8 × 16 bits | general purpose, all equal |
| `pc` | 8 bits | code runs from words 0..255 of the memory |
| memory | 512 × 24 bits | SRAM, loaded by the host. Holds the program, and data for `LDW` and `STW` anywhere in it. Not cleared by reset |
| `z`, `c` | 1 bit each | zero and carry/borrow flags |
| call stack | 8 entries | `CALL` beyond 8 or `RET` on empty is a fault |
| `out` | 8 bits | output register for the eight protocol pins |
| `oe` | 8 bits | output enable per pin (1 = the chip drives it) |
| `od` | 8 bits | open-drain per pin (1 = `out` 0 pulls low, `out` 1 releases) |
| cycle | 16 bits (read by `TIME`) | counts core cycles since reset |
| fault | 8 bits, sticky | bit 0 `WAITP` timeout, bit 1 stack, bit 2 monitor, bit 3 illegal op or PC past program |

**Timing.** The core runs one instruction per clock (50 MHz on the demo
board). Every instruction takes exactly one cycle except `LDW` and `STW` (two),
`DLYI n` and `DLYR r` (n cycles), `WAITP` (until its condition, at least one cycle) and
`HALT` (stops). There are no interrupts and no caches, so a program's timing
is fixed by its instructions and the values it reads. That is what makes the
replay record possible.

**Pins.** For pin *i*: if `oe[i]` is 0 the pin is an input. If `oe[i]` is 1
and `od[i]` is 0 the chip drives `out[i]`. If both are 1 the pin is
open-drain: `out[i]` = 0 pulls it low, `out[i]` = 1 releases it to whatever
the outside world (or a pull-up) does. External levels reach the core through
a two-flop synchroniser, so `IN` and `WAITP` see them two cycles late. Levels
the chip itself drives are seen immediately.

## Encoding

Every instruction is 24 bits:

```
[23:18] opcode   [17:15] rd   [14:12] rs   [11:0] imm12
```

`LI` uses `[14:0]` as a 15-bit immediate instead of `rs` and `imm12`.

## Instructions

`a` is `r[rd]`, `b` is `r[rs]`. "Z" means `z` is set when the result is 0.
Flags not listed are unchanged.

| Op | Mnemonic | Effect | Flags | Cycles |
|---:|---|---|---|---|
| 0 | `nop` | nothing | | 1 |
| 1 | `li rd, imm15` | `rd = imm15` (0..32767) | | 1 |
| 2 | `mov rd, rs` | `rd = rs` | | 1 |
| 3 | `add rd, rs` | `rd = rd + rs` | Z, C = carry out of bit 15 | 1 |
| 4 | `sub rd, rs` | `rd = rd - rs` | Z, C = borrow (`rd < rs`) | 1 |
| 5 | `and rd, rs` | `rd &= rs` | Z | 1 |
| 6 | `or rd, rs` | `rd \|= rs` | Z | 1 |
| 7 | `xor rd, rs` | `rd ^= rs` | Z | 1 |
| 8 | `shl rd, n` | `rd <<= n` (n = 0..15) | Z | 1 |
| 9 | `shr rd, n` | `rd >>= n` (logical) | Z | 1 |
| 10 | `addi rd, imm` | `rd += sign_extend(imm12)` | Z, C = carry out of bit 15 | 1 |
| 11 | `andi rd, imm` | `rd &= imm12` (zero-extended) | Z | 1 |
| 12 | `ori rd, imm` | `rd \|= imm12` | Z | 1 |
| 13 | `cmp rd, rs` | compute `rd - rs`, discard | Z, C = borrow | 1 |
| 14 | `jmp label` | `pc = label` | | 1 |
| 15 | `jz label` | jump if `z` | | 1 |
| 16 | `jnz label` | jump if not `z` | | 1 |
| 17 | `jc label` | jump if `c` | | 1 |
| 18 | `call label` | push `pc + 1`, jump | | 1 |
| 19 | `ret` | pop `pc` | | 1 |
| 20 | `setp imm8` | `out = imm8` | | 1 |
| 21 | `setm imm8` | `oe = imm8` | | 1 |
| 22 | `setod imm8` | `od = imm8` | | 1 |
| 32 | `set1 imm8` | `out \|= imm8` | | 1 |
| 33 | `clr1 imm8` | `out &= ~imm8` | | 1 |
| 34 | `tog1 imm8` | `out ^= imm8` | | 1 |
| 35 | `getp rd` | `rd = out` | | 1 |
| 23 | `in rd` | `rd = pins` (8 bits, synchronised) — **recorded** | | 1 |
| 24 | `dlyi n` | wait n cycles in total (n = 1..4095; 0 acts as 1) | | n |
| 25 | `dlyr rd` | wait `rd` cycles in total (1..65535; 0 acts as 1) | | `rd` |
| 26 | `time rd` | `rd` = low 16 bits of the cycle counter | | 1 |
| 27 | `waitp rm, rv, t` | wait until `(pins & rm) == (rv & rm)`, or `t` cycles (`t` = 0: forever). Timeout sets fault bit 0 and continues. The outcome is **recorded** | | ≥ 1 |
| 28 | `emit imm8` | trace marker for the model and tests (no effect on chip state) | | 1 |
| 29 | `mon imm8` | bit 0: 1 enables the monitor, 0 disables it; bit 1: clear failures. Once the host sets the lock, firmware can still enable it but cannot disable or clear it | | 1 |
| 30 | `host rd` | `rd` = 16-bit host mailbox (`WR_DATA`) — **recorded** | | 1 |
| 31 | `halt` | stop; the recorder writes `STOP` | | — |
| 36 | `ldw rd, rs, n` | `rd` = low 16 bits of `mem[(rs + n) & 511]` (n = 0..511, default 0) | | 2 |
| 37 | `stw rd, rs, n` | `mem[(rs + n) & 511] = rd`; the top 8 bits of the word become 0 | | 2 |

`ldw` and `stw` are not recorded: what they read is either part of the program
image or was written by the program itself, so replay rebuilds it. Read only
words that the image covers (reserve room with `.space`) or that the program has
written; the model stops with an error otherwise.

Only `in`, `waitp` and `host` read anything from outside the chip, so they are
the only instructions that produce record packets (plus `TIME` packets in long
gaps and one `STOP`). See [replay.md](replay.md) for the packet format.

A `waitp` that matches retires on the matching cycle; the next instruction
runs on the following cycle. When computing exact timing, remember the
two-cycle input synchroniser.

## Assembly syntax

One instruction or label per line. `#` starts a comment. Numbers are decimal,
`0x` hex or `0b` binary. Registers are `r0`..`r7`. Labels end with `:` and are
used as jump and call targets, or as numbers in `li`, `ldw` and `stw`. `.word a b
...` places data words and `.space n` places n zero words.

```
# toggle pin 0 every 100 cycles, 10 times
        setm 0x01
        li r3, 10
loop:   tog1 0x01        # labels may share a line with an instruction
        dlyi 97          # tog1 + dlyi 97 + addi + jnz = 100 cycles
        addi r3, -1
        jnz loop
        halt
```

## Host interface (SPI)

The host talks to the chip over a mode-0 SPI port on `ui[0]` SCLK,
`ui[1]` MOSI, `ui[2]` CS_N, with MISO on `uo[0]`. Each transaction is 48 bits
with CS low: 24 command bits in, then 24 response bits out, MSB first. The SPI
clock must be at most 1/8 of the chip clock. `[23:20]` is the opcode and
`[19:0]` the argument.

| Op | Name | Argument | Response |
|---|---|---|---|
| `1` | `SET_IMEM` | `addr[6:0]`, `count[19:7]`; then `count` raw 24-bit words, one per transaction. The address counts on through all 512 words | |
| `2` | `RD_REC` | packet index `[9:0]`, `[15]` 0 = low half, 1 = high half | 16 bits of the packet |
| `3` | `SET_RULE` | `ptr[4:0]`, `count[14:5]`; then `count` raw words (`w3, w2, w1, w0` per rule) | |
| `4` | `RD_REC_STAT` | | `{stopped, full, 11'b0, count[10:0]}` |
| `5` | `WR_DATA` | `[15:0]` mailbox value for `host` | |
| `6` | `CTRL` | `[0]` run, `[1]` reset core and recorder, `[2]` clear monitor, `[4]` lock monitor (sticky until chip reset) | |
| `7` | `FORCE` | `[7:0]` pin values, `[8]` enable (bring-up) | |
| `8` | `RD_STATUS` | | `{fault[7:0], halted, run, monitor_on, record_full, 11'b0, lock}` |
| `9` | `RD_IMEM` | address `[8:0]` | memory word. Memory has one port: if the core is running it pauses for two clocks, which its cycle counter and the record do not see |
| `A` | `RD_RULE` | word index `[4:0]` | rule word |
| `D` | `RD_TIME` | | `{cycle[15:0], pc[7:0]}` |

The usual sequence is: `CTRL` reset, `SET_IMEM` plus the words, optional
`WR_DATA`, `CTRL` run, poll `RD_STATUS` until `halted`, then `RD_REC_STAT` and
two `RD_REC` per packet. `python -m wirespec cmds` prints exactly this
stream, and it is the stream the RTL co-simulation and the board loader both
use.

## Toolchain

```
python -m wirespec asm  prog.s -o prog.hex    # assemble (prints a listing with -l)
python -m wirespec dis  prog.hex              # disassemble
python -m wirespec run  prog.s --pins 01      # run on the reference model
python -m wirespec cmds prog.s -o cmds.hex    # host SPI command stream
python -m wirespec replay prog.s record.hex --vcd run.vcd   # rebuild a run from its record
```

On the demo board, [`tools/rp2350/wirespec_loader.py`](../tools/rp2350/wirespec_loader.py)
loads a `.hex`, runs it, and reads the record back.
