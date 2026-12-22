"""Host-side protocol for the WireSpec SPI port: command words and decoding.

One implementation, used three ways:

* the RTL co-simulations (``tools/cosim_replay.py`` and the demos) drive
  ``test/tb_top.v`` with exactly these command streams, so the stream is
  checked against the RTL on every test run;
* ``python -m wirespec cmds`` writes the stream to a file;
* the RP2350 loader on the demo board (``tools/rp2350/wirespec_loader.py``)
  copies this file to the board and sends the same words over its SPI pins.

It deliberately uses only what MicroPython supports: no imports, no type
annotations, no dataclasses.  See docs/isa.md for the command table.
"""

SET_IMEM = 0x1
RD_REC = 0x2
SET_RULE = 0x3
RD_REC_STAT = 0x4
WR_DATA = 0x5
CTRL = 0x6
FORCE = 0x7
RD_STATUS = 0x8
RD_IMEM = 0x9
RD_RULE = 0xA
RD_TIME = 0xD

CTRL_RUN = 0x01
CTRL_RESET = 0x02
CTRL_MON_CLEAR = 0x04
CTRL_MON_LOCK = 0x10
CTRL_STREAM = 0x20      # send the record out live (see docs/replay.md)

REC_DEPTH = 256         # record entries on the chip (two 256x16 SRAM macros)
IMEM_WORDS = 512
SPI_CLOCKS = 4 + 48 * 8 + 6   # chip clocks per transaction in test/tb_top.v


def cmd(op, arg=0):
    return ((op & 0xF) << 20) | (arg & 0xFFFFF)


def load_commands(words):
    """Reset the core and recorder, then stream the program into IMEM."""
    if len(words) > IMEM_WORDS:
        raise ValueError("program is %d words, the chip holds %d" % (len(words), IMEM_WORDS))
    out = [cmd(CTRL, CTRL_RESET), cmd(SET_IMEM, len(words) << 7)]
    out.extend(w & 0xFFFFFF for w in words)
    return out


def record_read_commands(depth=REC_DEPTH):
    """RD_REC_STAT, then the low and high half of every record entry."""
    out = [cmd(RD_REC_STAT)]
    for i in range(depth):
        out.append(cmd(RD_REC, i))
        out.append(cmd(RD_REC, (1 << 15) | i))
    return out


def build_commands(words, budget, host_values, mailbox=0x1234, depth=REC_DEPTH, stream=False):
    """Load, run for about ``budget`` chip cycles, then read the record back.

    ``depth`` limits how many record entries are read back (a simulation runs
    faster with fewer).  Returns (commands, index of the RD_REC_STAT response).  While the program
    runs, the host either polls RD_STATUS or, if ``host_values`` is given,
    writes them to the mailbox in turn so HOST reads see changing data.
    """
    out = load_commands(words)
    out.append(cmd(WR_DATA, mailbox))
    out.append(cmd(CTRL, CTRL_RUN | (CTRL_STREAM if stream else 0)))
    burns = budget // SPI_CLOCKS + 4
    for i in range(burns):
        if host_values and i % 2 == 0:
            out.append(cmd(WR_DATA, host_values[(i // 2) % len(host_values)]))
        else:
            out.append(cmd(RD_STATUS))
    if stream:      # let the last packets out: up to 19 clocks each
        out.extend([cmd(RD_STATUS)] * (19 * REC_DEPTH // SPI_CLOCKS + 1))
    stat = len(out)
    out.extend([cmd(RD_REC_STAT)] if stream else record_read_commands(depth))
    return out, stat


def parse_status(word):
    """RD_STATUS response -> dict."""
    return {
        "fault": (word >> 16) & 0xFF,
        "halted": (word >> 15) & 1,
        "run": (word >> 14) & 1,
        "monitor_on": (word >> 13) & 1,
        "record_full": (word >> 12) & 1,
        "lock": word & 1,
    }


def parse_rec_stat(word):
    return {"count": word & 0x7FF, "full": (word >> 22) & 1, "stopped": (word >> 23) & 1}


def read_record(resp, stat_idx):
    """Responses to record_read_commands() (starting at ``stat_idx``) ->
    (32-bit record words, RD_REC_STAT fields)."""
    info = parse_rec_stat(resp[stat_idx])
    words = []
    n = min(info["count"], REC_DEPTH)
    if stat_idx + 1 + 2 * n > len(resp):
        raise ValueError("the record has %d entries but fewer were read" % n)
    for i in range(n):
        lo = resp[stat_idx + 1 + 2 * i] & 0xFFFF
        hi = resp[stat_idx + 2 + 2 * i] & 0xFFFF
        words.append((hi << 16) | lo)
    return words, info
