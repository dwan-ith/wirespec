"""Co-simulate the full Tiny Tapeout top through its host SPI port.

Loads program + rules entirely over the wire, runs the emulator, then reads
status and trace back.  This is the "the real SPI host port and pins" leg of
the verification plan.

Usage: python tools/cosim_top.py examples/i2c_glitch.ws
"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from wirespec import compiler, monitor  # noqa: E402
from wirespec.decoders import Waveform, decode_i2c, decode_spi, decode_uart  # noqa: E402
from wirespec.model import Machine  # noqa: E402

TEST = ROOT / "test"
WSL_ROOT = "/mnt/c/Users/aacer/Documents/JaneStreet-Fab"
IVERILOG = "~/opt/iverilog/usr/bin/iverilog"
VVP = "~/opt/iverilog/usr/bin/vvp"

CTRL = 0x6
RD_STATUS = 0x8 << 20
RD_IMEM = 0x9 << 20
RD_RULE = 0xA << 20
RD_TRACE_LO = 0xB << 20
RD_TRACE_HI = 0xC << 20
RD_TIME = 0xD << 20
TRACE_POP = 0xE << 20


def rule_words(comp):
    """Rule stream in host order.

    Each rule is four 24-bit words; the RTL stores them little-word-first into
    rule_mem[i] = (w0<<72)|(w1<<48)|(w2<<24)|w3, so stream w3,w2,w1,w0 to land
    w0 in the top word (where the valid/stage bits live).
    """
    packed = monitor.pack_rules(comp.rules)
    out = []
    for i in range(0, len(packed), 4):
        out.extend(reversed(packed[i:i + 4]))
    return out


def build_commands(comp, burn):
    words = comp.program.words
    rules = rule_words(comp)
    cmds = [CTRL << 20 | 0x2]                             # reset core+monitor+trace
    cmds.append(0x1 << 20 | (len(words) << 7) | 0)        # SET_IMEM addr 0, count
    cmds.extend(w & 0xFFFFFF for w in words)              # streamed 24-bit words
    rd_imem_index = len(cmds)
    cmds.append(RD_IMEM | 0)                              # readback program word 0
    cmds.append(0x3 << 20 | (len(rules) << 5) | 0)        # SET_RULE ptr 0, count
    cmds.extend(w & 0xFFFFFF for w in rules)              # streamed rule words
    cmds.append(CTRL << 20 | 0x1)                         # run = 1
    for _ in range(burn):
        cmds.append(RD_STATUS)                            # burn cycles while running

    idx = {"rd_imem": rd_imem_index}
    idx["rules"] = len(cmds)
    for n in range(4):
        cmds.append(RD_RULE | n)                          # read back rule 0 words
    idx["st1"] = len(cmds)
    cmds.append(RD_STATUS)
    idx["tlo"] = len(cmds)
    cmds.append(RD_TRACE_LO)
    idx["thi"] = len(cmds)
    cmds.append(RD_TRACE_HI)
    idx["time"] = len(cmds)
    cmds.append(RD_TIME)
    cmds.append(TRACE_POP)
    idx["st2"] = len(cmds)
    cmds.append(RD_STATUS)
    return cmds, idx


def idle_external(comp) -> int:
    ext = 0
    for pin in comp.pins:
        if pin.mode in ("in", "io"):
            ext |= (pin.idle & 1) << pin.index
    return ext


def run_rtl(cmds, ext):
    lines = [f"{c & 0xFFFFFF:06x}" for c in cmds]
    (TEST / "host_cmds.hex").write_text("\n".join(lines) + "\n")
    cmd = (
        f"cd {WSL_ROOT}/test && {IVERILOG} -g2012 -DWS_SIM -I ../src -o /tmp/tb_top.out "
        f"tb_top.v ../src/tt_um_wirespec.v ../src/ws_core.v ../src/ws_mon_rule.v "
        f"../src/ws_monitor.v ../src/ws_trace.v ../src/ws_host.v ../src/ws_rec.v && "
        f"{VVP} /tmp/tb_top.out +ext={ext:02x}"
    )
    out = subprocess.run(["wsl", "-d", "Ubuntu", "--", "bash", "-lc", cmd],
                         capture_output=True, text=True)
    if out.returncode != 0:
        raise RuntimeError(out.stderr or out.stdout)
    resp: list[int] = []
    edges: list[tuple[int, int]] = []
    for line in out.stdout.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "RESP":
            resp.append(int(p[2], 16))
        elif p[0] == "EDGE":
            edges.append((int(p[1]), int(p[2], 16)))
    return resp, edges


def _wave(edges, index, idle):
    return Waveform([(c, (pins >> index) & 1) for c, pins in edges], idle)


def decode_rtl(comp, edges, name):
    pins = {p.name: p for p in comp.pins}
    params = comp.device.params
    if "tx" in pins:
        bit = int(params.get("BIT", 434))
        data = int(params.get("DATA", 0))
        frames = decode_uart(_wave(edges, pins["tx"].index, 1), bit)
        if not frames:
            return "uart", "no frame decoded", False
        f = frames[0]
        return "uart", f"byte=0x{f.byte:02x} stop_ok={f.stop_ok}", (
            f.byte == data and f.stop_ok
        )
    if {"sclk", "mosi", "cs_n"} <= pins.keys():
        data = int(params.get("DATA", 0))
        transfers = decode_spi(
            _wave(edges, pins["sclk"].index, 0),
            _wave(edges, pins["mosi"].index, 0),
            _wave(edges, pins["cs_n"].index, 1),
        )
        words = [w for t in transfers for w in t.words]
        return "spi", "words=" + ",".join(f"0x{w:02x}" for w in words), data in words
    if {"sda", "scl"} <= pins.keys():
        items = decode_i2c(
            _wave(edges, pins["sda"].index, 1),
            _wave(edges, pins["scl"].index, 1),
        )
        kinds = [i.kind for i in items]
        if name == "i2c_start_stop.ws":
            ok = kinds == ["start", "stop"]
        else:
            ok = "start" in kinds
        return "i2c", "items=" + ",".join(kinds), ok
    return "none", "", True


def decode_status(s: int) -> dict:
    return {
        "fault": (s >> 16) & 0xFF,
        "halted": (s >> 15) & 1,
        "run": (s >> 14) & 1,
        "mon_en": (s >> 13) & 1,
        "overflow": (s >> 12) & 1,
        "trace_count": (s >> 6) & 0x3F,
    }


def main() -> int:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "examples/i2c_glitch.ws"
    comp = compiler.compile_file(str(path))
    machine = Machine(comp.program, list(comp.pins), list(comp.rules))
    mdl = machine.run(20000)
    burn = max(4, mdl.cycles // 380 + 2)
    cmds, idx = build_commands(comp, burn)
    resp, edges = run_rtl(cmds, idle_external(comp))
    if len(resp) != len(cmds):
        print(f"expected {len(cmds)} responses, got {len(resp)}")
        return 1

    status = decode_status(resp[idx["st2"]])
    status1 = decode_status(resp[idx["st1"]])
    rules = rule_words(comp)
    trace_cycle = resp[idx["thi"]] & 0xFFFF
    trace_event = (resp[idx["tlo"]] >> 8) & 0xFF

    print(f"example {path.name}")
    print(f"  status {status}")
    print(f"  program word[0] via RD_IMEM = {resp[idx['rd_imem']]:06x} "
          f"(expected {comp.program.words[0]:06x})")
    print(f"  rule0 words = "
          + " ".join(f"{resp[idx['rules'] + n]:06x}" for n in range(4)))
    print(f"  trace front: cycle={trace_cycle} event={trace_event:#04x} "
          f"count {status1['trace_count']}->{status['trace_count']}")

    ok = True

    def fail(msg):
        nonlocal ok
        ok = False
        print(f"  FAIL: {msg}")

    proto, detail, decoded_ok = decode_rtl(comp, edges, path.name)
    print(f"  rtl pin decode ({proto}): {detail}")
    if not edges:
        fail("RTL emitted no pin transitions")
    if not decoded_ok:
        fail("independent decoder rejected the RTL pin trace")

    if resp[idx["rd_imem"]] != (comp.program.words[0] & 0xFFFFFF):
        fail("RD_IMEM mismatch")
    for n in range(4):
        if resp[idx["rules"] + n] != (rules[n] & 0xFFFFFF):
            fail(f"RD_RULE word {n} mismatch")
    if status["trace_count"] != status1["trace_count"] - 1:
        fail("TRACE_POP did not decrement the trace count")
    if mdl.cycles and not (0 < trace_cycle <= mdl.cycles + 8):
        fail(f"trace cycle {trace_cycle} out of range")
    has_fault = bool(status["fault"])
    if path.name == "i2c_glitch.ws":
        if not (status["fault"] & 0x4):
            fail("expected monitor fault bit 2")
    else:
        if has_fault:
            fail(f"unexpected fault {status['fault']:#x}")
    if not status["halted"]:
        fail("core did not halt")
    if status["trace_count"] == 0:
        fail("empty trace")
    print("MATCH" if ok else "MISMATCH")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
