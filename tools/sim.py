"""Run the Icarus Verilog testbenches in test/ from Python, on any OS.

Uses ``iverilog`` and ``vvp`` from PATH (Linux, macOS, or Windows with a
native install).  Override them with ``WIRESPEC_IVERILOG`` / ``WIRESPEC_VVP``.
On Windows without a native install it falls back to WSL; the distribution
is ``WIRESPEC_WSL_DISTRO`` (default: WSL's default distribution), and
``~/opt/iverilog/usr/bin`` is searched before PATH inside it.

Every co-simulation tool goes through ``run()``, so there are no machine-specific
paths anywhere else.
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TEST = ROOT / "test"

# Full-chip sources, in the order the testbenches expect.
# Paths with a "/" are relative to test/; the IHP SRAM behavioural model
# backs the record and program memories.
TOP_SOURCES = ["tt_um_wirespec.v", "ws_core.v", "ws_mon_rule.v", "ws_monitor.v",
               "ws_host.v", "ws_rec.v",
               "sram_model/RM_IHPSG13_1P_256x16_c2_bm_bist.v",
               "sram_model/RM_IHPSG13_1P_512x16_c2_bm_bist.v",
               "sram_model/RM_IHPSG13_1P_core_behavioral_bm_bist.v"]
DEFINES = ["-DWS_SIM", "-DSIM", "-DFUNCTIONAL"]


def _native() -> tuple[str, str] | None:
    iv = os.environ.get("WIRESPEC_IVERILOG") or shutil.which("iverilog")
    vvp = os.environ.get("WIRESPEC_VVP") or shutil.which("vvp")
    return (iv, vvp) if iv and vvp else None


def _use_wsl() -> bool:
    return sys.platform == "win32" and shutil.which("wsl") is not None


def available() -> bool:
    """True when RTL simulation can run on this machine."""
    return _native() is not None or _use_wsl()


def _wsl_path(p: Path) -> str:
    s = str(p.resolve())
    return f"/mnt/{s[0].lower()}{s[2:]}".replace("\\", "/")


def run(tb: str, sources: list[str], plusargs: list[str] | None = None,
        name: str = "tb") -> subprocess.CompletedProcess:
    """Compile ``test/<tb>`` with ``src/<sources>`` and run it from ``test/``.

    Returns the finished process (``.stdout`` holds the testbench output).
    Raises RuntimeError if compilation or simulation fails.
    """
    plusargs = plusargs or []
    srcs = [s if "/" in s else f"../src/{s}" for s in sources]
    native = _native()
    if native:
        iverilog, vvp = native
        with tempfile.TemporaryDirectory() as tmp:
            out = str(Path(tmp) / f"{name}.vvp")
            comp = subprocess.run([iverilog, "-g2012", *DEFINES, "-I", "../src", "-o", out, tb, *srcs],
                                  cwd=TEST, capture_output=True, text=True)
            if comp.returncode != 0:
                raise RuntimeError(comp.stderr or comp.stdout)
            proc = subprocess.run([vvp, "-n", out, *plusargs], cwd=TEST,
                                  capture_output=True, text=True)
    elif _use_wsl():
        out = f"/tmp/wirespec_{name}_{os.getpid()}.vvp"
        cmd = (f"PATH=$HOME/opt/iverilog/usr/bin:$PATH; cd '{_wsl_path(TEST)}' && "
               f"iverilog -g2012 {' '.join(DEFINES)} -I ../src -o {out} {tb} {' '.join(srcs)} && "
               f"vvp -n {out} {' '.join(plusargs)}; rc=$?; rm -f {out}; exit $rc")
        distro = os.environ.get("WIRESPEC_WSL_DISTRO")
        args = ["wsl"] + (["-d", distro] if distro else []) + ["--exec", "bash", "-lc", cmd]
        proc = subprocess.run(args, capture_output=True, text=True)
    else:
        raise RuntimeError("Icarus Verilog not found: install iverilog and vvp, "
                           "or set WIRESPEC_IVERILOG / WIRESPEC_VVP")
    if proc.returncode != 0:
        raise RuntimeError((proc.stderr or proc.stdout)[-2000:])
    return proc
