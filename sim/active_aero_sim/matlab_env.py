"""Where MATLAB and the DRS workbench live, on Windows, macOS or Linux, and how to run them headless.

Shared by the pit wall's MATLAB check (lapsim_matlab.py), scripts/matlab_sims.py and
scripts/drs_study.py, so every entry point finds the same MATLAB and behaves the same on every OS.

  * MATLAB: $MATLAB_EXE if set, else the newest release in the standard install folder
    (C:\\Program Files\\MATLAB\\R20xxx on Windows, /Applications/MATLAB_R20xxx.app on macOS,
    /usr/local/MATLAB/R20xxx on Linux), else `matlab` on PATH. Run with `-batch` (no window,
    waits for the script, works the same on all three).
  * Workbench: Lap sim/drs_workbench (gitignored: GPL MATLAB code plus licensed tire data, shared
    inside the team as a zip by `aero.py matlab pack` / `install`).
  * Team workbench configs: config/workbench/*.json (tracked: numbers only).
"""
from __future__ import annotations

import contextlib
import csv
import glob
import io
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WORKBENCH = ROOT / "Lap sim" / "drs_workbench"
RUNNER = ROOT / "scripts" / "matlab"
TEAM_CONFIGS = ROOT / "config" / "workbench"
CURRENT_CONFIG = TEAM_CONFIGS / "team-aoa-2026-11-29.json"  # kr27-02AERO-dec: the team's current aero map
REFERENCE_LAPS = TEAM_CONFIGS / "reference_laps.json"       # what a working install must reproduce
GB_PER_WORKER = 2.0  # one headless MATLAB running a workbench lap peaks around 1.5-2 GB


def _release(path: str) -> str:
    m = re.search(r"R(\d{4}[ab])", path)
    return m.group(0) if m else ""


def find_matlab(env=os.environ, platform: str = sys.platform, globber=glob.glob, which=shutil.which) -> str | None:
    """Path to the MATLAB launcher, newest release first. None when there is none."""
    if env.get("MATLAB_EXE"):
        return env["MATLAB_EXE"]
    if platform == "win32":
        bases = {env.get("ProgramFiles", r"C:\Program Files"), r"C:\Program Files"}
        patterns = [os.path.join(b, "MATLAB", "R*", "bin", "matlab.exe") for b in sorted(bases)]
    elif platform == "darwin":
        patterns = ["/Applications/MATLAB_R*.app/bin/matlab"]
    else:
        patterns = ["/usr/local/MATLAB/R*/bin/matlab", "/opt/MATLAB/R*/bin/matlab"]
    hits = sorted({h for p in patterns for h in globber(p)}, key=_release)
    return hits[-1] if hits else which("matlab")


def matlab_release(exe: str | None) -> str:
    """'R2026b' from the install path (no MATLAB start-up needed); '' when the path doesn't say."""
    return _release(exe or "")


def mq(path) -> str:
    """A path as a MATLAB char literal. Forward slashes work in MATLAB on every OS."""
    return "'" + str(path).replace("\\", "/").replace("'", "''") + "'"


def batch_command(script: str, exe: str | None = None) -> list[str]:
    exe = exe or find_matlab()
    if not exe:
        raise RuntimeError("MATLAB not found. Install it, or set MATLAB_EXE to the full path of matlab(.exe).")
    return [exe, "-batch", script]


def workbench_paths_script() -> str:
    return f"addpath({mq(WORKBENCH / 'engine')}); addpath({mq(RUNNER)}); "


def total_ram_gb() -> float | None:
    try:
        if sys.platform == "win32":
            import ctypes

            class MemStatus(ctypes.Structure):
                _fields_ = [("dwLength", ctypes.c_ulong), ("dwMemoryLoad", ctypes.c_ulong),
                            ("ullTotalPhys", ctypes.c_ulonglong), ("ullAvailPhys", ctypes.c_ulonglong),
                            ("ullTotalPageFile", ctypes.c_ulonglong), ("ullAvailPageFile", ctypes.c_ulonglong),
                            ("ullTotalVirtual", ctypes.c_ulonglong), ("ullAvailVirtual", ctypes.c_ulonglong),
                            ("ullAvailExtendedVirtual", ctypes.c_ulonglong)]
            st = MemStatus()
            st.dwLength = ctypes.sizeof(MemStatus)
            ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(st))
            return st.ullTotalPhys / 1024 ** 3
        if sys.platform == "darwin":
            return int(subprocess.run(["sysctl", "-n", "hw.memsize"], capture_output=True, text=True).stdout) / 1024 ** 3
        with open("/proc/meminfo") as f:
            return int(f.readline().split()[1]) / 1024 ** 2
    except (OSError, ValueError, AttributeError):
        return None


def suggested_workers(cpus: int | None = None, ram_gb: float | None = None) -> int:
    """Parallel MATLAB workers this computer can take: leave 2 cores and ~4 GB for everything else."""
    cpus = cpus or os.cpu_count() or 4
    n = max(1, cpus - 2)
    ram_gb = total_ram_gb() if ram_gb is None else ram_gb
    if ram_gb:
        n = min(n, max(1, int((ram_gb - 4) // GB_PER_WORKER)))
    return n


def matlab_ram_gb() -> float | None:
    """Memory held by running MATLAB processes (GB); None when it can't be measured."""
    try:
        if sys.platform == "win32":
            out = subprocess.run(["tasklist", "/FO", "CSV", "/NH"], capture_output=True, text=True, timeout=10).stdout
            kb = 0
            for row in csv.reader(io.StringIO(out)):
                if row and row[0].lower().startswith("matlab"):
                    kb += int(re.sub(r"[^\d]", "", row[-1]) or 0)
            return kb / 1024 ** 2
        out = subprocess.run(["ps", "-axo", "rss=,comm="], capture_output=True, text=True, timeout=5).stdout
        return sum(int(line.split()[0]) for line in out.splitlines() if "MATLAB" in line) / 1024 ** 2
    except (OSError, ValueError, subprocess.SubprocessError):
        return None


@contextlib.contextmanager
def keep_awake():
    """Stop the computer from sleeping while long MATLAB runs are going (screen may still turn off).
    macOS: caffeinate; Windows: SetThreadExecutionState; Linux: systemd-inhibit when present."""
    proc = None
    win = False
    try:
        if sys.platform == "darwin" and shutil.which("caffeinate"):
            proc = subprocess.Popen(["caffeinate", "-i", "-w", str(os.getpid())])
        elif sys.platform == "win32":
            import ctypes
            ES_CONTINUOUS, ES_SYSTEM_REQUIRED = 0x80000000, 0x00000001
            win = bool(ctypes.windll.kernel32.SetThreadExecutionState(ES_CONTINUOUS | ES_SYSTEM_REQUIRED))
        elif shutil.which("systemd-inhibit"):
            proc = subprocess.Popen(["systemd-inhibit", "--what=sleep", "--why=MATLAB lap sims",
                                     "sleep", "infinity"])
    except (OSError, AttributeError):
        proc = None
    try:
        yield
    finally:
        if proc:
            proc.terminate()
        if win:
            import ctypes
            ctypes.windll.kernel32.SetThreadExecutionState(0x80000000)


def availability(base_config: Path = CURRENT_CONFIG) -> tuple[bool, str]:
    if not (WORKBENCH / "engine").is_dir():
        return False, ("MATLAB workbench not found: Lap sim/drs_workbench is not in git. Get the team's "
                       "MATLAB kit zip and run `aero.py matlab install <zip>`.")
    if not base_config.exists():
        return False, f"team workbench config missing: {base_config.relative_to(ROOT)}"
    if not find_matlab():
        return False, "MATLAB not found on this computer (or set MATLAB_EXE)"
    return True, ""
