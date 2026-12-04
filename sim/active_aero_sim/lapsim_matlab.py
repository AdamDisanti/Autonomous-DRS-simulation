"""Background MATLAB check for the pit wall lap sim: the same inputs on the friend's DRS workbench.

Starts from the team workbench config (config/workbench/team-aoa-2026-11-29.json, decision kr27-02AERO-dec),
swaps in the pit wall's aero map and DRS triggers, and runs the 'active' and
'locked_hd' scenarios through scripts/matlab/run_drs_workbench.m in a headless MATLAB.
One job at a time; slow (MATLAB start-up plus two laps). Only works on a machine with MATLAB and
the (gitignored) workbench folder. Lap times are the workbench's research estimates.

Mapping of the pit wall inputs onto the workbench config:
  * aero: the workbench has one reference area, so LD is re-referenced to the HD area keeping
    CL*A and CD*A (the same thing the team config does by hand for kr27-01AERO-dec).
  * triggers: the LD entry values are set, and every related exit / immediate-HD threshold is
    moved by the same amount, so the config's hysteresis gaps are kept (e.g. throttle entry 30,
    exit 20, abort 20 -> entry 50 gives exit 40, abort 40). lapsim.Controller uses the same gaps.
"""
from __future__ import annotations

import csv
import json
import subprocess
import threading
import time
from dataclasses import asdict
from pathlib import Path

from . import matlab_env
from .lapsim import AeroMode, Triggers
from .matlab_env import ROOT, WORKBENCH, find_matlab, mq

BASE_CONFIG = matlab_env.CURRENT_CONFIG
OUT_ROOT = ROOT / "results" / "drs_workbench" / "pitwall"
REPLAY_ROOT = ROOT / "car_data" / "matlab_simulated"  # the pit wall's "MATLAB sim" run list
EXPORT_FILES = {"lap_trace": "sim_trace.csv", "tire_trace": "tire_trace.csv",
                "suspension_trace": "suspension_trace.csv", "aero_trace": "aero_trace.csv"}
TRACKS = ("autocross", "endurance")

# trigger -> (entry key, keys that move with it)
FAMILIES = {
    "speed_kmh": ("ld_enter_speed_kmh", ["ld_exit_speed_kmh"]),
    "throttle_pct": ("ld_enter_throttle_pct", ["ld_exit_throttle_pct", "immediate_hd_throttle_pct"]),
    "brake_pct": ("ld_enter_max_brake_pct", ["immediate_hd_brake_pct"]),
    "steer_deg": ("ld_enter_max_abs_steer_deg", ["ld_exit_abs_steer_deg", "immediate_hd_abs_steer_deg"]),
}


def matlab_exe() -> str | None:
    return find_matlab()


def availability() -> tuple[bool, str]:
    return matlab_env.availability(BASE_CONFIG)


def run_workbench(cfg_path: Path, out: Path, scenarios=("active", "locked_hd"), timeout_s: float = 1800) -> dict:
    """Run one workbench config headless (scripts/matlab/run_drs_workbench.m) and return
    {scenario: {"lap_time_s", "converged"}}. Output files land in out/<scenario>/, log in out/matlab.log."""
    out.mkdir(parents=True, exist_ok=True)
    cell = "{" + ",".join(f"'{s}'" for s in scenarios) + "}"
    script = (matlab_env.workbench_paths_script() +
              f"run_drs_workbench({mq(WORKBENCH)}, {mq(cfg_path)}, {mq(out)}, {cell});")
    with (out / "matlab.log").open("w") as log:
        proc = subprocess.run(matlab_env.batch_command(script), cwd=ROOT, stdout=log,
                              stderr=subprocess.STDOUT, timeout=timeout_s)
    summary = out / "summary.json"
    if proc.returncode != 0 or not summary.exists():
        tail = (out / "matlab.log").read_text(errors="replace").strip().splitlines()[-6:]
        raise RuntimeError("MATLAB failed: " + " | ".join(tail))
    data = json.loads(summary.read_text())
    data = data if isinstance(data, list) else [data]
    return {d["scenario"]: {"lap_time_s": d["lap_time_s"], "converged": bool(d["converged"])} for d in data}


def build_config(base: dict, hd: AeroMode, ld: AeroMode, trig: Triggers, track: str) -> dict:
    cfg = json.loads(json.dumps(base))
    cfg["name"] = f"Pit wall lap-sim check ({track})"
    cfg["track"] = track
    aero = cfg["aero"]
    a = hd.area_m2
    aero["area_m2"] = a
    aero["provenance"] = "Pit wall inputs (user-entered); LD re-referenced to the HD area keeping CL*A and CD*A."
    aero["modes"]["HD"].update(cl_down=hd.cl, cd=hd.cd, front_fraction=hd.front_pct / 100)
    aero["modes"]["LD"].update(cl_down=ld.cl * ld.area_m2 / a, cd=ld.cd * ld.area_m2 / a,
                               front_fraction=ld.front_pct / 100)
    th = cfg["thresholds"]
    for attr, (entry, followers) in FAMILIES.items():
        new = float(getattr(trig, attr))
        delta = new - th[entry]
        th[entry] = new
        for k in followers:
            th[k] = max(0.0, th[k] + delta)
    return cfg


def _read_trace(out_dir: Path, max_pts: int = 700) -> dict | None:
    files = sorted(out_dir.glob("*_lap_trace.csv"))
    if not files:
        return None
    with files[0].open(newline="") as f:
        rows = list(csv.DictReader(f))
    step = max(1, -(-len(rows) // max_pts))
    rows = rows[::step]
    return {"s": [round(float(r["Distance_m"]), 1) for r in rows],
            "v_kmh": [round(float(r["Speed_kmh"]), 2) for r in rows],
            "ld": [1 if r.get("ActiveAeroMode") == "LD" else 0 for r in rows]}


def export_replay(out_dir: Path, name: str, replay_root: Path = REPLAY_ROOT) -> Path:
    """Copy a finished workbench run (its 'active' lap) into the pit wall's MATLAB replay folder.
    The workbench config goes with it, so the replay's supervisor uses the same DRS triggers."""
    import shutil
    src, dst = out_dir / "active", replay_root / name
    dst.mkdir(parents=True, exist_ok=True)
    for key, target in EXPORT_FILES.items():
        hits = sorted(src.glob(f"*_{key}.csv"))
        if hits:
            shutil.copyfile(hits[0], dst / target)
    if not (dst / "sim_trace.csv").exists():
        raise RuntimeError(f"no lap trace in {src}")
    shutil.copyfile(out_dir / "config.json", dst / "workbench_config.json")
    for extra in ("summary.json",):
        if (out_dir / extra).exists():
            shutil.copyfile(out_dir / extra, dst / extra)
    for txt in sorted(src.glob("*_summary.txt"))[:1]:
        shutil.copyfile(txt, dst / "matlab_summary.txt")
    return dst


class MatlabJob:
    """Runs at most one workbench check at a time on a background thread."""

    def __init__(self, clock=time.monotonic):
        self._lock = threading.Lock()
        self._clock = clock
        self._state: dict = {"status": "idle"}

    def status(self) -> dict:
        ok, why = availability()
        with self._lock:
            st = dict(self._state)
        if st["status"] == "running":
            st["elapsed_s"] = self._clock() - st.pop("_t0")
        else:
            st.pop("_t0", None)
        return {**st, "available": ok, "reason": why, "tracks": list(TRACKS)}

    def start(self, hd: AeroMode, ld: AeroMode, trig: Triggers, track: str) -> None:
        ok, why = availability()
        if not ok:
            raise ValueError(why)
        if track not in TRACKS:
            raise ValueError(f"MATLAB check supports {', '.join(TRACKS)} only")
        with self._lock:
            if self._state["status"] == "running":
                raise ValueError("a MATLAB check is already running")
            out = OUT_ROOT / time.strftime("%Y%m%d_%H%M%S")
            out.mkdir(parents=True, exist_ok=True)
            cfg_path = out / "config.json"
            cfg_path.write_text(json.dumps(build_config(json.loads(BASE_CONFIG.read_text()), hd, ld, trig, track), indent=1))
            self._state = {"status": "running", "_t0": self._clock(), "track": track,
                           "out_dir": str(out.relative_to(ROOT)),
                           "inputs": {"hd": asdict(hd), "ld": asdict(ld), "triggers": asdict(trig)}}
        threading.Thread(target=self._run, args=(out, cfg_path, track), daemon=True).start()

    def _run(self, out: Path, cfg_path: Path, track: str) -> None:
        t0 = self._clock()
        try:
            laps = run_workbench(cfg_path, out, ("active", "locked_hd"), timeout_s=900)
            act, base = laps["active"], laps["locked_hd"]
            result = {"track": track, "lap_time_s": act["lap_time_s"], "locked_hd_lap_time_s": base["lap_time_s"],
                      "drs_gain_s": base["lap_time_s"] - act["lap_time_s"], "converged": bool(act["converged"]),
                      "trace": _read_trace(out / "active"), "run_s": self._clock() - t0}
            try:  # make it watchable in the pit wall's MATLAB sim replay
                result["replay_run"] = export_replay(out, f"workbench_{track}_{out.name}").name
            except Exception as e:  # noqa: BLE001 - the lap times still stand without the replay copy
                result["replay_error"] = str(e)[:200]
            new = {"status": "done", "result": result}
        except Exception as e:  # report anything (timeout, MATLAB error, missing output) to the page
            new = {"status": "error", "error": str(e)[:600]}
        with self._lock:
            self._state = {**new, "track": track, "out_dir": str(out.relative_to(ROOT)), "inputs": self._state.get("inputs")}
