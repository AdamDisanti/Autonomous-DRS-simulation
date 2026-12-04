"""Background MATLAB check for the pit wall lap sim: the same inputs on the friend's DRS workbench.

Starts from the team workbench config (config/workbench/team-aoa-2026-11-29.json, decision kr27-02AERO-dec),
swaps in the pit wall's aero map and DRS triggers, and runs the 'active' and
'locked_hd' scenarios through scripts/matlab/run_drs_workbench.m in a headless MATLAB.
One job at a time; slow (MATLAB start-up plus two laps). Only works on a machine with MATLAB and
the (gitignored) workbench folder. Lap times are the workbench's research estimates.

DRS zones (kr27-01ZONE-dec, default): the locked-HD lap runs first, the zone map is taken from its trace
with the same rule as the Python model (lapsim.zone_map / scripts/drs_zones.build_zone_map), then the
active lap runs on the patched workbench engine (scripts/workbench_patch.py) with zone_map_enabled.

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
import sys
import threading
import time
from dataclasses import asdict
from pathlib import Path

from . import matlab_env
from .lapsim import AeroMode, Triggers, ZoneSettings
from .run_names import next_number, run_name, write_manifest
from .zones import zones_from_lap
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


def patched_engine() -> Path:
    """Build (or reuse) the patched AVD_ActiveAero.m that knows DRS zones."""
    sys.path.insert(0, str(ROOT / "scripts"))
    import workbench_patch  # noqa: PLC0415 - lives in scripts/, used only when MATLAB runs
    return workbench_patch.build()


def run_workbench(cfg_path: Path, out: Path, scenarios=("active", "locked_hd"), timeout_s: float = 1800,
                  patched: Path | None = None) -> dict:
    """Run one workbench config headless (scripts/matlab/run_drs_workbench.m) and return
    {scenario: {"lap_time_s", "converged"}}. Output files land in out/<scenario>/, log in out/matlab.log."""
    out.mkdir(parents=True, exist_ok=True)
    cell = "{" + ",".join(f"'{s}'" for s in scenarios) + "}"
    script = (matlab_env.workbench_paths_script() +
              f"run_drs_workbench({mq(WORKBENCH)}, {mq(cfg_path)}, {mq(out)}, {cell}"
              + (f", {mq(patched)}" if patched else "") + ");")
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


def zone_config(cfg: dict, trig: Triggers, zs: ZoneSettings, zone_map_m: list) -> dict:
    """Switch a built config to DRS zones (as scripts/drs_zones.zone_config, no pre-close)."""
    cfg = json.loads(json.dumps(cfg))
    th, tm = cfg["thresholds"], cfg["timing"]
    th.update(zone_enter_speed_kmh=zs.speed_kmh, zone_enter_throttle_pct=zs.throttle_pct,
              zone_enter_max_abs_ay_g=min(zs.ay_g, th["ld_exit_abs_ay_g"]),
              zone_enter_max_abs_steer_deg=th["ld_exit_abs_steer_deg"] - 0.3)
    th["ld_exit_speed_kmh"] = min(th["ld_exit_speed_kmh"], zs.speed_kmh - 5)
    th["ld_exit_throttle_pct"] = min(th["ld_exit_throttle_pct"], zs.throttle_pct - 10)
    tm.update(zone_map_enabled=True, zone_map_m=zone_map_m or [[-1.0, -1.0]], zone_position_bias_m=0.0, zone_preview=False)
    cfg["name"] += " · DRS zones"
    return cfg


def zone_map_from_trace(out_dir: Path, zs: ZoneSettings, brake_pct: float) -> list[list[float]]:
    """Zones from a workbench lap trace (the locked-HD reference lap)."""
    with next(out_dir.glob("*_lap_trace.csv")).open(newline="") as f:
        rows = list(csv.DictReader(f))
    col = lambda k: [float(r[k]) for r in rows]  # noqa: E731
    zm = zones_from_lap(col("Distance_m"), col("Time_s"), [x / 100 for x in col("TPS_percent")],
                        [x / 100 for x in col("BPS_normalized_percent")], min_len_s=zs.min_len_s, throttle_on=0.30,
                        brake_off=brake_pct / 100, lat_g=col("Ay_g"), max_lat_g=zs.map_max_lat_g or None,
                        min_gap_s=zs.min_gap_s)
    return [[round(a, 2), round(b, 2)] for a, b in zm.zones]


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


def run_strategy(cfg: dict) -> str:
    """ZONE when the run used the DRS zone map, else REACT (run_names.STRATEGIES)."""
    return "ZONE" if (cfg.get("timing") or {}).get("zone_map_enabled") else "REACT"


def export_replay(out_dir: Path, name: str, replay_root: Path = REPLAY_ROOT, manifest: dict | None = None) -> Path:
    """Copy a finished workbench run (its 'active' lap) into the pit wall's MATLAB replay folder.
    The workbench config goes with it, so the replay's supervisor uses the same DRS triggers.
    `name` follows run_names (kr27-<NN><STRATEGY>-<track>); `manifest` fields go to its run.json."""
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
    cfg = json.loads((out_dir / "config.json").read_text())
    zm = (cfg.get("timing") or {}).get("zone_map_m") or []
    write_manifest(dst, source="MATLAB DRS workbench (patched)" if run_strategy(cfg) == "ZONE" else "MATLAB DRS workbench",
                   workbench_output=str(out_dir.relative_to(ROOT)) if out_dir.is_relative_to(ROOT) else str(out_dir),
                   zones=len([z for z in zm if z[0] >= 0]) or None, **(manifest or {}))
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

    def start(self, hd: AeroMode, ld: AeroMode, trig: Triggers, track: str, zs: ZoneSettings | None = None) -> None:
        ok, why = availability()
        if not ok:
            raise ValueError(why)
        if track not in TRACKS:
            raise ValueError(f"MATLAB check supports {', '.join(TRACKS)} only")
        with self._lock:
            if self._state["status"] == "running":
                raise ValueError("a MATLAB check is already running")
            strategy = "ZONE" if zs else "REACT"
            out = OUT_ROOT / run_name(next_number(strategy, OUT_ROOT, REPLAY_ROOT), strategy, track)
            out.mkdir(parents=True, exist_ok=True)
            cfg_path = out / "config.json"
            cfg_path.write_text(json.dumps(build_config(json.loads(BASE_CONFIG.read_text()), hd, ld, trig, track), indent=1))
            self._state = {"status": "running", "_t0": self._clock(), "track": track,
                           "out_dir": str(out.relative_to(ROOT)),
                           "inputs": {"hd": asdict(hd), "ld": asdict(ld), "triggers": asdict(trig),
                                      "zones": asdict(zs) if zs else None}}
        threading.Thread(target=self._run, args=(out, cfg_path, track, trig, zs), daemon=True).start()

    def _run(self, out: Path, cfg_path: Path, track: str, trig: Triggers | None = None,
             zs: ZoneSettings | None = None) -> None:
        t0 = self._clock()
        try:
            zmap = None
            if zs is None:
                laps = run_workbench(cfg_path, out, ("active", "locked_hd"), timeout_s=900)
            else:  # zones: reference lap first, map from it, then the active lap on the patched engine
                eng = patched_engine()
                laps = run_workbench(cfg_path, out, ("locked_hd",), timeout_s=900, patched=eng)
                zmap = zone_map_from_trace(out / "locked_hd", zs, trig.brake_pct)
                cfg_path.write_text(json.dumps(zone_config(json.loads(cfg_path.read_text()), trig, zs, zmap), indent=1))
                (out / "summary_locked.json").write_text((out / "summary.json").read_text())
                laps |= run_workbench(cfg_path, out, ("active",), timeout_s=900, patched=eng)
            act, base = laps["active"], laps["locked_hd"]
            result = {"track": track, "lap_time_s": act["lap_time_s"], "locked_hd_lap_time_s": base["lap_time_s"],
                      "drs_gain_s": base["lap_time_s"] - act["lap_time_s"], "converged": bool(act["converged"]),
                      "trace": _read_trace(out / "active"), "run_s": self._clock() - t0,
                      "drs_mode": "zones" if zs else "reactive", "zones": zmap}
            try:  # make it watchable in the pit wall's MATLAB sim replay
                result["replay_run"] = export_replay(out, out.name, manifest={
                    "aero_map": "pit wall inputs", "inputs": self._state.get("inputs"), "lap_time_s": act["lap_time_s"],
                    "locked_hd_lap_time_s": base["lap_time_s"], "gain_vs_locked_s": round(base["lap_time_s"] - act["lap_time_s"], 4),
                    "converged": bool(act["converged"]), "made_by": "pit wall Check in MATLAB"}).name
            except Exception as e:  # noqa: BLE001 - the lap times still stand without the replay copy
                result["replay_error"] = str(e)[:200]
            new = {"status": "done", "result": result}
        except Exception as e:  # report anything (timeout, MATLAB error, missing output) to the page
            new = {"status": "error", "error": str(e)[:600]}
        with self._lock:
            self._state = {**new, "track": track, "out_dir": str(out.relative_to(ROOT)), "inputs": self._state.get("inputs")}
