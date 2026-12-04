"""Parallel DRS deployment-condition study on the MATLAB DRS workbench (Lap sim/drs_workbench).

    python3 scripts/drs_study.py run   --config <workbench config.json> --name <study> [--workers 6]
    python3 scripts/drs_study.py watch [<study>]      # live progress bar (any terminal, any time)
    python3 scripts/drs_study.py add-workers <study> --count 2   # more workers for a running study
    python3 scripts/drs_study.py hardware --config <json> --name <study> --candidates-from <study> --candidate-ids c57 ...
        [--plan gap]   # 70-80 whp: instant actuator, power sweep, fixed wings, re-tune (see GAP_*)

`run` writes everything under results/drs_workbench/studies/<name>/:
  1. study-spec.json: the config plus candidate DRS settings (seeded, reproducible)
  2. prepare: one MATLAB session runs the locked-HD and no-hardware reference laps per course
     (the workbench's W_StudyPrepare)
  3. N MATLAB workers pull (candidate, course) tasks from queue/pending
     (scripts/matlab/drs_queue_worker.m, scoring with the workbench's W_StudyCandidate)
  4. summary.json + ranking.csv, screened with the workbench's own rules: coupling converged, no latched
     faults, tire / transient / steering-torque peaks no more than 0.5 points above locked HD

Lap times are research estimates from a quasi-static lap sim with ideal sensors, not validated
predictions, and the thresholds are simulation candidates, never firmware defaults (CLAUDE.md §4).
"""
from __future__ import annotations

import argparse
import copy
import csv
import itertools
import json
import os
import random
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
from active_aero_sim import matlab_env  # noqa: E402  (finds MATLAB on Windows / macOS / Linux)

WORKBENCH = matlab_env.WORKBENCH
STUDIES = ROOT / "results" / "drs_workbench" / "studies"
TRACKS = ("endurance", "autocross")  # W_StudyPrepare's order: track_index 1, 2
PEAK_FIELDS = ("peak_tire_usage_pct", "peak_transient_usage_pct", "peak_steering_torque_usage_pct")
PEAK_LIMIT = 0.5  # percentage points above locked HD (workbench screening rule)


def matlab_exe() -> str:
    return matlab_env.find_matlab() or "matlab"


mq = matlab_env.mq  # path as a MATLAB string literal


# ---------------------------------------------------------------- candidates
# speed km/h, throttle %, lateral g, steer deg, dwell s, lift-close throttle %
ROUND1_GRID = ((40, 50, 60, 70), (40, 65, 90), (0.4, 0.6, 0.8), (3, 5), (0.025, 0.1, 0.25), (20, 40))


def settings(th0: dict, tm0: dict, name, speed, throttle, ay, steer, dwell, lift) -> dict:
    """One DRS setting from the config's thresholds/timing: LD entry gates, with the workbench's exit gaps
    (speed -10 km/h, throttle -25 %, lateral g +0.25, steering +0.8 deg, kept under the immediate-HD guards)."""
    imm_ay, imm_steer = th0["immediate_hd_abs_ay_g"], th0["immediate_hd_abs_steer_deg"]
    t, tm = copy.deepcopy(th0), copy.deepcopy(tm0)
    exit_thr = max(lift, throttle - 25)
    throttle = max(throttle, exit_thr + 10)  # keep a throttle hysteresis gap
    t.update(ld_enter_speed_kmh=speed, ld_exit_speed_kmh=speed - 10,
             ld_enter_throttle_pct=throttle, ld_exit_throttle_pct=exit_thr,
             ld_enter_max_abs_ay_g=min(ay, imm_ay - 0.01), ld_exit_abs_ay_g=min(ay + 0.25, imm_ay - 0.01),
             ld_enter_max_abs_steer_deg=min(steer, imm_steer - 0.1),
             ld_exit_abs_steer_deg=min(steer + 0.8, imm_steer - 0.1),
             immediate_hd_throttle_pct=lift)
    tm["ld_enter_s"] = dwell
    name = name or f"{speed} km/h · {throttle}% · {ay} g · {steer}° · {int(dwell * 1000)} ms · lift<{lift}%"
    return {"name": name, "thresholds": t, "timing": tm}


def candidate_grid(base: dict, count: int, seed: int, grid=ROUND1_GRID, anchors: bool = True,
                   prefix: str = "c") -> list[dict]:
    """Anchors plus a seeded sample of a factorial grid over the LD entry/exit conditions.
    Immediate-HD brake / deceleration / lateral / steering guards stay at the config values;
    only the throttle-lift close threshold varies."""
    th0, tm0 = base["thresholds"], base["timing"]

    def make(name, speed, throttle, ay, steer, dwell, lift):
        return settings(th0, tm0, name, speed, throttle, ay, steer, dwell, lift)

    out = [{"name": "Config settings", "thresholds": copy.deepcopy(th0), "timing": copy.deepcopy(tm0)},
           make("Oct activation-study pick", 60, 75, 0.7, 3, 0.025, 20),
           make("Straight-line only", 70, 90, 0.3, 3, 0.1, 20),
           make("Wide window", 40, 40, 0.8, 5, 0.025, 20)] if anchors else []
    grid = list(itertools.product(*grid))
    for s, th, ay, st, d, lift in random.Random(seed).sample(grid, max(0, count - len(out))):
        out.append(make(None, s, th, ay, st, d, lift))
    for i, c in enumerate(out):
        c["id"] = f"{prefix}{i:02d}"
    return out


# ---------------------------------------------------------------- run
def launch(cmd: str, log: Path, nice: int = 0) -> subprocess.Popen:
    f = log.open("w")
    prefix = ["nice", "-n", str(nice)] if nice and os.name == "posix" else []
    return subprocess.Popen([*prefix, matlab_exe(), "-batch", cmd], stdout=f, stderr=subprocess.STDOUT, cwd=ROOT)


def engine_paths(study: Path) -> str:
    """MATLAB path setup for a task-queue study. Studies whose spec says "patched" put the UCF-patched
    controller (scripts/workbench_patch.py) first on the path, shadowing the workbench's own copy."""
    script = f"addpath({mq(WORKBENCH / 'engine')}); addpath({mq(ROOT / 'scripts' / 'matlab')}); "
    spec = study / "hardware-spec.json"
    if spec.exists() and json.loads(spec.read_text()).get("patched"):
        import workbench_patch
        script += f"addpath({mq(workbench_patch.build())}); "
    return script


def start_workers(study: Path, ids, nice: int = 0) -> list[subprocess.Popen]:
    st = json.loads((study / "status.json").read_text())
    fn = "drs_task_worker" if st.get("type") == "hardware" else "drs_queue_worker"
    procs = []
    for w in ids:
        procs.append(launch(engine_paths(study) + f"{fn}({mq(study)}, {w})", study / "logs" / f"worker-{w}.log", nice))
        time.sleep(2)  # stagger license checkout and the prepared.mat load
    return procs


def outstanding(study: Path) -> int:
    """Tasks still queued or claimed without a result yet."""
    done = {p.name for p in (study / "tasks").glob("task-*.json")}
    claimed = {p.name.rsplit(".w", 1)[0] for p in (study / "queue/claimed").glob("task-*")}
    return len(list((study / "queue/pending").glob("task-*.json"))) + len(claimed - done)


def write_status(study: Path, **kw) -> None:
    path = study / "status.json"
    status = json.loads(path.read_text()) if path.exists() else {}
    status.update(kw)
    path.write_text(json.dumps(status, indent=1))


def run(args) -> int:
    study = STUDIES / args.name
    if study.exists() and not args.resume:
        sys.exit(f"{study} exists; pick another --name (or --resume)")
    for d in ("queue/pending", "queue/claimed", "tasks", "logs"):
        (study / d).mkdir(parents=True, exist_ok=True)
    config = json.loads(Path(args.config).read_text())
    spec_path = study / "study-spec.json"
    if not spec_path.exists():
        cands = candidate_grid(config, args.candidates, args.seed)
        spec_path.write_text(json.dumps({"config": config, "candidates": cands, "source_config": str(args.config),
                                         "seed": args.seed}, indent=1))
    spec = json.loads(spec_path.read_text())
    n = len(spec["candidates"])
    done = {p.name for p in (study / "tasks").glob("task-*.json")}
    for ti in range(len(TRACKS)):
        for ci in range(n):
            tid = ti * n + ci + 1
            name = f"task-{tid:03d}.json"
            if name not in done and not (study / "queue/pending" / name).exists():
                (study / "queue/pending" / name).write_text(json.dumps(
                    {"id": tid, "track_index": ti + 1, "candidate_index": ci + 1}))
    for stale in (study / "queue/claimed").glob("*"):  # claims left by an interrupted run are redone
        stale.unlink()
    write_status(study, name=args.name, phase="preparing", started=time.time(), workers=args.workers,
                 total=len(TRACKS) * n, coupling_passes=config.get("coupling_passes"), config=str(args.config))
    engine = WORKBENCH / "engine"
    if not (study / "study-prepared.mat").exists():
        print("preparing reference laps (locked HD + no hardware, both courses)…", flush=True)
        p = launch(f"addpath({mq(engine)}); W_StudyPrepare({mq(spec_path)}, {mq(study)})", study / "logs" / "prepare.log")
        if p.wait() != 0 or not (study / "study-prepared.mat").exists():
            write_status(study, phase="failed", error="prepare failed; see logs/prepare.log")
            return 1
    write_status(study, phase="running", running_since=time.time())
    print(f"running {len(list((study / 'queue/pending').glob('*.json')))} tasks on {args.workers} workers…", flush=True)
    codes = [p.wait() for p in start_workers(study, range(1, args.workers + 1))]
    summary = summarize(study)
    write_status(study, phase="done", finished=time.time(), worker_exit_codes=codes)
    print_summary(summary)
    return 0 if summary["completed"] == summary["total"] else 1


def add_workers(args) -> int:
    """Add workers to a running study (they pull from the same queue). Lower priority by default."""
    study = STUDIES / args.study
    st = json.loads((study / "status.json").read_text())
    if st.get("phase") != "running":
        sys.exit(f"study is {st.get('phase')}, not running")
    first = st["workers"] + 1
    write_status(study, workers=st["workers"] + args.count)
    print(f"adding workers {first}-{first + args.count - 1}", flush=True)
    for p in start_workers(study, range(first, first + args.count), args.nice):
        p.wait()
    if outstanding(study) == 0:  # the last worker standing writes the summary
        if st.get("type") == "hardware":
            hw_report(study)
        else:
            print_summary(summarize(study))
        write_status(study, phase="done", finished=time.time())
    return 0


# ---------------------------------------------------------------- results
def load_rows(study: Path) -> list[dict]:
    return [json.loads(p.read_text()) for p in sorted((study / "tasks").glob("task-*.json"))]


def screen(r: dict) -> list[str]:
    if r.get("error"):
        return [f"MATLAB error: {r['error']}"]
    why = []
    if not r["converged"]:
        why.append("coupling did not converge")
    if r["critical_fault_samples"]:
        why.append(f"latched faults ({r['critical_fault_samples']} samples)")
    for f in PEAK_FIELDS:
        if r[f] - r["locked_" + f] > PEAK_LIMIT:
            why.append(f"{f.replace('_pct', '')} +{r[f] - r['locked_' + f]:.2f} pts")
    return why


def ld_windows(study: Path, r: dict) -> tuple[int, float | None]:
    """LD windows in the candidate trace (count, shortest seconds incl. transitions)."""
    idx = int(r["candidate_id"][1:]) + 1
    path = study / r["track"] / f"candidate_{idx:02d}.csv"
    if not path.exists():
        return 0, None
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8-sig")))
    wins, start = [], None
    for a in rows:
        ld = a["Mode"] == "LD"
        if ld and start is None:
            start = float(a["Time_s"])
        elif not ld and start is not None:
            wins.append(float(a["Time_s"]) - start)
            start = None
    if start is not None:
        wins.append(float(rows[-1]["Time_s"]) - start)
    return len(wins), (min(wins) if wins else None)


def summarize(study: Path) -> dict:
    spec = json.loads((study / "study-spec.json").read_text())
    rows = load_rows(study)
    for r in rows:
        r["exclusions"] = screen(r)
        r["eligible"] = not r["exclusions"]
        if not r.get("error"):
            r["ld_windows"], r["shortest_ld_window_s"] = ld_windows(study, r)
    out = {"study": study.name, "total": len(TRACKS) * len(spec["candidates"]), "completed": len(rows), "tracks": {}}
    for track in TRACKS:
        cases = [r for r in rows if r.get("track") == track and not r.get("error")]
        elig = sorted((r for r in cases if r["eligible"]), key=lambda r: -r["gain_vs_static_s"])
        out["tracks"][track] = {
            "locked_lap_s": cases[0]["locked_lap_time_s"] if cases else None,
            "no_hardware_lap_s": cases[0]["static_lap_time_s"] if cases else None,
            "eligible": len(elig), "converged": sum(r["converged"] for r in cases),
            "top": [{k: r[k] for k in ("candidate_id", "name", "lap_time_s", "gain_vs_static_s", "gain_vs_locked_s",
                                        "ld_time_percent", "ld_windows", "shortest_ld_window_s")} for r in elig[:10]]}
    by = {}
    for r in rows:
        if not r.get("error"):
            by.setdefault(r["candidate_id"], {})[r["track"]] = r
    both = [(c, d) for c, d in by.items() if all(t in d and d[t]["eligible"] for t in TRACKS)]
    out["both_courses"] = [{"candidate_id": c, "name": d["endurance"]["name"],
                            **{f"{t}_gain_vs_static_s": d[t]["gain_vs_static_s"] for t in TRACKS}}
                           for c, d in sorted(both, key=lambda x: -sum(x[1][t]["gain_vs_static_s"] for t in TRACKS))[:10]]
    (study / "summary.json").write_text(json.dumps(out, indent=1))
    cols = ["track", "candidate_id", "name", "eligible", "exclusions", "lap_time_s", "gain_vs_static_s", "gain_vs_locked_s",
            "converged", "coupling_passes", "ld_time_percent", "ld_windows", "shortest_ld_window_s", "state_transitions",
            *PEAK_FIELDS, "wall_s", "worker"]
    with (study / "ranking.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in sorted(rows, key=lambda r: (r.get("track", ""), -r.get("gain_vs_static_s", -1e9))):
            w.writerow(["; ".join(r[c]) if c == "exclusions" else r.get(c) for c in cols])
    return out


def print_summary(s: dict) -> None:
    print(f"\n{s['study']}: {s['completed']}/{s['total']} tasks")
    for t, d in s["tracks"].items():
        print(f"  {t}: no hardware {d['no_hardware_lap_s']}, locked HD {d['locked_lap_s']}, "
              f"{d['converged']} converged, {d['eligible']} eligible")
        for r in d["top"][:5]:
            print(f"    {r['candidate_id']} {r['gain_vs_static_s']:+.4f} s vs no hardware  {r['name']}")


# ---------------------------------------------------------------- hardware study
# What the DRS hardware has to achieve: power x added mass x actuator time x drag cut, for a few
# controller settings, plus per-combination references, the workbench's ideal benchmark (upper
# bound for any controller) and sanity checks. Steering-torque usage is reported, not screened.
HW_POWER_WHP = (48.3, 80.0)  # 48.3: Apex Delta fit to logged WOT pulls (dyno photo 46.2); 80: workbench default
HW_MASS_KG = (1.0, 2.0, 3.0)
HW_ACTUATOR_S = (0.15, 0.3, 0.5)  # full HD<->LD travel time
HW_DRAG_CUT = (None, 0.60)  # None = team LD map (45.1% CdA cut); 0.60 = M2 target, LD lift unchanged
SETTLE_BAND_S = 0.005  # a final two-cycle counts as settled (midpoint used) if its swing is <= this ...
SETTLE_RELATIVE = 0.10  # ... or <= this fraction of the activation gain it would be measuring
SANITY_TOL_S = 0.005  # not 0: the workbench charges actuator electrical power (idle 4 W, moving 25 W/ch) to the engine


def hw_config(base: dict, track: str, power: float, mass: float, act_s: float, drag_cut, cand: dict | None) -> dict:
    w = copy.deepcopy(base)
    w.pop("components", None)  # laminate inputs; unused by the lap sim
    w["track"] = track
    w["vehicle"]["target_peak_wheel_hp"] = power
    w["vehicle"]["added_mass_kg"] = mass
    if cand:
        w["thresholds"], w["timing"] = copy.deepcopy(cand["thresholds"]), copy.deepcopy(cand["timing"])
    travel = max(abs(a) for a in w["aero"]["modes"]["LD"]["angles_deg"])
    act = w["actuator"]
    act["normal_command_slew_deg_s"] = act["hd_return_command_slew_deg_s"] = round(travel / act_s, 3)
    act["powered_rate_deg_s"] = max(act["powered_rate_deg_s"], travel / act_s)
    # motion timeouts must allow the slower actuators, or every transition becomes a fault
    w["timing"]["transition_timeout_s"] = max(w["timing"]["transition_timeout_s"], act_s + 0.2)
    w["timing"]["hd_confirmation_timeout_s"] = max(w["timing"]["hd_confirmation_timeout_s"], act_s + 0.1)
    if drag_cut is not None:
        w["aero"]["modes"]["LD"]["cd"] = round(w["aero"]["modes"]["HD"]["cd"] * (1 - drag_cut), 6)
    return w


def fixed_wing_config(base: dict, track: str, power: float, wing: str) -> dict:
    """No actuator, no added mass, wing permanently at LD geometry (fixed_ld) or halfway between the
    HD and LD coefficients (fixed_mid: linear interpolation, not a CFD result)."""
    w = hw_config(base, track, power, 0.0, 0.3, None, None)
    hd, ld = w["aero"]["modes"]["HD"], w["aero"]["modes"]["LD"]
    keys = ("cl_down", "cd", "front_fraction")
    hd.update({k: ld[k] if wing == "fixed_ld" else round((hd[k] + ld[k]) / 2, 6) for k in keys})
    return w


def hw_task(base: dict, kind: str, track: str, power: float, mass: float, act_s: float, drag_cut, cand=None,
            check=None, cfg=None, wing: str = "") -> dict:
    cfg = cfg or hw_config(base, track, power, mass, act_s, drag_cut, cand)
    cut = round(100 * (1 - cfg["aero"]["modes"]["LD"]["cd"] / base["aero"]["modes"]["HD"]["cd"]), 1)
    tags = {"power_whp": power, "mass_kg": mass, "actuator_ms": round(act_s * 1000), "drag_cut_pct": cut,
            "candidate": cand["id"] if cand else "", "check": check or "", "wing": wing}
    label = f"{check or wing or kind}:{power:g}whp/{mass:g}kg/{tags['actuator_ms']}ms/{cut:g}%" + (f"/{cand['id']}" if cand else "")
    # HD aero is built into the prepared vehicle (LD is a multiplier on it), so a fixed wing needs its own build
    return {"kind": kind, "track": track, "label": label, "tags": tags,
            "prepare_key": f"{track}_{power:g}whp" + (f"_{wing}" if wing else ""), "config": cfg}


def hw_tasks(base: dict, cands: list[dict]) -> list[dict]:
    first, active = [], []

    def add(bucket, *a, **kw):
        bucket.append(hw_task(base, *a, **kw))

    for track in TRACKS:
        for power in HW_POWER_WHP:
            add(first, "static", track, power, 2.0, 0.3, None)
            for mass in HW_MASS_KG:
                add(first, "locked", track, power, mass, 0.3, None)
                for cut in HW_DRAG_CUT:
                    add(first, "ideal", track, power, mass, 0.3, cut)
        # sanity: LD aero identical to HD must reproduce locked HD; 0 kg locked must equal no hardware
        null = hw_config(base, track, 80.0, 2.0, 0.3, None, cands[0])
        null["aero"]["modes"]["LD"].update({k: null["aero"]["modes"]["HD"][k] for k in ("cl_down", "cd", "front_fraction")})
        add(first, "active", track, 80.0, 2.0, 0.3, None, cands[0], "check_null_aero", null)
        add(first, "locked", track, 80.0, 0.0, 0.3, None, None, "check_zero_mass")
    for track in TRACKS:  # long endurance runs first so the queue drains evenly
        for power in HW_POWER_WHP:
            for mass in HW_MASS_KG:
                for act_s in HW_ACTUATOR_S:
                    for cut in HW_DRAG_CUT:
                        for c in cands:
                            add(active, "active", track, power, mass, act_s, cut, c)
    tasks = first + active
    for i, t in enumerate(tasks, 1):
        t["id"] = i
    return tasks


# Gap study (`hardware --plan gap`): at the team's 70-80 whp goal, where the ideal benchmark's gain goes.
# 2 kg and the team LD map throughout. Separates actuator speed from decision logic (near-instant
# actuator), sweeps power for the break-even point, compares fixed (no actuator) wings, and re-tunes.
GAP_MASS_KG = 2.0
GAP_POWER_WHP = (60.0, 70.0, 75.0, 80.0)  # references + ideal at each
GAP_TUNE_WHP = (70.0, 75.0, 80.0)  # all candidates; 60 whp runs only the earlier winners
GAP_ACTUATOR_S = (0.15, 0.3)
GAP_INSTANT_S = 0.01  # "near-instant" actuator: what the decision logic alone leaves on the table
GAP_INSTANT_WHP = 80.0
GAP_WINGS = ("fixed_ld", "fixed_mid")
GAP_WING_WHP = (70.0, 80.0)
# re-tune grid: lower speed / throttle gates and wider lateral allowance than round 1 (opens earlier on exits)
GAP_GRID = ((30, 40, 55), (70, 80, 90), (0.8, 1.0), (3, 5), (0.025, 0.1), (20, 40))


def gap_tasks(base: dict, cands: list[dict], prior_ids: list[str]) -> list[dict]:
    first, active = [], []
    m = GAP_MASS_KG
    for track in TRACKS:
        for power in GAP_POWER_WHP:
            first.append(hw_task(base, "static", track, power, m, 0.3, None))
            first.append(hw_task(base, "locked", track, power, m, 0.3, None))
            first.append(hw_task(base, "ideal", track, power, m, 0.3, None))
        for power in GAP_WING_WHP:
            for wing in GAP_WINGS:
                first.append(hw_task(base, "static", track, power, 0.0, 0.3, None,
                                     cfg=fixed_wing_config(base, track, power, wing), wing=wing))
        null = hw_config(base, track, 80.0, m, 0.3, None, cands[0])
        null["aero"]["modes"]["LD"].update({k: null["aero"]["modes"]["HD"][k] for k in ("cl_down", "cd", "front_fraction")})
        first.append(hw_task(base, "active", track, 80.0, m, 0.3, None, cands[0], "check_null_aero", null))
        first.append(hw_task(base, "locked", track, 80.0, 0.0, 0.3, None, None, "check_zero_mass"))
        for power in GAP_POWER_WHP:  # ideal benchmark's own offset (see hw_analyze)
            null = hw_config(base, track, power, m, 0.3, None, None)
            null["aero"]["modes"]["LD"].update({k: null["aero"]["modes"]["HD"][k] for k in ("cl_down", "cd", "front_fraction")})
            first.append(hw_task(base, "ideal", track, power, m, 0.3, None, None, "ideal_null_aero", null))
    for track in TRACKS:  # long endurance runs first so the queue drains evenly
        for c in cands:
            active.append(hw_task(base, "active", track, GAP_INSTANT_WHP, m, GAP_INSTANT_S, None, c))
        for power in GAP_TUNE_WHP:
            for act_s in GAP_ACTUATOR_S:
                active += [hw_task(base, "active", track, power, m, act_s, None, c) for c in cands]
        for act_s in GAP_ACTUATOR_S:
            active += [hw_task(base, "active", track, 60.0, m, act_s, None, c) for c in cands if c["id"] in prior_ids]
    tasks = first + active
    for i, t in enumerate(tasks, 1):
        t["id"] = i
    return tasks


def _use_spec_power(study: Path) -> None:
    """A study run with --power-whp keeps its own power list; tables follow the study, not the default."""
    global HW_POWER_WHP
    spec = study / "hardware-spec.json"
    if spec.exists():
        grid = json.loads(spec.read_text()).get("grid", {})
        if "power_whp" in grid and "tune_whp" not in grid:  # hardware plan only (gap has its own)
            HW_POWER_WHP = tuple(grid["power_whp"])


def hardware(args) -> int:
    global HW_POWER_WHP
    if getattr(args, "power_whp", None):
        HW_POWER_WHP = tuple(args.power_whp)
    study = STUDIES / args.name
    if study.exists() and not args.resume:
        sys.exit(f"{study} exists; pick another --name (or --resume)")
    for d in ("queue/pending", "queue/claimed", "tasks", "logs", "prepared"):
        (study / d).mkdir(parents=True, exist_ok=True)
    spec_path = study / "hardware-spec.json"
    if not spec_path.exists():
        base = json.loads(Path(args.config).read_text())
        src = json.loads((STUDIES / args.candidates_from / "study-spec.json").read_text())["candidates"]
        cands = [c for c in src if c["id"] in args.candidate_ids]
        if args.plan == "gap":
            cands += candidate_grid(base, args.retune, args.seed, GAP_GRID, anchors=False, prefix="g")
            grid = {"mass_kg": GAP_MASS_KG, "power_whp": GAP_POWER_WHP, "tune_whp": GAP_TUNE_WHP,
                    "actuator_s": GAP_ACTUATOR_S, "instant_s": GAP_INSTANT_S, "wings": GAP_WINGS,
                    "wing_whp": GAP_WING_WHP, "retune_grid": GAP_GRID, "seed": args.seed}
            tasks = gap_tasks(base, cands, args.candidate_ids)
        else:
            grid = {"power_whp": HW_POWER_WHP, "mass_kg": HW_MASS_KG, "actuator_s": HW_ACTUATOR_S, "drag_cut": HW_DRAG_CUT}
            tasks = hw_tasks(base, cands)
        spec_path.write_text(json.dumps({"source_config": args.config, "plan": args.plan, "candidates": cands,
                                         "grid": grid, "tasks": tasks}, indent=1))
    _use_spec_power(study)
    return run_task_queue(study, args.name, args.workers)


def run_task_queue(study: Path, name: str, workers: int) -> int:
    """Build each (course, power) once, queue the spec's tasks (skipping finished ones), run the workers,
    then write the plan's report. Shared by `hardware`, `switching` and `zones` (whose zone maps come from
    the prepared reference laps, so tasks are queued after the build)."""
    spec = json.loads((study / "hardware-spec.json").read_text())
    tasks = spec["tasks"]
    keys = sorted({t["prepare_key"] for t in tasks})
    write_status(study, type="hardware", plan=spec.get("plan", "hardware"), name=name, phase="preparing",
                 started=time.time(), workers=workers, total=len(tasks), prepare_total=len(keys),
                 coupling_passes=tasks[-1]["config"].get("coupling_passes"))
    procs = []
    for key in keys:  # one vehicle/track build per (course, power[, fixed wing]), in parallel
        if (study / "prepared" / f"{key}.mat").exists():
            continue
        t = min((t for t in tasks if t["prepare_key"] == key), key=lambda t: t["kind"] != "locked")
        cfg_path = study / "prepared" / f"{key}.json"
        cfg_path.write_text(json.dumps(t["config"]))
        procs.append(launch(engine_paths(study) + f"drs_prepare({mq(study)}, '{key}', {mq(cfg_path)})",
                            study / "logs" / f"prepare-{key}.log"))
        time.sleep(2)
    if any(p.wait() != 0 for p in procs) or len(list((study / "prepared").glob("*.mat"))) < len(keys):
        write_status(study, phase="failed", error="prepare failed; see logs/prepare-*.log")
        return 1
    if spec.get("plan") == "zones":
        import drs_zones
        drs_zones.fill_zone_maps(study)
        tasks = json.loads((study / "hardware-spec.json").read_text())["tasks"]
    done = {p.name for p in (study / "tasks").glob("task-*.json")}
    for t in tasks:
        fname = f"task-{t['id']:03d}.json"
        if fname not in done and not (study / "queue/pending" / fname).exists():
            (study / "queue/pending" / fname).write_text(json.dumps(t))
    for stale in (study / "queue/claimed").glob("*"):
        stale.unlink()
    write_status(study, phase="running", running_since=time.time())
    print(f"running {len(tasks)} tasks on {workers} workers…", flush=True)
    codes = [p.wait() for p in start_workers(study, range(1, workers + 1))]
    if outstanding(study) == 0 or not matlab_ram_gb():
        hw_report(study)
        write_status(study, phase="done", finished=time.time(), worker_exit_codes=codes)
    return 0


def hw_report(study: Path) -> dict:
    st = json.loads((study / "status.json").read_text())
    if st.get("plan") == "switching":
        import drs_switching
        return drs_switching.summarize(study)
    if st.get("plan") == "zones":
        import drs_zones
        return drs_zones.summarize(study)
    return gap_summarize(study) if st.get("plan") == "gap" else hw_summarize(study)


def hw_settle(r: dict, locked_lap: float | None = None) -> tuple[float | None, float | None, bool]:
    """(lap time, half-band, settled). Converged laps are exact; a final two-cycle is accepted at its
    midpoint when its swing is within SETTLE_BAND_S or SETTLE_RELATIVE of the activation gain."""
    if r.get("error"):
        return None, None, False
    if r["converged"]:
        return r["lap_time_s"], 0.0, True
    h = r.get("pass_lap_times_s") or []
    h = h if isinstance(h, list) else [h]
    if len(h) < 2:
        return r["lap_time_s"], None, False
    mid, half = (h[-1] + h[-2]) / 2, abs(h[-1] - h[-2]) / 2
    effect = abs(locked_lap - mid) if locked_lap is not None else 0.0
    return mid, half, 2 * half <= max(SETTLE_BAND_S, SETTLE_RELATIVE * effect)


def hw_analyze(rows: list[dict]) -> dict:
    ok = [r for r in rows if not r.get("error")]
    key = lambda r, *f: tuple([r["track"]] + [r["tags"][x] for x in f])
    static = {key(r, "power_whp"): r for r in ok if r["kind"] == "static" and not r["tags"].get("wing")}
    fixed = {key(r, "power_whp", "wing"): r for r in ok if r["tags"].get("wing")}
    locked = {key(r, "power_whp", "mass_kg"): r for r in ok if r["kind"] == "locked" and not r["tags"]["check"]}
    out = []
    for r in ok:
        if r["kind"] not in ("active", "ideal") or r["tags"]["check"]:
            continue
        s, l = static.get(key(r, "power_whp")), locked.get(key(r, "power_whp", "mass_kg"))
        if not (s and l):
            continue
        lap, half, settled = hw_settle(r, l["lap_time_s"])
        flags = []
        if not settled:
            flags.append("not settled")
        if r["critical_fault_samples"]:
            flags.append("latched faults")
        for f in ("peak_tire_usage_pct", "peak_transient_usage_pct"):
            if r[f] - l[f] > PEAK_LIMIT:
                flags.append(f"{f.replace('_usage_pct', '')} +{r[f] - l[f]:.2f} pts")
        out.append({**r, "lap_s": lap, "band_s": half, "settled": settled, "flags": flags, "eligible": not flags,
                    "gain_vs_none_s": s["lap_time_s"] - lap, "gain_vs_locked_s": l["lap_time_s"] - lap,
                    "steering_delta_pts": r["peak_steering_torque_usage_pct"] - l["peak_steering_torque_usage_pct"]})
    checks, bias = [], {}
    for r in ok:
        if r["tags"]["check"] == "ideal_null_aero":
            # the ideal benchmark skips the final-lap tire-response refinement (QN_Accel: `&& ~ideal`), so even
            # with LD = HD it beats locked HD; that offset is the benchmark's, not DRS's
            l = locked.get(key(r, "power_whp", "mass_kg"))
            if l:
                bias[key(r, "power_whp")] = l["lap_time_s"] - r["lap_time_s"]
        if r["tags"]["check"] == "check_null_aero":
            l = locked.get((r["track"], 80.0, 2.0))
            if l:
                d = r["lap_time_s"] - l["lap_time_s"]
                checks.append({"check": f"{r['track']}: LD aero = HD aero reproduces locked HD", "diff_s": d,
                               "pass": abs(d) <= SANITY_TOL_S})
        if r["tags"]["check"] == "check_zero_mass":
            s = static.get((r["track"], 80.0))
            if s:
                d = r["lap_time_s"] - s["lap_time_s"]
                checks.append({"check": f"{r['track']}: 0 kg locked HD = no hardware", "diff_s": d,
                               "pass": abs(d) <= SANITY_TOL_S})
    return {"rows": out, "static": static, "locked": locked, "fixed": fixed, "checks": checks, "ideal_bias": bias}


def hw_headline(rows: list[dict]) -> list[str]:
    a = hw_analyze(rows)
    kinds = {k: sum(r.get("kind") == k for r in rows) for k in ("static", "locked", "ideal", "active")}
    lines = ["  done: " + "  ".join(f"{k} {v}" for k, v in kinds.items())]
    if a["checks"]:
        lines.append("  sanity: " + "  ".join(f"{'PASS' if c['pass'] else 'FAIL'} ({c['diff_s']:+.1e} s)" for c in a["checks"]))
    for t in TRACKS:
        for p in sorted({r["tags"]["power_whp"] for r in a["rows"]}):
            sel = [r for r in a["rows"] if r["track"] == t and r["tags"]["power_whp"] == p]
            act = [r for r in sel if r["kind"] == "active"]
            ideal = max((r for r in sel if r["kind"] == "ideal"), key=lambda r: r["gain_vs_none_s"], default=None)
            best = []
            for ms in sorted({r["tags"]["actuator_ms"] for r in act}):
                b = max((r for r in act if r["eligible"] and r["tags"]["actuator_ms"] == ms),
                        key=lambda r: r["gain_vs_none_s"], default=None)
                best.append(f"{ms} ms " + (f"{b['gain_vs_none_s']:+.3f}" if b else "—"))
            lines.append(f"  {t:9s} {p:4g} whp: settled {sum(r['settled'] for r in act):3d}/{len(act):3d}  best "
                         + ("  ".join(best) or "—") + (f"   ideal {ideal['gain_vs_none_s']:+.3f}" if ideal else ""))
    return lines


def hw_summarize(study: Path) -> dict:
    _use_spec_power(study)
    a = hw_analyze(load_rows(study))
    rows = a["rows"]
    # best eligible controller result per hardware combination
    combos = {}
    for r in rows:
        if r["kind"] != "active":
            continue
        k = (r["track"], r["tags"]["power_whp"], r["tags"]["mass_kg"], r["tags"]["actuator_ms"], r["tags"]["drag_cut_pct"])
        cur = combos.get(k)
        if r["eligible"] and (cur is None or r["gain_vs_none_s"] > cur["gain_vs_none_s"]):
            combos[k] = r
    ideal = {(r["track"], r["tags"]["power_whp"], r["tags"]["mass_kg"], r["tags"]["drag_cut_pct"]): r
             for r in rows if r["kind"] == "ideal"}
    cuts = sorted({r["tags"]["drag_cut_pct"] for r in rows})
    md = [f"# DRS hardware study — {study.name}", "",
          "Gain per lap vs **no DRS hardware** (positive = DRS faster). Best of the tested controller settings that "
          f"settled (converged, or a final two-pass swing within {SETTLE_BAND_S * 1000:g} ms or {SETTLE_RELATIVE:.0%} of the "
          "activation gain; midpoint ± half-swing shown) with no latched "
          "faults and tire/transient peaks ≤ 0.5 pts above locked HD. Steering-torque usage is reported only "
          "(its 7 N·m comfort limit is not a measured driver limit). `ideal` = the workbench's ideal benchmark: "
          "LD wherever it accelerates better, instant switching — the most any controller could get. Research "
          "estimates from a quasi-static lap sim, not validated predictions.", ""]
    for c in a["checks"]:
        md.append(f"- Sanity {'PASS' if c['pass'] else '**FAIL**'}: {c['check']} (difference {c['diff_s']:+.2e} s)")
    for p in HW_POWER_WHP:
        md += ["", f"## {p:g} wheel hp", ""]
        head = "| Mass | Actuator | " + " | ".join(f"{t} {c:g}% drag cut" for t in TRACKS for c in cuts) + " |"
        md += [head, "|" + "---|" * (2 + len(TRACKS) * len(cuts))]
        for m in HW_MASS_KG:
            for ms in [round(x * 1000) for x in HW_ACTUATOR_S] + ["ideal"]:
                cells = []
                for t in TRACKS:
                    for c in cuts:
                        r = ideal.get((t, p, m, c)) if ms == "ideal" else combos.get((t, p, m, ms, c))
                        band = f"±{r['band_s']:.3f}" if r and r.get("band_s") else ""
                        cells.append(f"{r['gain_vs_none_s']:+.3f}{band} ({r['tags']['candidate'] or 'ideal'})" if r else "—")
                md.append(f"| {m:g} kg | {ms if ms == 'ideal' else f'{ms} ms'} | " + " | ".join(cells) + " |")
    md += ["", "References (lap time, s): " + "; ".join(
        f"{t} {p:g} whp no hardware {a['static'][(t, p)]['lap_time_s']:.3f}" for t in TRACKS for p in HW_POWER_WHP
        if (t, p) in a["static"])]
    return hw_write(study, md, a)


def hw_write(study: Path, md: list[str], a: dict, **extra) -> dict:
    (study / "report.md").write_text("\n".join(md) + "\n")
    cols = ["track", "kind", "label", "eligible", "flags", "lap_s", "band_s", "gain_vs_none_s", "gain_vs_locked_s",
            "settled", "converged", "coupling_passes", "ld_time_percent", "ld_windows", "shortest_ld_window_s",
            "steering_delta_pts", "max_speed_kmh", "wall_s"]
    with (study / "results.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in sorted(a["rows"], key=lambda r: (r["track"], r["label"])):
            w.writerow(["; ".join(r[c]) if c == "flags" else r.get(c) for c in cols])
    summary = {"study": study.name, "checks": a["checks"], "report": "report.md", "results": "results.csv", **extra}
    (study / "summary.json").write_text(json.dumps(summary, indent=1))
    print("\n".join(md))
    return summary


def gap_summarize(study: Path) -> dict:
    spec = json.loads((study / "hardware-spec.json").read_text())
    names = {c["id"]: c["name"] for c in spec["candidates"]}
    a = hw_analyze(load_rows(study))
    rows = [r for r in a["rows"] if r["tags"]["mass_kg"] == GAP_MASS_KG]
    ideal = {}
    for r in rows:
        if r["kind"] == "ideal":
            b = a["ideal_bias"].get((r["track"], r["tags"]["power_whp"]))
            ideal[(r["track"], r["tags"]["power_whp"])] = {
                **r, "raw_gain_s": r["gain_vs_none_s"], "bias_s": b,
                "gain_vs_none_s": r["gain_vs_none_s"] - b if b is not None else r["gain_vs_none_s"]}

    def best(t, p, ms, cand=None):
        return max((r for r in rows if r["kind"] == "active" and r["eligible"] and r["track"] == t
                    and r["tags"]["power_whp"] == p and r["tags"]["actuator_ms"] == ms
                    and (cand is None or r["tags"]["candidate"] == cand)),
                   key=lambda r: r["gain_vs_none_s"], default=None)

    def cell(r):
        if not r:
            return "—"
        if r["kind"] == "ideal":
            return (f"{r['gain_vs_none_s']:+.3f} (raw {r['raw_gain_s']:+.3f})" if r["bias_s"] is not None
                    else f"{r['gain_vs_none_s']:+.3f} (raw, uncorrected)")
        band = f"±{r['band_s']:.3f}" if r.get("band_s") else ""
        return f"{r['gain_vs_none_s']:+.3f}{band} ({r['tags']['candidate']})"

    def share(r, t, p):
        i = ideal.get((t, p))
        return f"{100 * r['gain_vs_none_s'] / i['gain_vs_none_s']:.0f}%" if r and i and i["gain_vs_none_s"] > 0 else "—"

    ms_all = [round(GAP_INSTANT_S * 1000)] + [round(s * 1000) for s in GAP_ACTUATOR_S]
    md = [f"# DRS gap study — {study.name}", "",
          f"Team LD aero map (45.1% drag-area cut), {GAP_MASS_KG:g} kg added mass. Gain per lap vs **no DRS hardware** "
          "(positive = DRS faster), best eligible setting per cell (same settling and screening rules as the hardware "
          "study). `ideal` = the workbench's ideal benchmark (LD wherever it accelerates better, instant switching), "
          "**bias-corrected**: the benchmark skips the final-lap tire-response refinement, so it beats locked HD even "
          "with LD aero = HD aero; that offset is subtracted (raw value in brackets). "
          "Research estimates from a quasi-static lap sim, not validated predictions; the settings are simulation "
          "candidates, never firmware defaults.", ""]
    for c in a["checks"]:
        md.append(f"- Sanity {'PASS' if c['pass'] else '**FAIL**'}: {c['check']} (difference {c['diff_s']:+.2e} s)")
    for (t, p), b in sorted(a["ideal_bias"].items()):
        md.append(f"- Ideal-benchmark offset, {t} {p:g} whp: LD = HD aero runs {b:.3f} s faster than locked HD")

    p = GAP_INSTANT_WHP
    md += ["", f"## 1. Where the gain goes ({p:g} whp)", "",
           f"A {ms_all[0]} ms actuator removes actuator lag, so what is left between it and `ideal` is the decision logic "
           "(a reactive controller cannot know where braking starts or which corners allow LD).", "",
           "| Course | ideal | " + " | ".join(f"{ms} ms" for ms in ms_all) + " | share of ideal at " +
           " / ".join(f"{ms}" for ms in ms_all) + " ms |", "|" + "---|" * (3 + len(ms_all))]
    for t in TRACKS:
        bs = [best(t, p, ms) for ms in ms_all]
        md.append(f"| {t} | {cell(ideal.get((t, p)))} | " + " | ".join(cell(b) for b in bs) + " | "
                  + " / ".join(share(b, t, p) for b in bs) + " |")

    md += ["", "## 2. Power sweep (break-even)", "",
           "| Power | " + " | ".join(f"{t} no-hardware lap | {t} ideal | " + " | ".join(
               f"{t} {round(s * 1000)} ms" for s in GAP_ACTUATOR_S) for t in TRACKS) + " |",
           "|" + "---|" * (1 + len(TRACKS) * (2 + len(GAP_ACTUATOR_S)))]
    for p in GAP_POWER_WHP:
        cells = []
        for t in TRACKS:
            s = a["static"].get((t, p))
            cells += [f"{s['lap_time_s']:.3f}" if s else "—", cell(ideal.get((t, p)))]
            cells += [cell(best(t, p, round(x * 1000))) for x in GAP_ACTUATOR_S]
        md.append(f"| {p:g} whp | " + " | ".join(cells) + " |")
    md.append("")
    md.append(f"60 whp ran only the earlier winners ({', '.join(c for c in names if not c.startswith('g'))}); "
              "70–80 whp ran every setting.")

    md += ["", "## 3. Fixed wings (no actuator, no added mass)", "",
           "Gain vs the HD wing with no DRS hardware. `fixed_ld` = wing permanently at the team's LD geometry; "
           "`fixed_mid` = coefficients halfway between HD and LD (linear interpolation, **not a CFD result**). "
           "Best DRS at the same power shown for comparison.", "",
           "| Power | Course | fixed_ld | fixed_mid | best DRS 150 ms | best DRS 300 ms |", "|---|---|---|---|---|---|"]
    for p in GAP_WING_WHP:
        for t in TRACKS:
            s = a["static"].get((t, p))
            fx = [a["fixed"].get((t, p, w)) for w in GAP_WINGS]
            md.append(f"| {p:g} whp | {t} | " + " | ".join(
                f"{s['lap_time_s'] - f['lap_time_s']:+.3f}" if s and f else "—" for f in fx) + " | "
                + " | ".join(cell(best(t, p, round(x * 1000))) for x in GAP_ACTUATOR_S) + " |")

    md += ["", f"## 4. Re-tune: settings that hold up across {GAP_TUNE_WHP[0]:g}–{GAP_TUNE_WHP[-1]:g} whp", "",
           "One setting has to serve both courses and whatever the engine ends up making, so settings are ranked by "
           "mean endurance gain over the tuned powers; a setting counts only where it was eligible at every power.", ""]
    robust = {}
    for x in GAP_ACTUATOR_S:
        ms = round(x * 1000)
        md += [f"### {ms} ms actuator", "", "| Setting | endurance mean | endurance worst | autocross mean | autocross worst | name |",
               "|---|---|---|---|---|---|"]
        ranked = []
        for cid in names:
            g = {t: [r["gain_vs_none_s"] for p in GAP_TUNE_WHP for r in [best(t, p, ms, cid)] if r] for t in TRACKS}
            if all(len(g[t]) == len(GAP_TUNE_WHP) for t in TRACKS):
                ranked.append((cid, {t: (sum(v) / len(v), min(v)) for t, v in g.items()}))
        ranked.sort(key=lambda x: -x[1]["endurance"][0])
        robust[ms] = [{"candidate": c, "name": names[c], **{f"{t}_mean_s": v[t][0] for t in TRACKS},
                       **{f"{t}_worst_s": v[t][1] for t in TRACKS}} for c, v in ranked]
        for c, v in ranked[:6]:
            md.append(f"| {c} | {v['endurance'][0]:+.3f} | {v['endurance'][1]:+.3f} | {v['autocross'][0]:+.3f} | "
                      f"{v['autocross'][1]:+.3f} | {names[c]} |")
        md.append("")
    md += ["References (lap time, s): " + "; ".join(
        f"{t} {p:g} whp no hardware {a['static'][(t, p)]['lap_time_s']:.3f}" for t in TRACKS for p in GAP_POWER_WHP
        if (t, p) in a["static"])]
    return hw_write(study, md, a, robust=robust)


# ---------------------------------------------------------------- watch
def tail(path: Path, n: int = 8000) -> str:
    try:
        with path.open("rb") as f:
            f.seek(max(0, path.stat().st_size - n))
            return f.read().decode(errors="replace")
    except OSError:
        return ""


def bar(frac: float, width: int = 36) -> str:
    full = int(frac * width)
    return "█" * full + "░" * (width - full)


def mmss(s: float) -> str:
    s = max(0, int(s))
    return f"{s // 3600}:{s % 3600 // 60:02d}:{s % 60:02d}" if s >= 3600 else f"{s // 60}:{s % 60:02d}"


matlab_ram_gb = matlab_env.matlab_ram_gb


def render(study: Path) -> tuple[str, bool]:
    st = json.loads((study / "status.json").read_text()) if (study / "status.json").exists() else {}
    total = st.get("total", 0)
    rows = load_rows(study)
    now = time.time()
    lines = [f"DRS study  {study.name}   phase: {st.get('phase', '?')}   elapsed {mmss(now - st.get('started', now))}"]
    if st.get("phase") == "preparing":
        if st.get("type") == "hardware":
            lines.append(f"  building vehicle + track per course/power: {len(list((study / 'prepared').glob('*.mat')))}"
                         f"/{st.get('prepare_total', '?')} ready")
        else:
            lines.append("  reference laps (locked HD + no hardware) …  " + (tail(study / "logs" / "prepare.log", 300).strip().splitlines() or [""])[-1][:90])
    frac = len(rows) / total if total else 0
    eta = ""
    if rows and st.get("running_since"):
        rate = len(rows) / max(1, now - st["running_since"])
        eta = f"   ETA ~{mmss((total - len(rows)) / rate)}" if rate and len(rows) < total else ""
    per = "  ".join(f"{t} {sum(r.get('track') == t for r in rows)}" for t in TRACKS)
    lines.append(f"[{bar(frac)}] {len(rows)}/{total} tasks ({per}){eta}")
    if st.get("plan") == "switching":
        import drs_switching
        headline = drs_switching.headline(rows)
    elif st.get("plan") == "zones":
        import drs_zones
        headline = drs_zones.headline(rows)
    else:
        headline = hw_headline(rows) if st.get("type") == "hardware" else []
    for line in headline:
        lines.append(line)
    for t in (TRACKS if st.get("type") != "hardware" else ()):
        ok = [r for r in rows if r.get("track") == t and not r.get("error")]
        elig = [r for r in ok if not screen(r)]
        best = max(elig, key=lambda r: r["gain_vs_static_s"], default=None)
        lines.append(f"  {t:9s} converged {sum(r['converged'] for r in ok):3d}  eligible {len(elig):3d}  best vs no hardware: "
                     + (f"{best['gain_vs_static_s']:+.3f} s ({best['candidate_id']})" if best else "—"))
    errs = sum(1 for r in rows if r.get("error"))
    if errs:
        lines.append(f"  ! {errs} task(s) failed in MATLAB — see tasks/*.json")
    passes = st.get("coupling_passes") or "?"
    lines.append(f"workers ({st.get('workers', '?')}):")
    for w in range(1, (st.get("workers") or 0) + 1):
        log = tail(study / "logs" / f"worker-{w}.log", 1 << 20)  # one task can print >10 KB
        if "WORKER_EXIT" in log:
            state = "finished"
        elif "TASK_START" in log:
            seg = log[log.rindex("TASK_START"):]
            _, tid, track, cid = seg.splitlines()[0].split()[:4]
            if "TASK_DONE" in seg:
                state = "picking next task"
            else:
                p = seg.count("COUPLING_RESIDUAL")
                age = now - (study / "logs" / f"worker-{w}.log").stat().st_mtime
                state = f"{track:9s} {cid}  coupling pass {p + 1}/{passes}" + (f"  (quiet {int(age)} s)" if age > 60 else "")
        elif (study / "logs" / f"worker-{w}.log").exists():
            state = "starting MATLAB / loading references"
        else:
            state = "waiting"
        lines.append(f"  w{w}  {state}")
    ram = matlab_ram_gb()
    if ram is not None:
        lines.append(f"MATLAB RAM in use: {ram:.1f} GB")
    left = outstanding(study)
    finished = st.get("phase") == "failed" or (st.get("phase") == "done" and (left == 0 or not ram))
    if finished:
        lines.append(f"\nFinished. Results: {study.relative_to(ROOT)}/" + ("report.md" if st.get("type") == "hardware" else "ranking.csv"))
    return "\n".join(lines), finished


def watch(args) -> None:
    if args.study:
        study = STUDIES / args.study
    else:
        dirs = [d for d in STUDIES.glob("*") if (d / "status.json").exists()] if STUDIES.exists() else []
        if not dirs:
            sys.exit("no studies yet")
        study = max(dirs, key=lambda d: (d / "status.json").stat().st_mtime)
    try:
        while True:
            text, finished = render(study)
            sys.stdout.write("\x1b[H\x1b[2J" + text + "\n")
            sys.stdout.flush()
            if finished or args.once:
                return
            time.sleep(2)
    except KeyboardInterrupt:
        pass  # only the view stops; the study keeps running


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--config", required=True)
    r.add_argument("--name", required=True)
    r.add_argument("--workers", type=int, default=matlab_env.suggested_workers(),
                   help="parallel MATLABs (default: what this computer's cores and memory allow)")
    r.add_argument("--candidates", type=int, default=60)
    r.add_argument("--seed", type=int, default=20261111)
    r.add_argument("--resume", action="store_true", help="continue an interrupted study (finished tasks are kept)")
    w = sub.add_parser("watch")
    w.add_argument("study", nargs="?")
    w.add_argument("--once", action="store_true")
    h = sub.add_parser("hardware", help="power x mass x actuator time x drag cut study")
    h.add_argument("--config", required=True)
    h.add_argument("--name", required=True)
    h.add_argument("--candidates-from", required=True, help="earlier settings study to take DRS settings from")
    h.add_argument("--candidate-ids", nargs="+", required=True)
    h.add_argument("--workers", type=int, default=matlab_env.suggested_workers(),
                   help="parallel MATLABs (default: what this computer's cores and memory allow)")
    h.add_argument("--resume", action="store_true")
    h.add_argument("--plan", choices=("hardware", "gap"), default="hardware",
                   help="gap: 70-80 whp gap study (instant actuator, power sweep, fixed wings, re-tune)")
    h.add_argument("--retune", type=int, default=17, help="gap plan: new settings sampled from GAP_GRID")
    h.add_argument("--seed", type=int, default=20261112)
    h.add_argument("--power-whp", type=float, nargs="+", help="hardware plan: wheel-power levels (default 48.3 80)")
    aw = sub.add_parser("add-workers")
    aw.add_argument("study")
    aw.add_argument("--count", type=int, default=2)
    aw.add_argument("--nice", type=int, default=5)
    sw = sub.add_parser("switching", help="when should DRS switch? opening delay x re-open lockout x lateral-g gate, "
                        "plus a perfect-preview DRS-zones benchmark (scripts/drs_switching.py)")
    sw.add_argument("--config", required=True)
    sw.add_argument("--name", required=True)
    sw.add_argument("--workers", type=int, default=matlab_env.suggested_workers(),
                    help="parallel MATLABs (default: what this computer's cores and memory allow)")
    sw.add_argument("--resume", action="store_true")
    sw.add_argument("--dry-run", action="store_true", help="write the task list and stop")
    zo = sub.add_parser("zones", help="distance-based DRS zones (kr27-01ZONE-dec): zone map from a reference lap, corner-exit "
                        "gates, position error (scripts/drs_zones.py)")
    zo.add_argument("--config", required=True)
    zo.add_argument("--name", required=True)
    zo.add_argument("--workers", type=int, default=matlab_env.suggested_workers(),
                    help="parallel MATLABs (default: what this computer's cores and memory allow)")
    zo.add_argument("--resume", action="store_true")
    zo.add_argument("--dry-run", action="store_true", help="write the task list and stop")
    zo.add_argument("--variant", choices=("power-on", "straights", "refine", "debounce"), default="power-on",
                    help="straights: zones also below a lateral-g limit, with pre-close variants (kr27-02ZONE-iter)")
    s = sub.add_parser("summary")
    s.add_argument("study")
    a = ap.parse_args()
    if a.cmd in ("run", "hardware", "add-workers", "switching", "zones"):
        import drs_switching
        import drs_zones
        with matlab_env.keep_awake():  # a sleeping laptop stalls every worker
            sys.exit({"run": run, "hardware": hardware, "add-workers": add_workers,
                      "switching": drs_switching.switching, "zones": drs_zones.zones}[a.cmd](a))
    if a.cmd == "run":
        sys.exit(run(a))
    elif a.cmd == "watch":
        watch(a)
    elif a.cmd == "hardware":
        sys.exit(hardware(a))
    elif a.cmd == "add-workers":
        sys.exit(add_workers(a))
    elif json.loads((STUDIES / a.study / "status.json").read_text()).get("type") == "hardware":
        hw_report(STUDIES / a.study)
    else:
        print_summary(summarize(STUDIES / a.study))


if __name__ == "__main__":
    main()
