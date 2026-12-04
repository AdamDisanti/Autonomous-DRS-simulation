"""MATLAB lap sims (the DRS workbench) on any computer: Windows, macOS or Linux. Normally run through aero.py:

    py aero.py matlab doctor              # Windows (python3 aero.py ... on macOS): is everything in place?
    py aero.py matlab doctor --validate   #   ...and does this computer reproduce the team's reference lap?
    py aero.py matlab run --name my-test --hd 4.016,1.577,52,1.106 --ld 3,1,62,0.963
                                          # both tracks: DRS working / locked in HDF / no hardware
    py aero.py matlab run --name fast-open --speed 50 --throttle 40      # same aero, other DRS triggers
    py aero.py matlab study run --name 2026-12-05_round1                 # 60 trigger settings, both tracks
    py aero.py matlab study hardware --name ... --candidates-from ... --candidate-ids c15 c26 --power-whp 80
    py aero.py matlab study watch         # progress of the newest study
    py aero.py matlab tracks              # (re)build the Python lap sim's tracks from the workbench
    py aero.py matlab pack                # (whoever has the workbench) zip it for a teammate
    py aero.py matlab install <kit.zip>   # (teammate) unpack that zip into the right folders

Everything lands in results/ (gitignored). A `run` also copies each "DRS working" lap into
car_data/matlab_simulated/, so it shows up in the dashboard's Pit wall -> MATLAB sim replay list.
Lap times are research estimates from a quasi-static lap sim, not validated predictions.
See docs/matlab_sims.md.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import threading
import time
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))

from active_aero_sim import matlab_env  # noqa: E402
from active_aero_sim.lapsim import AeroMode, Triggers  # noqa: E402
from active_aero_sim.lapsim_matlab import REPLAY_ROOT, TRACKS, build_config, export_replay, run_strategy, run_workbench  # noqa: E402
from active_aero_sim.run_names import next_number, run_name  # noqa: E402

RUNS = ROOT / "results" / "drs_workbench" / "runs"
SHARE = ROOT / "results" / "share"
TRACK_CSV = {t: ROOT / "car_data" / "tracks" / f"lapsim_{t}_2026.csv" for t in TRACKS}
KIT_ROOTS = ("Lap sim/drs_workbench/", "car_data/tracks/")
KIT_SKIP = ("/cache/", "/__pycache__/", ".asv", ".DS_Store")
SCENARIOS = ("active", "locked_hd", "static_hd")
SCENARIO_NAMES = {"active": "DRS working", "locked_hd": "hardware locked in HDF", "static_hd": "no DRS hardware"}


def say(msg: str = "") -> None:
    print(msg, flush=True)


def rel(p: Path) -> str:
    try:
        return str(p.relative_to(ROOT))
    except ValueError:
        return str(p)


# ---------------------------------------------------------------- doctor
def cmd_doctor(args) -> int:
    ok = True

    def line(good: bool | None, what: str, detail: str = "") -> None:
        nonlocal ok
        tag = {True: " OK ", False: "MISS", None: "WARN"}[good]
        ok = ok and good is not False
        say(f"[{tag}] {what}" + (f": {detail}" if detail else ""))

    say("MATLAB lap sim setup check\n")
    line(True, "Python", sys.version.split()[0])
    exe = matlab_env.find_matlab()
    if exe:
        line(True, "MATLAB", f"{matlab_env.matlab_release(exe) or 'release unknown'} at {exe}")
    else:
        line(False, "MATLAB", "not found. Install MATLAB (base MATLAB only, no toolboxes needed), or set "
                              "MATLAB_EXE to the full path of matlab.exe")
    wb = matlab_env.WORKBENCH
    if (wb / "engine").is_dir():
        missing = [p for p in ("engine/inputs/ArtemisVehicleDynamics_Vehicle_Template.xlsx",
                               "engine/Tire Data/LCO.xlsx", "engine/OpenTRACK Tracks") if not (wb / p).exists()]
        line(not missing, "DRS workbench", rel(wb) if not missing else "incomplete, missing " + ", ".join(missing))
    else:
        line(False, "DRS workbench", f"{rel(wb)} not found. It is not in git (licensed tire data): get the team's "
                                     "MATLAB kit zip and run `aero.py matlab install <zip>`")
    cfgs = sorted(p.name for p in matlab_env.TEAM_CONFIGS.glob("team-*.json"))
    line(matlab_env.CURRENT_CONFIG.exists(), "Team workbench configs", ", ".join(cfgs) or "none in config/workbench/")
    have = [t for t, p in TRACK_CSV.items() if p.exists()]
    line(None if len(have) < len(TRACKS) else True, "Python lap sim tracks",
         ", ".join(have) if len(have) == len(TRACKS) else
         f"have {have or 'none'}; run `aero.py matlab tracks` (the dashboard's lap sim only offers the synthetic track without them)")
    ram = matlab_env.total_ram_gb()
    line(True, "Parallel MATLAB workers this computer can take",
         f"{matlab_env.suggested_workers()} ({os.cpu_count()} cores, {ram:.0f} GB RAM)" if ram else str(matlab_env.suggested_workers()))
    path = str(ROOT)
    if "onedrive" in path.lower() or "dropbox" in path.lower() or "icloud" in path.lower():
        line(None, "Repo location", "inside a synced folder; move the clone out (results/ fills with large files and "
                                    "sync clients lock files MATLAB is writing)")
    if sys.platform == "win32" and len(path) > 120:
        line(None, "Repo path length", f"{len(path)} characters; study output paths can pass Windows' 260 limit. "
                                       "Clone closer to C:\\ (e.g. C:\\fsae\\embedded-software)")
    if not ok:
        say("\nFix the MISS lines above, then run this again.")
        return 1
    if not args.validate:
        say("\nAll set. Add --validate to check this computer reproduces the team's reference lap (~2 min).")
        return 0
    return validate(full=args.full)


def validate(full: bool) -> int:
    ref = json.loads(matlab_env.REFERENCE_LAPS.read_text())
    want, tol = ref["laps"]["autocross"]["locked_hd"], ref["tolerance_s"]
    out = ROOT / "results" / "drs_workbench" / "validate" / time.strftime("%Y%m%d_%H%M%S")
    cfg = json.loads((matlab_env.TEAM_CONFIGS / ref["config"]).read_text())
    cfg["track"] = "autocross"
    out.mkdir(parents=True, exist_ok=True)
    (out / "config.json").write_text(json.dumps(cfg, indent=1))
    say(f"\nRunning the team config's autocross lap locked in HDF (reference {want:.3f} s)… MATLAB start-up takes a while.")
    t0 = time.monotonic()
    try:
        got = run_workbench(out / "config.json", out, ("locked_hd",))["locked_hd"]["lap_time_s"]
    except Exception as e:  # noqa: BLE001
        say(f"[FAIL] MATLAB run failed: {e}\n       full log: {rel(out / 'matlab.log')}")
        return 1
    good = abs(got - want) <= tol
    say(f"[{'PASS' if good else 'FAIL'}] autocross locked HDF: {got:.3f} s vs reference {want:.3f} s "
        f"(tolerance {tol} s, {time.monotonic() - t0:.0f} s)")
    if not good:
        say("       Different workbench files or MATLAB release from the reference. Compare the kit date and "
            f"MATLAB release (reference made on {ref['_note'].split('MATLAB ')[1].split(',')[0]}).")
        return 1
    if full:
        say("Running the workbench's own validation (engine/W_Validate: unit tests + static reference lap)…")
        vout = out / "w_validate"
        vout.mkdir()
        script = f"addpath({matlab_env.mq(matlab_env.WORKBENCH / 'engine')}); W_Validate({matlab_env.mq(vout)});"
        with (vout / "matlab.log").open("w") as log:
            r = subprocess.run(matlab_env.batch_command(script), cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        passed = r.returncode == 0 and "WORKBENCH_REFERENCE_VALIDATED" in (vout / "matlab.log").read_text(errors="replace")
        say(f"[{'PASS' if passed else 'FAIL'}] workbench W_Validate (log: {rel(vout / 'matlab.log')})")
        if not passed:
            return 1
    say("\nThis computer reproduces the team's MATLAB results.")
    return 0


# ---------------------------------------------------------------- run
def _floats(text: str, n: int, what: str) -> list[float]:
    try:
        vals = [float(x) for x in text.split(",")]
    except ValueError:
        vals = []
    if len(vals) != n:
        raise SystemExit(f"--{what} needs {n} comma-separated numbers: Cl,Cd,front%,area_m2 (e.g. 4.016,1.577,52,1.106)")
    return vals


def modes_from_config(cfg: dict) -> tuple[AeroMode, AeroMode]:
    a, m = cfg["aero"]["area_m2"], cfg["aero"]["modes"]
    return (AeroMode(m["HD"]["cl_down"], m["HD"]["cd"], m["HD"]["front_fraction"] * 100, a),
            AeroMode(m["LD"]["cl_down"], m["LD"]["cd"], m["LD"]["front_fraction"] * 100, a))


def triggers_from_config(cfg: dict) -> Triggers:
    t = cfg["thresholds"]
    return Triggers(t["ld_enter_speed_kmh"], t["ld_enter_throttle_pct"], t["ld_enter_max_brake_pct"],
                    t["ld_enter_max_abs_steer_deg"])


def run_configs(args) -> dict[str, dict]:
    """Build one workbench config per track from --config plus any overrides. {track: config}."""
    base_path = Path(args.config) if args.config else matlab_env.CURRENT_CONFIG
    base = json.loads(base_path.read_text())
    hd, ld = modes_from_config(base)
    if args.hd:
        hd = AeroMode(*_floats(args.hd, 4, "hd"))
    if args.ld:
        ld = AeroMode(*_floats(args.ld, 4, "ld"))
    trig = triggers_from_config(base)
    for attr, val in (("speed_kmh", args.speed), ("throttle_pct", args.throttle), ("brake_pct", args.brake),
                      ("steer_deg", args.steer)):
        if val is not None:
            setattr(trig, attr, float(val))
    out = {}
    for track in args.tracks:
        cfg = build_config(base, hd, ld, trig, track)
        cfg["name"] = f"{args.name} ({track}) from {base_path.name}"
        cfg["aero"]["provenance"] = (f"aero.py matlab run --name {args.name}: HD {hd.cl}/{hd.cd}/{hd.front_pct}%/"
                                     f"{hd.area_m2} m2, LD {ld.cl}/{ld.cd}/{ld.front_pct}%/{ld.area_m2} m2 "
                                     "(LD re-referenced to the HD area keeping CL*A and CD*A)")
        out[track] = cfg
    return out


def cmd_run(args) -> int:
    if not re.fullmatch(r"[A-Za-z0-9._-]+", args.name):
        raise SystemExit("--name may only use letters, digits, '.', '_' and '-'")
    root = RUNS / args.name
    if root.exists() and not args.force:
        raise SystemExit(f"{rel(root)} already exists; pick another --name (or --force to overwrite)")
    cfgs = run_configs(args)
    for track, cfg in cfgs.items():
        (root / track).mkdir(parents=True, exist_ok=True)
        (root / track / "config.json").write_text(json.dumps(cfg, indent=1))
    if args.dry_run:
        say(f"Configs written under {rel(root)} (dry run, MATLAB not started).")
        return 0
    ok, why = matlab_env.availability()
    if not ok:
        raise SystemExit(why)
    say(f"Running {', '.join(args.tracks)} ({', '.join(args.scenarios)}) in parallel; usually 2-6 minutes…")
    results, errors = {}, {}

    def one(track):
        try:
            results[track] = run_workbench(root / track / "config.json", root / track, tuple(args.scenarios), 3600)
        except Exception as e:  # noqa: BLE001
            errors[track] = str(e)

    t0 = time.monotonic()
    with matlab_env.keep_awake():
        threads = [threading.Thread(target=one, args=(t,)) for t in args.tracks]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
    lines = report(args, results, errors, time.monotonic() - t0)
    (root / "summary.md").write_text("\n".join(lines) + "\n")
    (root / "summary.json").write_text(json.dumps({"results": results, "errors": errors}, indent=1))
    if not args.no_replay:
        num = None  # one run over both tracks shares its number: kr27-07REACT-autocross / -endurance
        for track in results:
            if "active" in results[track]:
                try:
                    strategy = run_strategy(json.loads((root / track / "config.json").read_text()))
                    num = num or next_number(strategy, REPLAY_ROOT)
                    act = results[track]["active"]
                    base = results[track].get("locked_hd")
                    run = export_replay(root / track, run_name(num, strategy, track), manifest={
                        "matlab_run": args.name, "aero_map": "workbench config", "lap_time_s": act.get("lap_time_s"),
                        **({"locked_hd_lap_time_s": base["lap_time_s"],
                            "gain_vs_locked_s": round(base["lap_time_s"] - act["lap_time_s"], 4)} if base else {}),
                        "made_by": "aero.py matlab run"})
                    say(f"Replay: dashboard -> Pit wall -> MATLAB sim -> {run.name}")
                except Exception as e:  # noqa: BLE001
                    say(f"(not added to the replay list: {e})")
    say(f"Saved: {rel(root / 'summary.md')}")
    return 1 if errors else 0


def report(args, results: dict, errors: dict, secs: float) -> list[str]:
    cols = [s for s in SCENARIOS if s in args.scenarios]
    lines = [f"# MATLAB run {args.name}", "", "Lap time per lap (s). Research estimates from the DRS workbench.", "",
             "| Track | " + " | ".join(SCENARIO_NAMES[c] for c in cols) + " | DRS vs locked HDF | DRS vs no hardware |",
             "|---" * (len(cols) + 3) + "|"]
    for track in args.tracks:
        r = results.get(track)
        if not r:
            lines.append(f"| {track} | failed: {errors.get(track, '?')[:80]} |")
            continue
        cell = lambda s: f"{r[s]['lap_time_s']:.3f}" + ("" if r[s]["converged"] else "*") if s in r else "-"  # noqa: E731
        gain = lambda a, b: f"{r[b]['lap_time_s'] - r[a]['lap_time_s']:+.3f}" if a in r and b in r else "-"  # noqa: E731
        lines.append(f"| {track} | " + " | ".join(cell(c) for c in cols) +
                     f" | {gain('active', 'locked_hd')} | {gain('active', 'static_hd')} |")
    lines += ["", "Positive gain = DRS faster. * = the DRS/aero coupling did not fully settle (typically within ±0.01 s).",
              f"Took {secs / 60:.1f} min."]
    say("\n" + "\n".join(lines[2:]))
    return lines


# ---------------------------------------------------------------- study (drs_study.py)
def cmd_study(rest: list[str]) -> int:
    if rest and rest[0] in ("run", "hardware", "switching", "zones") and "--config" not in rest and "-h" not in rest and "--help" not in rest:
        rest = [*rest, "--config", str(matlab_env.CURRENT_CONFIG)]
    if rest and rest[0] == "watch" and len(rest) == 1:
        studies = sorted((ROOT / "results/drs_workbench/studies").glob("*/status.json"), key=lambda p: p.stat().st_mtime)
        if studies:
            rest = ["watch", studies[-1].parent.name]
    return subprocess.run([sys.executable, str(ROOT / "scripts" / "drs_study.py"), *rest], cwd=ROOT).returncode


# ---------------------------------------------------------------- tracks
def cmd_tracks(args) -> int:
    """Racing-line curvature for the Python lap sim, taken from a workbench lap of each course."""
    out = RUNS / f"tracks-{time.strftime('%Y%m%d_%H%M%S')}"
    traces = {}
    for track in TRACKS:
        hits = [] if args.rerun else sorted(
            (ROOT / "results" / "drs_workbench").glob(f"**/{track}/locked_hd/*_lap_trace.csv"),
            key=lambda p: p.stat().st_mtime)
        if hits:
            traces[track] = hits[-1]
    missing = [t for t in TRACKS if t not in traces]
    if missing:
        ok, why = matlab_env.availability()
        if not ok:
            raise SystemExit(why)
        say(f"Running a locked-HDF lap of {', '.join(missing)} to get the racing line…")
        ns = argparse.Namespace(name=out.name, config=None, hd=None, ld=None, speed=None, throttle=None, brake=None,
                                steer=None, tracks=missing, scenarios=["locked_hd"], force=False, dry_run=False,
                                no_replay=True)
        if cmd_run(ns):
            return 1
        for track in missing:
            traces[track] = sorted((out / track / "locked_hd").glob("*_lap_trace.csv"))[0]
    import csv
    for track, src in traces.items():
        dst = TRACK_CSV[track]
        dst.parent.mkdir(parents=True, exist_ok=True)
        with src.open(newline="") as f, dst.open("w", newline="") as o:
            w = csv.writer(o)
            w.writerow(["distance_m", "curvature_1_per_m", "x_m", "y_m"])
            for r in csv.DictReader(f):
                w.writerow([r["Distance_m"], r["Curvature_1_per_m"], r["TrackX_m"], r["TrackY_m"]])
        say(f"{rel(dst)}  <- {rel(src)}")
    say("Restart the dashboard to see the tracks in the lap sim.")
    return 0


# ---------------------------------------------------------------- pack / install
def kit_files() -> list[tuple[Path, str]]:
    files = []
    for base in KIT_ROOTS:
        folder = ROOT / base
        if not folder.is_dir():
            continue
        for p in sorted(folder.rglob("*")):
            arc = p.relative_to(ROOT).as_posix()
            if p.is_file() and not any(s in "/" + arc for s in KIT_SKIP):
                if base == "car_data/tracks/" and not p.name.startswith("lapsim_"):
                    continue
                files.append((p, arc))
    return files


KIT_README = """Active aero MATLAB kit ({date})

TEAM USE ONLY. Contains the DRS workbench (GPL MATLAB) and licensed tire data (LCO / TTC):
do not post it publicly or commit it to git.

Install: put this zip anywhere, then from the repo folder run
    py aero.py matlab install <path to this zip>        (Windows)
    python3 aero.py matlab install <path to this zip>   (macOS)
then
    py aero.py matlab doctor --validate
"""


def cmd_pack(args) -> int:
    files = kit_files()
    if not any(a.startswith("Lap sim/") for _, a in files):
        raise SystemExit("No workbench to pack: Lap sim/drs_workbench is missing on this computer.")
    SHARE.mkdir(parents=True, exist_ok=True)
    dst = Path(args.out) if args.out else SHARE / f"active-aero-matlab-kit-{time.strftime('%Y-%m-%d')}.zip"
    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("KIT_README.txt", KIT_README.format(date=time.strftime("%Y-%m-%d")))
        for p, arc in files:
            z.write(p, arc)
    say(f"{rel(dst)}  ({dst.stat().st_size / 1e6:.0f} MB, {len(files)} files)")
    say("Send it to teammates privately (shared drive, not git or a public link): it holds licensed tire data.")
    return 0


def safe_members(z: zipfile.ZipFile) -> list[zipfile.ZipInfo]:
    out = []
    for m in z.infolist():
        name = m.filename.replace("\\", "/")
        if m.is_dir() or name == "KIT_README.txt":
            continue
        parts = name.split("/")
        if name.startswith("/") or ".." in parts or ":" in parts[0] or not name.startswith(KIT_ROOTS):
            raise SystemExit(f"Refusing to install: unexpected path in the zip: {m.filename!r}")
        out.append(m)
    return out


def cmd_install(args) -> int:
    src = Path(args.zip)
    if not src.is_file():
        raise SystemExit(f"{src} not found")
    with zipfile.ZipFile(src) as z:
        members = safe_members(z)
        if not any(m.filename.startswith("Lap sim/drs_workbench/engine/") for m in members):
            raise SystemExit("That zip has no Lap sim/drs_workbench/engine/: not a MATLAB kit made by `aero.py matlab pack`.")
        if (matlab_env.WORKBENCH / "engine").exists() and not args.force:
            raise SystemExit(f"{rel(matlab_env.WORKBENCH)} already exists. Re-run with --force to overwrite it with the kit.")
        for m in members:
            target = ROOT / m.filename
            target.parent.mkdir(parents=True, exist_ok=True)
            with z.open(m) as fsrc, target.open("wb") as fdst:
                fdst.write(fsrc.read())
    say(f"Installed {len(members)} files into Lap sim/drs_workbench and car_data/tracks.\n")
    return cmd_doctor(argparse.Namespace(validate=False, full=False))


# ---------------------------------------------------------------- main
def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "study":
        return cmd_study(argv[1:])
    ap = argparse.ArgumentParser(prog="aero.py matlab", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("doctor", help="check MATLAB, the workbench and configs are in place")
    d.add_argument("--validate", action="store_true", help="also run the reference autocross lap and compare (~2 min)")
    d.add_argument("--full", action="store_true", help="with --validate: also the workbench's own W_Validate (~5 min)")
    r = sub.add_parser("run", help="run one aero map / trigger setting on both tracks")
    r.add_argument("--name", default=time.strftime("run-%Y%m%d_%H%M%S"), help="folder name under results/drs_workbench/runs/")
    r.add_argument("--config", help="workbench config to start from (default: config/workbench/team-aoa-2026-11-29.json)")
    r.add_argument("--hd", help="HDF aero: Cl,Cd,front%%,area_m2 (default: from the config)")
    r.add_argument("--ld", help="LD aero: Cl,Cd,front%%,area_m2 (default: from the config)")
    r.add_argument("--speed", type=float, help="DRS opens above this speed, km/h")
    r.add_argument("--throttle", type=float, help="DRS opens only at or above this throttle, %%")
    r.add_argument("--brake", type=float, help="DRS opens only at or below this brake, %%")
    r.add_argument("--steer", type=float, help="DRS opens only at or below this road-wheel angle, deg")
    r.add_argument("--tracks", nargs="+", choices=TRACKS, default=list(TRACKS))
    r.add_argument("--scenarios", nargs="+", choices=SCENARIOS, default=list(SCENARIOS))
    r.add_argument("--no-replay", action="store_true", help="don't copy the laps into the dashboard's replay list")
    r.add_argument("--force", action="store_true", help="overwrite an existing run of the same name")
    r.add_argument("--dry-run", action="store_true", help="write the configs only, don't start MATLAB")
    t = sub.add_parser("tracks", help="(re)build car_data/tracks/lapsim_*.csv for the Python lap sim")
    t.add_argument("--rerun", action="store_true", help="run fresh laps instead of reusing earlier results")
    p = sub.add_parser("pack", help="zip the workbench + tracks to hand to a teammate")
    p.add_argument("--out", help="zip path (default: results/share/active-aero-matlab-kit-<date>.zip)")
    i = sub.add_parser("install", help="unpack a kit zip from `pack` into this repo")
    i.add_argument("zip")
    i.add_argument("--force", action="store_true", help="overwrite an existing Lap sim/drs_workbench")
    sub.add_parser("study", help="parallel trigger / hardware studies (scripts/drs_study.py; see its --help)")
    args = ap.parse_args(argv)
    return {"doctor": cmd_doctor, "run": cmd_run, "tracks": cmd_tracks, "pack": cmd_pack,
            "install": cmd_install}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
