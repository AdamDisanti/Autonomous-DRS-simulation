"""DRS switching study: when should DRS open and close, judged on lap time AND on how cleanly it switches.

    aero.py matlab study switching --name 2026-12-04_switching     (or: python3 scripts/drs_study.py switching ...)

Why: a lap-time-only search rewards opening for every scrap of straight. The workbench charges nothing
for a switch, so the "best" settings open for ~0.3 s, the flaps arrive at LD and are told to close
again. This study scores each setting on both, and finds the shortest time at LD that is still worth a switch.

What it runs (team config: 80 whp, 2 kg, 0.3 s actuator; both courses), on the UCF-patched controller
(scripts/workbench_patch.py; with its additions off it reproduces the reference laps, checked below):

  reactive  2 trigger sets x opening delay (5) x re-open lockout (4) x lateral-g opening gate (3)
            Closing is never delayed: the exit gates, exit dwell and immediate-HD guards stay as configured.
  zones     perfect-preview benchmark: LD only on stretches inside the hold limits that last at least
            N s (9 values), opened at the start and closed so the flaps are home when the stretch ends.
            Shows what known DRS zones (GPS) could do; a car can't run it reactively.
  refs      no DRS hardware (static) and hardware locked at HD, per course

Each DRS opening is measured (scripts/matlab/drs_task_worker.m `opening_metrics`): commanded, reached LD,
told to close, back at HD, time held at full LD, and the worst lateral g / brake while not at HD.

Results in results/drs_workbench/studies/<name>/: report.md, results.csv, openings.csv, trade_off_<track>.png.
Research estimates from a quasi-static lap sim with ideal sensors (real sensor noise only adds switching):
never firmware defaults (CLAUDE.md section 4).
"""
from __future__ import annotations

import copy
import csv
import json
import statistics
import sys
from pathlib import Path

import drs_study as D

SETS = {  # trigger sets: (speed km/h, throttle %, steering deg, lift %) or None = the config's own gates
    "team": None,
    "r1": (70, 65, 3, 40),  # 2026-11-29 trigger study's best endurance setting (c15)
}
DWELL_S = (0.025, 0.1, 0.2, 0.35, 0.5)      # opening delay: entry gates must hold this long
LOCKOUT_S = (0.0, 0.5, 1.0, 2.0)            # minimum time after a close command before re-opening
AY_ENTER_G = (0.3, 0.5, 0.8)                # lateral-g opening gate (closing gate stays at the set's own)
ZONE_MIN_S = (0.0, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0)  # zones: shortest stretch used
ZONE_CLOSE = {"early": -1.0, "at_end": 0.0}  # close so the flaps are home when the stretch ends / start closing at its end
POWER_WHP, MASS_KG, ACTUATOR_S = 80.0, 2.0, 0.3
ENDURANCE_LAPS = 10                          # endurance event ~ 10 laps (docs/matlab_sims.md)
VALUE_FLOOR_S = 0.005                        # an opening worth less than this per lap isn't worth a cycle (team choice)
USEFUL_HOLD_S = 0.5                          # "useful" opening for the reactive table: held full LD at least this long
HOLD_GRID = [round(0.1 * i, 1) for i in range(0, 31)]


# ---------------------------------------------------------------- tasks
def set_settings(base: dict, set_name: str, ay: float, dwell: float) -> tuple[dict, dict]:
    th0, tm0 = base["thresholds"], base["timing"]
    spec = SETS[set_name]
    if spec is None:
        th, tm = copy.deepcopy(th0), copy.deepcopy(tm0)
    else:
        speed, throttle, steer, lift = spec
        c = D.settings(th0, tm0, set_name, speed, throttle, 0.8, steer, dwell, lift)
        th, tm = c["thresholds"], c["timing"]
    th["ld_enter_max_abs_ay_g"] = min(ay, th["ld_exit_abs_ay_g"])
    tm["ld_enter_s"] = dwell
    return th, tm


def reactive_settings(base: dict, set_name: str, dwell: float, lockout: float, ay: float) -> dict:
    th, tm = set_settings(base, set_name, ay, dwell)
    tm.update(ld_min_hd_s=lockout, zone_preview=False)
    cid = f"{set_name}-d{round(dwell * 1000)}-l{round(lockout * 1000)}-a{ay:g}"
    return {"id": cid, "name": f"{set_name}: open after {dwell * 1000:g} ms, re-open lockout {lockout:g} s, "
                                f"open below {ay:g} g", "thresholds": th, "timing": tm}


def zone_settings(base: dict, set_name: str, min_s: float, close: str = "early") -> dict:
    th, tm = set_settings(base, set_name, base["thresholds"]["ld_enter_max_abs_ay_g"], 1e-6)
    # dwell_step fires when elapsed >= required, so 0 would fire even with the gate false: use 1 us
    tm.update(zone_preview=True, zone_min_window_s=min_s, zone_close_lead_s=ZONE_CLOSE[close], ld_enter_s=1e-6,
              ld_exit_s=1e-6, ld_min_hd_s=0.0)
    return {"id": f"{set_name}-zones{min_s:g}-{close}", "thresholds": th, "timing": tm,
            "name": f"{set_name}: DRS zones >= {min_s:g} s (perfect preview, close {close.replace('_', ' ')})"}


def switching_tasks(base: dict) -> list[dict]:
    refs, work = [], []
    for track in D.TRACKS:
        refs.append(D.hw_task(base, "static", track, POWER_WHP, MASS_KG, ACTUATOR_S, None))
        refs.append(D.hw_task(base, "locked", track, POWER_WHP, MASS_KG, ACTUATOR_S, None))
    for track in D.TRACKS:  # endurance first: long tasks start early so the queue drains evenly
        for set_name in SETS:
            for close in ZONE_CLOSE:
                for min_s in ZONE_MIN_S:
                    t = D.hw_task(base, "active", track, POWER_WHP, MASS_KG, ACTUATOR_S, None,
                                  zone_settings(base, set_name, min_s, close))
                    t["tags"].update(mode="zones", set=set_name, zone_min_s=min_s, zone_close=close)
                    work.append(t)
            for dwell in DWELL_S:
                for lockout in LOCKOUT_S:
                    for ay in AY_ENTER_G:
                        c = reactive_settings(base, set_name, dwell, lockout, ay)
                        t = D.hw_task(base, "active", track, POWER_WHP, MASS_KG, ACTUATOR_S, None, c)
                        is_ref = set_name == "team" and abs(dwell - base["timing"]["ld_enter_s"]) < 1e-9 and lockout == 0 \
                            and abs(ay - base["thresholds"]["ld_enter_max_abs_ay_g"]) < 1e-9
                        t["tags"].update(mode="reactive", set=set_name, dwell_ms=round(dwell * 1000),
                                         lockout_s=lockout, ay_enter_g=ay, check="reference_active" if is_ref else "")
                        work.append(t)
    tasks = refs + work
    for i, t in enumerate(tasks, 1):
        t["id"] = i
        t["window_metrics"] = True
    return tasks


def switching(args) -> int:
    study = D.STUDIES / args.name
    if study.exists() and not args.resume:
        sys.exit(f"{study} exists; pick another --name (or --resume)")
    for d in ("queue/pending", "queue/claimed", "tasks", "logs", "prepared"):
        (study / d).mkdir(parents=True, exist_ok=True)
    spec_path = study / "hardware-spec.json"
    if not spec_path.exists():
        base = json.loads(Path(args.config).read_text())
        tasks = switching_tasks(base)
        grid = {"sets": SETS, "dwell_s": DWELL_S, "lockout_s": LOCKOUT_S, "ay_enter_g": AY_ENTER_G,
                "zone_min_s": ZONE_MIN_S, "zone_close": ZONE_CLOSE, "power_whp": [POWER_WHP], "mass_kg": MASS_KG, "actuator_s": ACTUATOR_S}
        spec_path.write_text(json.dumps({"source_config": str(args.config), "plan": "switching", "patched": True,
                                         "grid": grid, "tasks": tasks}, indent=1))
    n = len(json.loads(spec_path.read_text())["tasks"])
    print(f"{n} tasks ({len(D.TRACKS)} courses)", flush=True)
    if getattr(args, "dry_run", False):
        return 0
    return D.run_task_queue(study, args.name, args.workers)


# ---------------------------------------------------------------- analysis
def openings_of(r: dict) -> list[dict]:
    o = r.get("openings") or []
    return [o] if isinstance(o, dict) else list(o)


def metrics(r: dict) -> dict:
    ops = openings_of(r)
    holds = [0.0 if o.get("aborted") else float(o.get("hold_s") or 0.0) for o in ops]
    # bounce: DRS opening again less than 1 s after it got back to HD (the stutter the driver feels)
    reopen = sum(1 for x, y in zip(ops, ops[1:])
                 if float(y.get("open_cmd_s") or 0) - float(x.get("hd_reached_s") or x.get("close_cmd_s") or 0) < 1.0)
    return {"n_open": len(ops), "aborted": sum(bool(o.get("aborted")) for o in ops), "reopen_1s": reopen,
            "min_hold_s": min(holds) if holds else None,
            "median_hold_s": statistics.median(holds) if holds else None,
            "total_hold_s": sum(holds), "holds": holds,
            "outside_hold_s": sum(float(o.get("outside_hold_s") or 0) for o in ops),
            "max_ay_open_g": max((float(o.get("max_ay_g") or 0) for o in ops), default=None),
            "max_brake_open_pct": max((float(o.get("max_brake_pct") or 0) for o in ops), default=None),
            "rear_light_cornering_s": sum(float(o.get("rear_light_cornering_s") or 0) for o in ops),
            "max_ay_rear_light_g": max((float(o.get("max_ay_rear_light_g") or 0) for o in ops), default=None)}


def analyze(rows: list[dict]) -> dict:
    ok = [r for r in rows if not r.get("error")]
    static = {r["track"]: r for r in ok if r["kind"] == "static"}
    locked = {r["track"]: r for r in ok if r["kind"] == "locked"}
    out = []
    for r in ok:
        if r["kind"] != "active" or r["track"] not in static or r["track"] not in locked:
            continue
        lap, half, settled = D.hw_settle(r, locked[r["track"]]["lap_time_s"])
        flags = [] if settled else ["not settled"]
        if r.get("critical_fault_samples"):
            flags.append("latched faults")
        for f in ("peak_tire_usage_pct", "peak_transient_usage_pct"):
            if r[f] - locked[r["track"]][f] > D.PEAK_LIMIT:
                flags.append(f"{f.replace('_usage_pct', '')} +{r[f] - locked[r['track']][f]:.2f} pts")
        out.append({**r, **metrics(r), "lap_s": lap, "band_s": half, "settled": settled, "flags": flags,
                    "eligible": not flags, "gain_vs_none_s": static[r["track"]]["lap_time_s"] - lap,
                    "gain_vs_locked_s": locked[r["track"]]["lap_time_s"] - lap})
    return {"rows": out, "static": static, "locked": locked}


def frontier(rows: list[dict], track: str, mode: str = "reactive") -> list[tuple[float, dict | None]]:
    """For each minimum hold H: the fastest eligible setting whose every opening held LD >= H (no aborts)."""
    sel = [r for r in rows if r["track"] == track and r["tags"].get("mode") == mode and r["eligible"]]
    out = []
    for h in HOLD_GRID:
        ok = [r for r in sel if r["n_open"] == 0 or (r["min_hold_s"] is not None and r["min_hold_s"] >= h - 1e-9)]
        out.append((h, max(ok, key=lambda r: r["gain_vs_none_s"], default=None)))
    return out


def hold_value(rows: list[dict], track: str, set_name: str, close: str = "early") -> dict:
    """What openings of each length are worth, from the zones sweep: raising the shortest stretch used
    drops the shortest openings; the lap time lost, divided by the openings dropped, is their value."""
    z = sorted((r for r in rows if r["track"] == track and r["tags"].get("mode") == "zones"
                and r["tags"].get("set") == set_name and r["tags"].get("zone_close", "early") == close and r["settled"]),
               key=lambda r: r["tags"]["zone_min_s"])
    steps = []
    for a, b in zip(z, z[1:]):
        dropped = sorted(a["holds"])[:max(0, a["n_open"] - b["n_open"])]
        dn = a["n_open"] - b["n_open"]
        steps.append({"from_s": a["tags"]["zone_min_s"], "to_s": b["tags"]["zone_min_s"], "dropped": dn,
                      "dropped_holds_s": dropped, "gain_lost_s": a["gain_vs_locked_s"] - b["gain_vs_locked_s"],
                      "per_opening_s": (a["gain_vs_locked_s"] - b["gain_vs_locked_s"]) / dn if dn else None})
    # threshold: raise the shortest stretch used while the openings it drops are worth < VALUE_FLOOR_S each
    rec = z[0] if z else None
    for st, nxt in zip(steps, z[1:]):
        if st["dropped"] and st["per_opening_s"] is not None and st["per_opening_s"] < VALUE_FLOOR_S and nxt["n_open"]:
            rec = nxt
        elif st["dropped"]:
            break
    return {"zones": z, "steps": steps, "knee": rec}


def recommend(rows: list[dict], track: str, hv: dict) -> dict | None:
    """Fastest reactive setting whose every opening holds LD at least as long as the zones knee."""
    knee = hv["knee"]
    if not knee or knee["min_hold_s"] is None:
        return None
    ok = [r for r in rows if r["track"] == track and r["tags"].get("mode") == "reactive" and r["eligible"]
          and r["n_open"] and r["min_hold_s"] is not None and r["min_hold_s"] >= knee["min_hold_s"] - 1e-9]
    return max(ok, key=lambda r: r["gain_vs_locked_s"], default=None)


def headline(rows: list[dict]) -> list[str]:
    a = analyze(rows)
    lines = []
    for t in D.TRACKS:
        sel = [r for r in a["rows"] if r["track"] == t]
        re = [r for r in sel if r["tags"].get("mode") == "reactive"]
        zo = [r for r in sel if r["tags"].get("mode") == "zones"]
        best = max((r for r in re if r["eligible"]), key=lambda r: r["gain_vs_none_s"], default=None)
        zbest = max(zo, key=lambda r: r["gain_vs_none_s"], default=None)
        lines.append(f"  {t:9s} reactive {len(re):3d} done, best {best['gain_vs_none_s']:+.3f} s ({best['n_open']} openings)"
                     if best else f"  {t:9s} reactive {len(re):3d} done")
        if zbest:
            lines[-1] += f"   zones {len(zo)} done, best {zbest['gain_vs_none_s']:+.3f} s"
    return lines


def _fmt(v, d=3, sign=True):
    return "—" if v is None else (f"{v:+.{d}f}" if sign else f"{v:.{d}f}")


def plot(a: dict, study: Path) -> list[str]:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    files = []
    for t in D.TRACKS:
        sel = [r for r in a["rows"] if r["track"] == t]
        if not sel:
            continue
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))
        dwells = sorted({r["tags"]["dwell_ms"] for r in sel if r["tags"].get("mode") == "reactive"})
        cmap = plt.get_cmap("viridis", max(len(dwells), 2))
        for i, d in enumerate(dwells):
            pts = [r for r in sel if r["tags"].get("mode") == "reactive" and r["tags"]["dwell_ms"] == d and r["eligible"]]
            ax1.scatter([r["min_hold_s"] or 0 for r in pts], [r["gain_vs_locked_s"] for r in pts], s=18, color=cmap(i),
                        label=f"reactive, opening delay {d} ms", alpha=.8)
            ax2.scatter([r["n_open"] for r in pts], [r["gain_vs_locked_s"] for r in pts], s=18, color=cmap(i), alpha=.8)
        styles = {("team", "early"): ("#d4572a", "-"), ("team", "at_end"): ("#d4572a", ":"),
                  ("r1", "early"): ("#8a4fbf", "-"), ("r1", "at_end"): ("#8a4fbf", ":")}
        for (set_name, close), (color, ls) in styles.items():
            z = sorted((r for r in sel if r["tags"].get("mode") == "zones" and r["tags"]["set"] == set_name
                        and r["tags"].get("zone_close", "early") == close), key=lambda r: r["tags"]["zone_min_s"])
            if z:
                lab = f"DRS zones ({set_name}, close {close.replace('_', ' ')})"
                zo = [r for r in z if r["n_open"]]  # a setting with no openings has no shortest hold
                ax1.plot([r["min_hold_s"] for r in zo], [r["gain_vs_locked_s"] for r in zo], ls, color=color, marker="o", ms=4, label=lab)
                ax2.plot([r["n_open"] for r in z], [r["gain_vs_locked_s"] for r in z], ls, color=color, marker="o", ms=4)
        fr = [(h, r) for h, r in frontier(a["rows"], t) if r]
        if len(fr) > 1:
            ax1.step([h for h, _ in fr], [r["gain_vs_locked_s"] for _, r in fr], where="post", color="k", lw=1,
                     label="best reactive with every opening held ≥ x")
        for ax in (ax1, ax2):
            ax.axhline(0, color="#999", lw=.8)
            ax.set_ylabel("lap-time gain from switching (s)\nvs same hardware locked at HD")
            ax.grid(alpha=.3)
        ax1.set_xlabel("shortest time held at full LD in any opening (s)  —  0 = an opening never reached LD")
        ax2.set_xlabel("DRS openings per lap (started, including ones that never reached LD)")
        ax1.legend(fontsize=7, loc="best")
        fig.suptitle(f"{t}: lap time vs switching (research estimate, quasi-static lap sim)")
        fig.tight_layout()
        name = f"trade_off_{t}.png"
        fig.savefig(study / name, dpi=110)
        plt.close(fig)
        files.append(name)
    return files


def summarize(study: Path) -> dict:
    spec = json.loads((study / "hardware-spec.json").read_text())
    a = analyze(D.load_rows(study))
    rows = a["rows"]
    md = [f"# DRS switching study — {study.name}", "",
          f"Team config `{Path(spec['source_config']).name}`, {POWER_WHP:g} whp, {MASS_KG:g} kg, {ACTUATOR_S * 1000:g} ms "
          "actuator. **Switching gain** = lap time vs the same hardware held at HD (what the switching logic earns); "
          "**vs none** = vs no DRS hardware (whether fitting it pays). **Hold** = time an opening stays at full LD before "
          "it is told to close (0 = cancelled before reaching LD). **Not-HD in braking / high g** = time the flaps are "
          "not at HD while braking or above the closing lateral-g limit. Research estimates from a quasi-static lap sim "
          "with perfect sensors; real sensor noise only adds switching. Never firmware defaults.", ""]
    ref_path = D.matlab_env.REFERENCE_LAPS
    if ref_path.exists():
        ref = json.loads(ref_path.read_text())
        if ref.get("config") == Path(spec["source_config"]).name:
            for t in D.TRACKS:
                r = next((x for x in rows if x["track"] == t and x["tags"].get("check") == "reference_active"), None)
                want, tol = ref["laps"][t], ref.get("tolerance_s", 0.01)
                for label, got, exp in (("locked HD", a["locked"].get(t, {}).get("lap_time_s"), want["locked_hd"]),
                                        ("DRS, config settings (patch features off)", r and r["lap_time_s"], want["active"])):
                    if got is not None:
                        md.append(f"- Sanity {'PASS' if abs(got - exp) <= tol else '**FAIL**'}: {t} {label} "
                                  f"{got:.6f} s vs reference {exp:.6f} s")
    recs = {}
    for t in D.TRACKS:
        sel = [r for r in rows if r["track"] == t]
        if not sel:
            continue
        s, l = a["static"][t]["lap_time_s"], a["locked"][t]["lap_time_s"]
        md += ["", f"## {t.capitalize()}", "", f"No hardware {s:.3f} s · hardware locked at HD {l:.3f} s."]
        for set_name in SETS:
            for close in ZONE_CLOSE:
                hv = hold_value(rows, t, set_name, close)
                if not hv["zones"]:
                    continue
                md += ["", f"### DRS zones benchmark — {set_name} limits, close {close.replace('_', ' ')}", "",
                       "| Shortest stretch used | Openings | Shortest hold | Median hold | Switching gain | vs none | Not-HD in braking / high g |",
                       "|---|---|---|---|---|---|---|"]
                for r in hv["zones"]:
                    md.append(f"| ≥ {r['tags']['zone_min_s']:g} s | {r['n_open']} | {_fmt(r['min_hold_s'], 2, False)} s | "
                              f"{_fmt(r['median_hold_s'], 2, False)} s | {_fmt(r['gain_vs_locked_s'])} s | "
                              f"{_fmt(r['gain_vs_none_s'])} s | {r['outside_hold_s']:.2f} s |")
                steps = [st for st in hv["steps"] if st["dropped"]]
                if steps:
                    md += ["", "What the shortest openings were worth (dropped as the shortest stretch rises):", "",
                           "| Step | Openings dropped | Their holds (s) | Lap time they gave | Per opening |", "|---|---|---|---|---|"]
                    for st in steps:
                        md.append(f"| {st['from_s']:g} → {st['to_s']:g} s | {st['dropped']} | "
                                  f"{', '.join(f'{x:.2f}' for x in st['dropped_holds_s'])} | {_fmt(st['gain_lost_s'])} s | "
                                  f"{_fmt(st['per_opening_s'], 4)} s |")
                k = hv["knee"]
                if k and k is not hv["zones"][0]:
                    md += ["", f"**Threshold:** openings on stretches shorter than **{k['tags']['zone_min_s']:g} s** were worth "
                               f"< {VALUE_FLOOR_S * 1000:g} ms each. Skipping them: {k['n_open']} instead of "
                               f"{hv['zones'][0]['n_open']} openings per lap, shortest hold {_fmt(k['min_hold_s'], 2, False)} s, "
                               f"switching gain {_fmt(k['gain_vs_locked_s'])} of {_fmt(hv['zones'][0]['gain_vs_locked_s'])} s."]
                    recs[(t, set_name, close)] = {"min_stretch_s": k["tags"]["zone_min_s"], "min_hold_s": k["min_hold_s"],
                                                  "openings": k["n_open"], "gain_vs_locked_s": k["gain_vs_locked_s"]}
                elif k:
                    md += ["", f"Every opening here was worth ≥ {VALUE_FLOOR_S * 1000:g} ms (or the grid is too coarse to tell)."]
        md += ["", "### Reactive settings: opening delay × re-open lockout", "",
               f"Switching gain · openings started per lap (cancelled before LD) · openings holding LD ≥ {USEFUL_HOLD_S:g} s · "
               "seconds per lap with the flaps not at HD while braking / above the closing g limit. `*` = coupling did "
               "not settle (midpoint shown).", ""]
        for set_name in SETS:
            ays = sorted({r["tags"]["ay_enter_g"] for r in sel if r["tags"].get("mode") == "reactive" and r["tags"]["set"] == set_name})
            for ay in ays:
                md += [f"**{set_name}, open below {ay:g} g**", "",
                       "| Opening delay | " + " | ".join(f"lockout {l:g} s" for l in LOCKOUT_S) + " |",
                       "|---|" + "---|" * len(LOCKOUT_S)]
                for d in DWELL_S:
                    cells = []
                    for l in LOCKOUT_S:
                        r = next((x for x in sel if x["tags"].get("mode") == "reactive" and x["tags"]["set"] == set_name
                                  and x["tags"]["dwell_ms"] == round(d * 1000) and x["tags"]["lockout_s"] == l
                                  and x["tags"]["ay_enter_g"] == ay), None)
                        if r is None:
                            cells.append("—")
                            continue
                        useful = sum(h >= USEFUL_HOLD_S for h in r["holds"])
                        cells.append(f"{_fmt(r['gain_vs_locked_s'])}{'' if r['settled'] else '*'} · {r['n_open']} ({r['aborted']}) · "
                                     f"{useful} · {r['outside_hold_s']:.1f}")
                    md.append(f"| {d * 1000:g} ms | " + " | ".join(cells) + " |")
                md.append("")
        ref = next((r for r in sel if r["tags"].get("check") == "reference_active"), None)
        if ref:
            md += ["", f"Team config as it is now (`{ref['tags']['candidate']}`): {_fmt(ref['gain_vs_locked_s'])} s switching gain, "
                       f"{ref['n_open']} openings per lap of which {ref['aborted']} cancelled before reaching LD, shortest hold "
                       f"{_fmt(ref['min_hold_s'], 2, False)} s."]
        md += ["", f"![trade-off](trade_off_{t}.png)"]
    files = plot(a, study)
    with (study / "openings.csv").open("w", newline="") as f:
        w = csv.writer(f)
        cols = ["open_cmd_s", "ld_reached_s", "close_cmd_s", "hd_reached_s", "hold_s", "aborted", "max_ay_g",
                "max_brake_pct", "min_ax_g", "outside_hold_s", "speed_kmh"]
        w.writerow(["track", "setting", "mode", *cols])
        for r in rows:
            for o in openings_of(r):
                w.writerow([r["track"], r["tags"]["candidate"], r["tags"].get("mode"), *[o.get(c) for c in cols]])
    for r in rows:
        r["ld_windows"], r["shortest_ld_window_s"] = r["n_open"], r["min_hold_s"]
    rec_json = {f"{t}/{sn}/{c}": v for (t, sn, c), v in recs.items()}
    return D.hw_write(study, md, {"rows": rows, "checks": []}, plots=files, openings="openings.csv", recommendations=rec_json)
