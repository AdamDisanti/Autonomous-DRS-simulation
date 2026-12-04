"""Distance-based DRS zones study (decision kr27-01ZONE-dec): a fixed zone map, opening early on corner exit.

    aero.py matlab study zones --name kr27-05ZONE-iter        (or: python3 scripts/drs_study.py zones ...)

The zone map is built the way the team would build it before an event: from a reference lap (here the
workbench's locked-HD lap of the same course), not from perfect knowledge of the lap being driven. A zone is
a power-on stretch (throttle >= ZONE_MAP_THROTTLE %, brake <= the LD brake gate) from corner exit to the
next brake application, kept when it lasts at least N s on the reference lap. With DRS working the car is
a little faster, so the map is slightly off, as it would be in reality.

Inside a zone DRS may open when the zone gates hold (lateral g, minimum speed, throttle, steering), after the
config's short opening delay. It never opens outside a zone. Closing is unchanged and never delayed: the
braking threshold, the LD exit gates and the immediate-HD guards. A zone ending does not close it (kr27-01ZONE-dec: no
pre-close).

Sweep (team config, 80 whp, 2 kg, 0.3 s actuator, both courses):
  zone length >= 0.75 / 1.0 / 1.5 / 2.0 s  x  corner-exit lateral-g gate 0.5 / 0.7 / 0.9 / 1.0 g
  x  minimum opening speed 30 / 45 / 60 km/h
  + GPS/distance error: position bias -5 / -2 / +2 / +5 m on a subset
  + references: no hardware, locked HD, team config as-is, reactive fallback (350 / 500 ms opening delay)

Every opening is measured, including a balance-risk number: time with the rear axle more than 25 % light
(LD moves balance 10 points forward) while above 0.8 g lateral. Quasi-static lap sims can't judge stability;
treat that column as "where to look on test day", not as a pass/fail.
Research estimates; simulation-only values, never firmware defaults (CLAUDE.md section 4, kr27-01CFG-dec).
"""
from __future__ import annotations

import copy
import csv
import json
import sys
from pathlib import Path

import drs_study as D
import drs_switching as S

ZONE_MIN_LEN_S = (0.75, 1.0, 1.5, 2.0)
ZONE_AY_G = (0.5, 0.7, 0.9, 1.0)
ZONE_SPEED_KMH = (30, 45, 60)
ZONE_THROTTLE_PCT = 50
ZONE_MAP_THROTTLE = 30        # zone map: "power on" on the reference lap
BIAS_M = (-5.0, -2.0, 2.0, 5.0)  # + = the car thinks it is further along than it is
BIAS_SUBSET = {"len": (0.75, 1.0), "ay": (0.7, 0.9), "speed": (45,)}
FALLBACK = ((0.35, 0.0), (0.5, 0.0))  # reactive fallback references: (opening delay s, lockout s)

# variant "straights" (kr27-02ZONE-iter): zones only where the reference lap is also below MAP_AY lateral g
# (real straights, not power-on corners), and pre-close variants as evidence for the team
# (kr27-01ZONE-dec says no pre-close): none / only zones ending in a corner without heavy braking / all.
V2_MAP_AY = (0.6, 1.0)
V2_MIN_LEN_S = (0.5, 0.75, 1.0)
V2_PRECLOSE = ("none", "corner", "all")
V2_GATE = (0.9, 45)              # open below 0.9 g above 45 km/h: the best gates of kr27-01ZONE-iter
CORNER_END_BRAKE_PCT = 20.0      # a zone "ends in a corner" when the next 1 s holds less brake than this
CORNER_END_LOOK_S = 1.0


def zone_config(base: dict, min_len: float, ay: float, speed: float, bias: float = 0.0, lockout: float = 0.0) -> dict:
    th, tm = copy.deepcopy(base["thresholds"]), copy.deepcopy(base["timing"])
    th.update(zone_enter_speed_kmh=speed, zone_enter_throttle_pct=ZONE_THROTTLE_PCT,
              zone_enter_max_abs_ay_g=min(ay, th["ld_exit_abs_ay_g"]),
              zone_enter_max_abs_steer_deg=th["ld_exit_abs_steer_deg"] - 0.3)
    # the hold gates must not close DRS the moment it opens at a lower speed / throttle than the reactive gates
    th["ld_exit_speed_kmh"] = min(th["ld_exit_speed_kmh"], speed - 5)
    th["ld_exit_throttle_pct"] = min(th["ld_exit_throttle_pct"], ZONE_THROTTLE_PCT - 10)
    tm.update(zone_map_enabled=True, zone_map_m=[], zone_position_bias_m=bias, zone_preview=False, ld_min_hd_s=lockout)
    cid = f"zone-L{min_len:g}-a{ay:g}-v{speed:g}" + (f"-b{bias:+g}" if bias else "") + (f"-lock{lockout:g}" if lockout else "")
    return {"id": cid, "name": f"zones >= {min_len:g} s, open below {ay:g} g above {speed:g} km/h"
                               + (f", position {bias:+g} m" if bias else ""), "thresholds": th, "timing": tm}


def zones_tasks(base: dict) -> list[dict]:
    hw = lambda kind, track, cand=None: D.hw_task(base, kind, track, S.POWER_WHP, S.MASS_KG, S.ACTUATOR_S, None, cand)
    refs, work = [], []
    for track in D.TRACKS:
        refs += [hw("static", track), hw("locked", track)]
        t = hw("active", track, {"id": "team-as-is", "thresholds": base["thresholds"], "timing": base["timing"]})
        t["tags"].update(mode="reference", check="reference_active")
        refs.append(t)
        for dwell, lock in FALLBACK:
            t = hw("active", track, S.reactive_settings(base, "team", dwell, lock, base["thresholds"]["ld_enter_max_abs_ay_g"]))
            t["tags"].update(mode="fallback", dwell_ms=round(dwell * 1000))
            refs.append(t)
    for track in D.TRACKS:  # endurance first
        for L in ZONE_MIN_LEN_S:
            for ay in ZONE_AY_G:
                for v in ZONE_SPEED_KMH:
                    biases = [0.0]
                    if L in BIAS_SUBSET["len"] and ay in BIAS_SUBSET["ay"] and v in BIAS_SUBSET["speed"]:
                        biases += list(BIAS_M)
                    for b in biases:
                        t = hw("active", track, zone_config(base, L, ay, v, b))
                        t["tags"].update(mode="zones", zone_min_len_s=L, zone_ay_g=ay, zone_speed_kmh=v, bias_m=b)
                        work.append(t)
                    if len(biases) > 1:  # same subset: no re-opening for 1 s after a close (stops re-opens inside a zone)
                        t = hw("active", track, zone_config(base, L, ay, v, 0.0, 1.0))
                        t["tags"].update(mode="zones", zone_min_len_s=L, zone_ay_g=ay, zone_speed_kmh=v, bias_m=0.0, lockout_s=1.0)
                        work.append(t)
    tasks = refs + work
    for i, t in enumerate(tasks, 1):
        t["id"] = i
        t["window_metrics"] = True
    return tasks


# variant "refine" (kr27-03ZONE-iter): around kr27-02ZONE-iter's best rule (straights < 1 g, >= 0.5 s), plus a
# faster actuator on the best rule to see how much a quicker close shrinks the rear-light window.
V3_MAP_AY = (0.8, 1.0, 1.2)
V3_MIN_LEN_S = (0.25, 0.4, 0.5)
V3_PRECLOSE = ("none", "all")
V3_FAST_ACTUATOR_S = 0.15
V3_FAST_RULES = ((1.0, 0.5), (1.0, 0.4))  # (map_ay, min_len_s) run again with the fast actuator

# variant "debounce" (kr27-04ZONE-iter): the default rule (straights < 1 g) still re-opens DRS < 1 s after closing
# in clusters of short straights (S-bends). Two cures: a re-open lockout in the controller (no LD for N s after
# HD is reached), and a zone-map gap rule (a zone closer than N s to a longer one is dropped, so each cluster
# keeps its best straight).
V4_MIN_LEN_S = (0.5, 0.75)
V4_LOCKOUT_S = (0.5, 1.0, 1.5)
V4_MAP_GAP_S = (1.0, 2.0)
V4_COMBO = ((1.0, 1.0),)  # (map gap s, lockout s)


def zones_v2_tasks(base: dict, map_ays=None, lens=None, precloses=None, fast=()) -> list[dict]:
    map_ays, lens, precloses = map_ays or V2_MAP_AY, lens or V2_MIN_LEN_S, precloses or V2_PRECLOSE
    hw = lambda kind, track, cand=None, act_s=S.ACTUATOR_S: D.hw_task(base, kind, track, S.POWER_WHP, S.MASS_KG, act_s, None, cand)
    refs, work = [], []
    ay, v = V2_GATE
    for track in D.TRACKS:
        refs += [hw("static", track), hw("locked", track)]
        t = hw("active", track, {"id": "team-as-is", "thresholds": base["thresholds"], "timing": base["timing"]})
        t["tags"].update(mode="reference", check="reference_active")
        refs.append(t)
        t = hw("active", track, zone_config(base, 1.0, ay, v))  # kr27-01ZONE-iter's rule, for comparison
        t["tags"].update(mode="zones", zone_min_len_s=1.0, zone_ay_g=ay, zone_speed_kmh=v, bias_m=0.0, map_ay=None, preclose="none")
        refs.append(t)
    for track in D.TRACKS:
        for map_ay in map_ays:
            for L in lens:
                for pre in precloses:
                    for act_s in [S.ACTUATOR_S] + ([V3_FAST_ACTUATOR_S] if (map_ay, L) in fast else []):
                        c = zone_config(base, L, ay, v)
                        c["id"] += f"-map{map_ay:g}-pre{pre}" + (f"-act{round(act_s * 1000)}" if act_s != S.ACTUATOR_S else "")
                        t = hw("active", track, c, act_s)
                        t["tags"].update(mode="zones", zone_min_len_s=L, zone_ay_g=ay, zone_speed_kmh=v, bias_m=0.0,
                                         map_ay=map_ay, preclose=pre)
                        work.append(t)
    tasks = refs + work
    for i, t in enumerate(tasks, 1):
        t["id"] = i
        t["window_metrics"] = True
    return tasks


def zones_v4_tasks(base: dict) -> list[dict]:
    hw = lambda kind, track, cand=None: D.hw_task(base, kind, track, S.POWER_WHP, S.MASS_KG, S.ACTUATOR_S, None, cand)
    refs, work = [], []
    ay, v = V2_GATE
    for track in D.TRACKS:
        refs += [hw("static", track), hw("locked", track)]
        t = hw("active", track, {"id": "team-as-is", "thresholds": base["thresholds"], "timing": base["timing"]})
        t["tags"].update(mode="reference", check="reference_active")
        refs.append(t)
    for track in D.TRACKS:
        for L in V4_MIN_LEN_S:
            combos = [(0.0, 0.0)] + [(0.0, lk) for lk in V4_LOCKOUT_S] + [(gp, 0.0) for gp in V4_MAP_GAP_S] + list(V4_COMBO)
            for gap, lock in combos:
                c = zone_config(base, L, ay, v, 0.0, lock)
                c["id"] += "-map1" + (f"-gap{gap:g}" if gap else "")
                t = hw("active", track, c)
                t["tags"].update(mode="zones", zone_min_len_s=L, zone_ay_g=ay, zone_speed_kmh=v, bias_m=0.0,
                                 map_ay=1.0, preclose="none", map_gap_s=gap, lockout_s=lock)
                work.append(t)
    tasks = refs + work
    for i, t in enumerate(tasks, 1):
        t["id"] = i
        t["window_metrics"] = True
    return tasks


def zones(args) -> int:
    study = D.STUDIES / args.name
    if study.exists() and not args.resume:
        sys.exit(f"{study} exists; pick another --name (or --resume)")
    for d in ("queue/pending", "queue/claimed", "tasks", "logs", "prepared"):
        (study / d).mkdir(parents=True, exist_ok=True)
    spec_path = study / "hardware-spec.json"
    if not spec_path.exists():
        base = json.loads(Path(args.config).read_text())
        grid = {"zone_min_len_s": ZONE_MIN_LEN_S, "zone_ay_g": ZONE_AY_G, "zone_speed_kmh": ZONE_SPEED_KMH,
                "zone_throttle_pct": ZONE_THROTTLE_PCT, "zone_map_throttle_pct": ZONE_MAP_THROTTLE, "bias_m": BIAS_M,
                "bias_subset": BIAS_SUBSET, "fallback": FALLBACK, "power_whp": [S.POWER_WHP]}
        variant = getattr(args, "variant", "power-on")
        if variant == "straights":
            grid.update(map_ay=V2_MAP_AY, min_len_s=V2_MIN_LEN_S, preclose=V2_PRECLOSE, gate=V2_GATE)
        if variant == "debounce":
            grid.update(map_ay=[1.0], min_len_s=V4_MIN_LEN_S, lockout_s=V4_LOCKOUT_S, map_gap_s=V4_MAP_GAP_S,
                        combo=V4_COMBO, gate=V2_GATE)
            tasks = zones_v4_tasks(base)
        elif variant == "refine":
            grid.update(map_ay=V3_MAP_AY, min_len_s=V3_MIN_LEN_S, preclose=V3_PRECLOSE, gate=V2_GATE,
                        fast_actuator_s=V3_FAST_ACTUATOR_S, fast_rules=V3_FAST_RULES)
            tasks = zones_v2_tasks(base, V3_MAP_AY, V3_MIN_LEN_S, V3_PRECLOSE, V3_FAST_RULES)
        else:
            tasks = zones_v2_tasks(base) if variant == "straights" else zones_tasks(base)
        spec_path.write_text(json.dumps({"source_config": str(args.config), "plan": "zones", "variant": variant,
                                         "patched": True, "grid": grid, "tasks": tasks}, indent=1))
    print(f"{len(json.loads(spec_path.read_text())['tasks'])} tasks", flush=True)
    if getattr(args, "dry_run", False):
        return 0
    return D.run_task_queue(study, args.name, args.workers)


# ---------------------------------------------------------------- zone map from the reference lap
def build_zone_map(trace_csv: Path, min_len_s: float, brake_gate_pct: float, map_ay: float | None = None,
                   preclose: str = "none", min_gap_s: float = 0.0) -> list[list[float]]:
    """Power-on stretches (corner exit to the next brake application; with map_ay, also below that lateral g:
    straights only) lasting >= min_len_s, as [start, end] m, plus a pre-close flag column unless preclose
    is "none" ("all": every zone; "corner": zones whose next CORNER_END_LOOK_S holds < CORNER_END_BRAKE_PCT brake)."""
    with trace_csv.open() as f:
        rows = list(csv.DictReader(f))
    s = [float(r["Distance_m"]) for r in rows]
    t = [float(r["Time_s"]) for r in rows]
    brake = [float(r["BPS_normalized_percent"]) for r in rows]
    on = [float(r["TPS_percent"]) >= ZONE_MAP_THROTTLE and brake[i] <= brake_gate_pct
          and (map_ay is None or abs(float(r["Ay_g"])) <= map_ay) for i, r in enumerate(rows)]
    zones, start, times = [], None, []
    for i, o in enumerate(on + [False]):
        if o and start is None:
            start = i
        elif not o and start is not None:
            if t[i - 1] - t[start] >= min_len_s:
                z = [round(s[start], 2), round(s[i - 1], 2)]
                if preclose != "none":
                    ahead = [brake[k] for k in range(i, len(rows)) if t[k] - t[i - 1] <= CORNER_END_LOOK_S]
                    z.append(1.0 if preclose == "all" or max(ahead, default=0.0) < CORNER_END_BRAKE_PCT else 0.0)
                zones.append(z)
                times.append((t[start], t[i - 1]))
            start = None
    if min_gap_s > 0:  # each cluster keeps its longest straight: no zone within min_gap_s of a longer kept one
        keep = []
        for k in sorted(range(len(zones)), key=lambda k: times[k][0] - times[k][1]):
            a, b = times[k]
            if all(a - times[j][1] >= min_gap_s or times[j][0] - b >= min_gap_s for j in keep):
                keep.append(k)
        zones = [zones[k] for k in sorted(keep)]
    return zones


def fill_zone_maps(study: Path) -> None:
    """After the reference laps are built: write each zone task's map from its course's locked-HD lap."""
    spec_path = study / "hardware-spec.json"
    spec = json.loads(spec_path.read_text())
    maps = {}
    for t in spec["tasks"]:
        if t["tags"].get("mode") != "zones":
            continue
        g = t["tags"]
        key = (t["prepare_key"], g["zone_min_len_s"], g.get("map_ay"), g.get("preclose", "none"), g.get("map_gap_s") or 0.0)
        if key not in maps:
            trace = next((study / "prepared" / t["prepare_key"]).glob("*lap_trace.csv"))
            maps[key] = build_zone_map(trace, key[1], t["config"]["thresholds"]["ld_enter_max_brake_pct"], key[2], key[3], key[4])
        t["config"]["timing"]["zone_map_m"] = maps[key] or [[-1.0, -1.0]]  # [-1,-1]: no zone (never inside)
        t["tags"]["zones_in_map"] = len(maps[key])
    spec["zone_maps"] = {f"{k[0]}|{k[1]:g}" + (f"|ay{k[2]:g}" if k[2] else "") + (f"|{k[3]}" if k[3] != "none" else "")
                         + (f"|gap{k[4]:g}" if k[4] else ""): v
                         for k, v in maps.items()}
    spec_path.write_text(json.dumps(spec, indent=1))


# ---------------------------------------------------------------- analysis
def _row_cells(r: dict, endurance: bool) -> str:
    useful = sum(h >= S.USEFUL_HOLD_S for h in r["holds"])
    return (f"{S._fmt(r['gain_vs_locked_s'])}{'' if r['settled'] else '*'} | {S._fmt(r['gain_vs_none_s'])} | {r['n_open']} | "
            f"{r['aborted']} | {r['reopen_1s']} | {useful} | {S._fmt(r['median_hold_s'], 2, False)} | "
            + (f"{r['n_open'] * S.ENDURANCE_LAPS} | " if endurance else "")
            + f"{r['outside_hold_s']:.1f} | {r['rear_light_cornering_s']:.2f} | {S._fmt(r['max_ay_rear_light_g'], 2, False)}")


def headline(rows: list[dict]) -> list[str]:
    a = S.analyze(rows)
    out = []
    for t in D.TRACKS:
        z = [r for r in a["rows"] if r["track"] == t and r["tags"].get("mode") == "zones"]
        best = max((r for r in z if r["eligible"] and not r["tags"].get("bias_m")), key=lambda r: r["gain_vs_locked_s"], default=None)
        out.append(f"  {t:9s} zones {len(z):3d} done" + (f", best {best['gain_vs_locked_s']:+.3f} s vs locked "
                                                         f"({best['n_open']} openings, {best['tags']['candidate']})" if best else ""))
    return out


def summarize(study: Path) -> dict:
    spec = json.loads((study / "hardware-spec.json").read_text())
    a = S.analyze(D.load_rows(study))
    rows = a["rows"]
    head = ("| Setting | Switching gain | vs none | Openings | Cancelled | Re-open < 1 s | Hold ≥ 0.5 s | Median hold | {cyc}"
            "Not-HD in braking / >1.05 g (s) | Rear-light cornering (s) | Max g rear-light |")
    md = [f"# DRS zones study — {study.name}", "",
          "Distance-based DRS zones (decision kr27-01ZONE-dec). Zone map from the locked-HD reference lap: power-on stretches "
          f"(throttle ≥ {ZONE_MAP_THROTTLE} %, no brake) from corner exit to the next brake application, kept when ≥ N s. "
          "Inside a zone DRS opens when the zone gates hold; closing is unchanged (brake threshold, exit gates, "
          "immediate-HD guards), with no pre-close. **Switching gain** = vs the same hardware locked at HD; "
          "**vs none** = vs no DRS hardware. **Rear-light cornering** = seconds per lap with > 25 % of the HD rear "
          "downforce gone while above 0.8 g lateral (balance risk; a quasi-static lap sim can't judge stability). "
          "`*` = coupling did not settle (midpoint). Research estimates, simulation-only values.", ""]
    ref = json.loads(D.matlab_env.REFERENCE_LAPS.read_text()) if D.matlab_env.REFERENCE_LAPS.exists() else {}
    for t in D.TRACKS:
        r = next((x for x in rows if x["track"] == t and x["tags"].get("check") == "reference_active"), None)
        if r and ref.get("config") == Path(spec["source_config"]).name:
            exp = ref["laps"][t]["active"]
            md.append(f"- Sanity {'PASS' if abs(r['lap_time_s'] - exp) <= ref.get('tolerance_s', 0.01) else '**FAIL**'}: "
                      f"{t} team config as-is {r['lap_time_s']:.6f} s vs reference {exp:.6f} s")
    for t in D.TRACKS:
        sel = [r for r in rows if r["track"] == t]
        if not sel:
            continue
        end = t == "endurance"
        cyc = "Cycles / endurance | " if end else ""
        n_cols = 11 + (1 if end else 0)
        md += ["", f"## {t.capitalize()}", "",
               f"No hardware {a['static'][t]['lap_time_s']:.3f} s · hardware locked at HD {a['locked'][t]['lap_time_s']:.3f} s.", ""]
        maps = {k.split("|", 1)[1]: v for k, v in spec.get("zone_maps", {}).items() if k.startswith(t)}
        if maps:
            md.append("Zone maps: " + "; ".join(f"{L} → {len(v)} zones" for L, v in sorted(maps.items())) + ".")
        md += ["", "### References", "", head.format(cyc=cyc), "|" + "---|" * n_cols]
        for r in sorted((r for r in sel if r["tags"].get("mode") in ("reference", "fallback")), key=lambda r: r["tags"]["candidate"]):
            md.append(f"| {'team config as-is' if r['tags'].get('mode') == 'reference' else 'fallback: ' + str(r['tags']['dwell_ms']) + ' ms opening delay'} | "
                      + _row_cells(r, end) + " |")
        z = [r for r in sel if r["tags"].get("mode") == "zones" and not r["tags"].get("bias_m")]
        md += ["", "### Zones (no position error), fastest first", "", head.format(cyc=cyc), "|" + "---|" * n_cols]
        for r in sorted(z, key=lambda r: -r["gain_vs_locked_s"]):
            g = r["tags"]
            md.append(f"| ≥ {g['zone_min_len_s']:g} s, < {g['zone_ay_g']:g} g, > {g['zone_speed_kmh']:g} km/h"
                      + (f", straights < {g['map_ay']:g} g" if g.get("map_ay") else "")
                      + (f", pre-close {g['preclose']}" if g.get("preclose") not in (None, "none") else "")
                      + (f", {g['actuator_ms']} ms actuator" if g.get("actuator_ms") not in (None, 300) else "")
                      + (f", zones ≥ {g['map_gap_s']:g} s apart" if g.get("map_gap_s") else "")
                      + (f", no re-open for {g['lockout_s']:g} s" if g.get("lockout_s") else "") + " | " + _row_cells(r, end) + " |")
        b = [r for r in sel if r["tags"].get("mode") == "zones" and r["tags"].get("zone_min_len_s") in BIAS_SUBSET["len"]
             and r["tags"].get("zone_ay_g") in BIAS_SUBSET["ay"] and r["tags"].get("zone_speed_kmh") in BIAS_SUBSET["speed"]]
        if b:
            md += ["", "### Position error (zone map vs where the car thinks it is)", "",
                   "| Zones / gate | " + " | ".join(f"{x:+g} m" for x in sorted({0.0, *BIAS_M})) + " |", "|---|" + "---|" * (len(BIAS_M) + 1)]
            for L in BIAS_SUBSET["len"]:
                for ay in BIAS_SUBSET["ay"]:
                    cells = []
                    for x in sorted({0.0, *BIAS_M}):
                        r = next((r for r in b if r["tags"]["zone_min_len_s"] == L and r["tags"]["zone_ay_g"] == ay
                                  and (r["tags"].get("bias_m") or 0.0) == x and not r["tags"].get("lockout_s")), None)
                        cells.append(f"{S._fmt(r['gain_vs_locked_s'])} ({r['n_open']})" if r else "—")
                    md.append(f"| ≥ {L:g} s, < {ay:g} g | " + " | ".join(cells) + " |")
            md.append("\nSwitching gain (openings per lap).")
        md += ["", f"![zones](zones_{t}.png)"]
    files = plot(a, study)
    for r in rows:
        r["ld_windows"], r["shortest_ld_window_s"] = r["n_open"], r["min_hold_s"]
    return D.hw_write(study, md, {"rows": rows, "checks": []}, plots=files)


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
        z = [r for r in sel if r["tags"].get("mode") == "zones" and not r["tags"].get("bias_m") and not r["tags"].get("lockout_s")]
        if not z:
            continue
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5))
        cmap = plt.get_cmap("viridis", len(ZONE_MIN_LEN_S))
        marks = {30: "o", 45: "s", 60: "^"}
        for i, L in enumerate(ZONE_MIN_LEN_S):
            for v, m in marks.items():
                pts = sorted((r for r in z if r["tags"]["zone_min_len_s"] == L and r["tags"]["zone_speed_kmh"] == v),
                             key=lambda r: r["tags"]["zone_ay_g"])
                ax1.plot([r["tags"]["zone_ay_g"] for r in pts], [r["gain_vs_locked_s"] for r in pts], marker=m, color=cmap(i),
                         lw=.8, label=f"zones ≥ {L:g} s, > {v} km/h")
                ax2.scatter([r["rear_light_cornering_s"] for r in pts], [r["gain_vs_locked_s"] for r in pts], marker=m, color=cmap(i), s=22)
        for r in sel:
            if r["tags"].get("mode") in ("reference", "fallback"):
                lab = "team as-is" if r["tags"]["mode"] == "reference" else f"fallback {r['tags']['dwell_ms']} ms"
                for ax in (ax1, ax2):
                    ax.axhline(r["gain_vs_locked_s"], color="#d4572a" if r["tags"]["mode"] == "reference" else "#888", ls=":", lw=1)
                ax1.text(ZONE_AY_G[0], r["gain_vs_locked_s"], " " + lab, fontsize=7, va="bottom")
        ax1.set_xlabel("corner-exit lateral-g gate for opening (g)")
        ax2.set_xlabel("rear-light cornering: s per lap with >25 % rear downforce gone above 0.8 g")
        for ax in (ax1, ax2):
            ax.set_ylabel("switching gain vs hardware locked at HD (s/lap)")
            ax.grid(alpha=.3)
        ax1.legend(fontsize=6, ncol=2)
        fig.suptitle(f"{t}: distance-based DRS zones (research estimate, quasi-static lap sim)")
        fig.tight_layout()
        name = f"zones_{t}.png"
        fig.savefig(study / name, dpi=110)
        plt.close(fig)
        files.append(name)
    return files
