"""Build a DRS zone map (decision kr27-01ZONE-dec) from a reference lap, and draw it on the track.

    python3 scripts/drs_zone_map.py <lap.csv> --name <map name> [--min-len 0.5] [--max-lat-g 1.0] [--throttle-on 30] [--brake-off 3]

<lap.csv> can be:
  * a MATLAB workbench lap trace (*_lap_trace.csv: Distance_m, Time_s, TPS_percent, BPS_normalized_percent,
    TrackX_m, TrackY_m), e.g. results/drs_workbench/runs/<run>/<track>/active/*_lap_trace.csv
  * a MoTeC canonical extract (car_data/motec_logged/extracts/*_canonical.csv: Time_s, Distance_m,
    Throttle_percent, Brake_pressure_psi, Latitude_deg, Longitude_deg)

Zones are straights: power-on stretches (throttle >= --throttle-on %, brake <= --brake-off % of the lap's peak
brake) where the lateral acceleration also stays below --max-lat-g, kept when they last at least --min-len s on
that lap. Defaults are the best rule from kr27-02ZONE-iter (below 1.0 g, >= 0.5 s); --max-lat-g 0 turns the
lateral limit off (the power-on rule of kr27-01ZONE-iter). Writes config/drs_zones/<name>.json and a picture
results/drs_zones/<name>.png. Check the map against the real course before any vehicle use.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
from active_aero_sim.zones import DEFAULT_MAX_LAT_G, DEFAULT_MIN_LEN_S, ZONE_DIR, ZoneMap, zones_from_lap  # noqa: E402

PICTURES = ROOT / "results" / "drs_zones"


def read_lap(path: Path) -> dict:
    """Distance, time, throttle (0..1), brake (0..1 of the lap's peak) and x/y (m) from either format."""
    with path.open(newline="", encoding="utf-8", errors="replace") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f"{path}: no rows")
    cols = rows[0].keys()
    num = lambda r, k: float(r[k]) if r.get(k) not in (None, "") else math.nan
    if {"Distance_m", "Time_s", "TPS_percent", "BPS_normalized_percent"} <= cols:
        kind = "MATLAB lap trace"
        thr = [num(r, "TPS_percent") / 100 for r in rows]
        brk_raw = [abs(num(r, "BPS_normalized_percent")) for r in rows]
        xy = [(num(r, "TrackX_m"), num(r, "TrackY_m")) for r in rows] if "TrackX_m" in cols else None
        lat = [num(r, "Ay_g") for r in rows] if "Ay_g" in cols else None
    elif {"Distance_m", "Time_s", "Throttle_percent", "Brake_pressure_psi"} <= cols:
        kind = "MoTeC extract"
        thr = [num(r, "Throttle_percent") / 100 for r in rows]
        brk_raw = [abs(num(r, "Brake_pressure_psi")) for r in rows]
        lat = [num(r, "LatG_g") for r in rows] if "LatG_g" in cols else None
        xy = None
        if {"Latitude_deg", "Longitude_deg"} <= cols:  # local flat projection around the first fix
            lat0, lon0 = num(rows[0], "Latitude_deg"), num(rows[0], "Longitude_deg")
            k = 6371000 * math.pi / 180
            xy = [((num(r, "Longitude_deg") - lon0) * k * math.cos(math.radians(lat0)), (num(r, "Latitude_deg") - lat0) * k)
                  for r in rows]
    else:
        raise SystemExit(f"{path}: not a MATLAB lap trace or MoTeC canonical extract (columns: {', '.join(cols)})")
    peak = max((b for b in brk_raw if math.isfinite(b)), default=0) or 1.0
    return {"kind": kind, "distance": [num(r, "Distance_m") for r in rows], "time": [num(r, "Time_s") for r in rows],
            "throttle": [t if math.isfinite(t) else 0.0 for t in thr],
            "brake": [b / peak if math.isfinite(b) else 1.0 for b in brk_raw], "xy": xy,
            "lat_g": [x if math.isfinite(x) else 0.0 for x in lat] if lat else None}


def build(path: Path, name: str, min_len_s: float, throttle_on_pct: float, brake_off_pct: float,
          max_lat_g: float | None = DEFAULT_MAX_LAT_G) -> tuple[ZoneMap, dict]:
    lap = read_lap(path)
    zmap = zones_from_lap(lap["distance"], lap["time"], lap["throttle"], lap["brake"], min_len_s=min_len_s,
                          throttle_on=throttle_on_pct / 100, brake_off=brake_off_pct / 100,
                          lat_g=lap["lat_g"], max_lat_g=max_lat_g or None,
                          name=name, source=f"{lap['kind']}: {path.name}")
    return zmap, lap


def draw(zmap: ZoneMap, lap: dict, out: Path) -> Path | None:
    if not lap["xy"]:
        return None
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    xs, ys = zip(*lap["xy"])
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot(xs, ys, color="#888", lw=3, alpha=.5)
    d = lap["distance"]
    for k, (a, b) in enumerate(zmap.zones, 1):
        idx = [i for i, s in enumerate(d) if a <= s <= b]
        ax.plot([xs[i] for i in idx], [ys[i] for i in idx], color="#2a9d55", lw=5)
        ax.annotate(f"Z{k}", (xs[idx[0]], ys[idx[0]]), fontsize=9, color="#2a9d55", weight="bold")
    ax.plot(xs[0], ys[0], "ko")
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(f"{zmap.name}: {len(zmap.zones)} DRS zones ({zmap.meta['rule']}, ≥ {zmap.meta['min_len_s']:g} s)\n{zmap.source}", fontsize=9)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=110, bbox_inches="tight")
    plt.close(fig)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("lap", type=Path)
    ap.add_argument("--name", required=True)
    ap.add_argument("--min-len", type=float, default=DEFAULT_MIN_LEN_S, help="shortest stretch kept, s (default 0.5)")
    ap.add_argument("--max-lat-g", type=float, default=DEFAULT_MAX_LAT_G, help="lateral-g limit, 0 = none (default 1.0)")
    ap.add_argument("--throttle-on", type=float, default=30.0, help="power-on throttle, %% (default 30)")
    ap.add_argument("--brake-off", type=float, default=3.0, help="no-brake limit, %% of the lap's peak (default 3)")
    a = ap.parse_args(argv)
    if not a.name.replace("-", "").replace("_", "").isalnum():
        sys.exit("--name: letters, digits, - and _ only")
    zmap, lap = build(a.lap, a.name, a.min_len, a.throttle_on, a.brake_off, a.max_lat_g)
    path = zmap.save(ZONE_DIR / f"{a.name}.json")
    pic = draw(zmap, lap, PICTURES / f"{a.name}.png")
    total = sum(b - x for x, b in zmap.zones)
    rel = lambda p: p.relative_to(ROOT) if p.is_relative_to(ROOT) else p
    print(f"{len(zmap.zones)} zones, {total:.0f} m of {lap['distance'][-1]:.0f} m -> {rel(path)}"
          + (f", picture {rel(pic)}" if pic else ""))
    for k, (x, b) in enumerate(zmap.zones, 1):
        print(f"  Z{k}: {x:7.1f} - {b:7.1f} m  ({b - x:5.1f} m)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
