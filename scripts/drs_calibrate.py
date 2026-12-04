"""Calibrate the DRS zone map to the track the car is running, from a closed-wing MoTeC lap.

The workflow the team proposed (kr27-04ZONE-tbc):
  1. The driver runs a fast lap with the DRS closed (wings locked in HDF).
  2. Export that lap from MoTeC i2 as CSV (one lap; i2 can export the selected lap).
  3. This script finds the straights on it (power on, no brake, below the lateral-g limit, long enough),
     estimates how much each would gain with DRS open (the pit wall's quick lap model, run on the
     lap's own geometry: curvature = lateral g / speed^2), drops zones that do not pay, and writes
     the zone map for the supervisor.

    python3 scripts/drs_calibrate.py <motec_export.csv> --name <track/session> [--min-len 0.5] [--max-lat-g 1.0]
        [--min-gain-ms 2] [--plot]

Output: config/drs_zones/<name>.json (the zone map, with each zone's predicted gain in meta) and,
with --plot, a PNG beside it. Position along the lap is the C125 Distance channel, so on the car the
same distance origin (lap start) must be used: see docs/decisions.md kr27-04ZONE-tbc.

RESEARCH TOOL. The gains are quick-model estimates; zones are a simulation-validated strategy, not a
proven on-car one. Check the map against the real course before any vehicle use.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))

from active_aero_sim import lapsim as L  # noqa: E402
from active_aero_sim.zones import DEFAULT_MAX_LAT_G, DEFAULT_MIN_GAP_S, DEFAULT_MIN_LEN_S, ZONE_DIR, ZoneMap, zones_for_source  # noqa: E402
from pitwall.mock_esp32 import MotecReplay  # noqa: E402

G = 9.81


def track_from_lap(lap: dict, speed_kmh: list[float], name: str) -> L.Track:
    """The lap's own racing line for the quick model: 1 m stations, curvature = a_y / v^2 (smoothed)."""
    d, ay = lap["distance_m"], lap["lat_g"]
    s, k, nxt = [], [], d[0]
    for i, si in enumerate(d):
        if si >= nxt:
            v = max(speed_kmh[i] / 3.6, 5.0) if speed_kmh[i] == speed_kmh[i] else 5.0
            s.append(si)
            k.append(ay[i] * G / (v * v))
            nxt = si + 1.0
    w = 5  # +-5 m moving average: GPS/IMU noise, not the line
    ks = [sum(k[max(0, i - w):i + w + 1]) / len(k[max(0, i - w):i + w + 1]) for i in range(len(k))]
    return L.Track("motec", name, s, ks, False, "MoTeC lap: curvature from lateral g and speed")


def calibrate(export: Path, name: str, min_len_s: float = DEFAULT_MIN_LEN_S, max_lat_g: float = DEFAULT_MAX_LAT_G,
              min_gain_ms: float = 2.0, zs: L.ZoneSettings | None = None) -> tuple[ZoneMap, dict]:
    src = MotecReplay(export)
    lap = src.reference_lap()
    if lap is None:
        raise SystemExit(f"{export}: no Distance channel, so no position along the lap")
    zs = zs or L.ZoneSettings(min_len_s=min_len_s, map_max_lat_g=max_lat_g, min_gap_s=DEFAULT_MIN_GAP_S)
    cand = zones_for_source(lap, name=name, source=f"MoTeC lap: {export.name}", min_len_s=min_len_s, max_lat_g=max_lat_g,
                            min_gap_s=zs.min_gap_s)
    speed = src.series.get("speed_kmh") or src.series.get("gps_speed_kmh")
    track = track_from_lap(lap, speed, name)
    zl = [[a, b] for a, b in cand.zones]

    def gain(zones) -> float:
        return L.simulate(track, zones=zs, zone_map_m=zones, reactive=False)["drs_gain_s"] if zones else 0.0

    full = gain(zl)
    per_zone = []
    for i, z in enumerate(zl):  # leave one out: what this zone adds on top of the others
        per_zone.append({"start_m": round(z[0], 1), "end_m": round(z[1], 1), "length_m": round(z[1] - z[0], 1),
                         "gain_ms": round(1000 * (full - gain(zl[:i] + zl[i + 1:])), 1)})
    keep = [z for z in per_zone if z["gain_ms"] >= min_gain_ms]
    kept = gain([[z["start_m"], z["end_m"]] for z in keep])
    model_locked = L.simulate(track, zones=zs, zone_map_m=[], reactive=False)["locked_hd_lap_time_s"]
    t, v = src.t, speed
    standing = sum(t[i + 1] - t[i] for i in range(len(t) - 1) if v[i] == v[i] and v[i] < 5)
    measured = lap["time_s"][-1] - lap["time_s"][0]
    warnings = []
    if standing > 2:
        warnings.append(f"{standing:.0f} s standing still in the export: not a clean flying lap")
    if measured > 1.15 * model_locked:
        warnings.append(f"measured lap {measured:.1f} s vs the model's at-the-limit {model_locked:.1f} s: the reference lap "
                        "was not driven at the limit, so throttle/brake (and the zones) may not match a fast lap")
    zmap = ZoneMap(zones=[(z["start_m"], z["end_m"]) for z in keep], name=name, source=f"MoTeC closed-wing lap: {export.name}",
                   meta={"tool": "scripts/drs_calibrate.py", "rule": cand.meta.get("rule"), "min_len_s": min_len_s,
                         "max_lat_g": max_lat_g, "min_gain_ms": min_gain_ms, "zone_gates": vars(zs),
                         "measured_lap_s": round(lap["time_s"][-1] - lap["time_s"][0], 3),
                         "model_locked_lap_s": round(model_locked, 3),
                         "predicted_gain_s": round(kept, 3), "candidates": per_zone,
                         "warnings": warnings,
                         "status": "research estimate (quick model on the logged line); not validated on the car"})
    return zmap, {"lap": lap, "track": track, "candidates": per_zone, "full_gain_s": full, "kept_gain_s": kept}


def plot(zmap: ZoneMap, info: dict, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    lap = info["lap"]
    lat, lon = lap.get("gps_lat"), lap.get("gps_lon")
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.plot(lon, lat, color="#888", lw=1)
    d = lap["distance_m"]
    for z in info["candidates"]:
        kept = any(abs(a - z["start_m"]) < 0.05 for a, _ in zmap.zones)
        idx = [i for i, s in enumerate(d) if z["start_m"] <= s <= z["end_m"]]
        ax.plot([lon[i] for i in idx], [lat[i] for i in idx], lw=4, color="#2fbf71" if kept else "#e8b23a")
        if idx:
            ax.annotate(f"{z['gain_ms']:+.0f} ms", (lon[idx[0]], lat[idx[0]]), fontsize=7)
    ax.set_aspect(1 / math.cos(math.radians(lat[0])))
    ax.set_title(f"{zmap.name}: {len(zmap.zones)} zones kept (green), dropped (amber)\n"
                 f"predicted gain {info['kept_gain_s']:+.3f} s · research estimate", fontsize=9)
    ax.set_xticks([]), ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(path, dpi=130)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("export", type=Path, help="MoTeC i2 CSV export of one closed-wing lap")
    ap.add_argument("--name", required=True, help="map name, e.g. michigan-endurance-2027")
    ap.add_argument("--min-len", type=float, default=DEFAULT_MIN_LEN_S, help="shortest straight kept, s (default 0.5)")
    ap.add_argument("--max-lat-g", type=float, default=DEFAULT_MAX_LAT_G, help="straights: below this lateral g (default 1.0)")
    ap.add_argument("--min-gain-ms", type=float, default=2.0, help="drop zones predicted to gain less, ms (default 2)")
    ap.add_argument("--out", type=Path, default=None, help="output JSON (default config/drs_zones/<name>.json)")
    ap.add_argument("--plot", action="store_true", help="also write a PNG of the zones on the GPS trace")
    a = ap.parse_args()
    zmap, info = calibrate(a.export, a.name, a.min_len, a.max_lat_g, a.min_gain_ms)
    out = a.out or ZONE_DIR / f"{a.name}.json"
    zmap.save(out)
    m = zmap.meta
    print(f"{a.export.name}: measured lap {m['measured_lap_s']:.3f} s, model locked-HDF {m['model_locked_lap_s']:.3f} s")
    for z in info["candidates"]:
        keep = "keep" if z["gain_ms"] >= a.min_gain_ms else "drop"
        print(f"  {z['start_m']:7.1f}-{z['end_m']:7.1f} m ({z['length_m']:5.1f} m)  {z['gain_ms']:+6.1f} ms  {keep}")
    for w in m["warnings"]:
        print(f"WARNING: {w}")
    print(f"{len(zmap.zones)} of {len(info['candidates'])} zones kept, predicted gain {info['kept_gain_s']:+.3f} s "
          f"(all candidates {info['full_gain_s']:+.3f} s) -> {out}")
    if a.plot:
        png = out.with_suffix(".png")
        plot(zmap, info, png)
        print(f"plot -> {png}")


if __name__ == "__main__":
    main()
