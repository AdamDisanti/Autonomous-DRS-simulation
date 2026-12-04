"""Distance-based DRS zones (decision kr27-01ZONE-dec): the zone map and how it is built (SIMULATION / TOOLING).

The C supervisor never sees the map. Something outside the core (on the car: a position estimator on the
MCU; here: the simulator) works out the track position, looks it up in the map, and hands the core
`in_zone` plus whether the position can be trusted (aero_zone_input_t). A zone only *permits* opening on
corner exit; closing stays with the braking / stability thresholds (kr27-01ZONE-dec: no pre-close).

A zone map is a list of [start, end] distances along the lap (m). It is built before an event from a
reference lap: the course map, a practice / earlier-run log, or a lap sim. `zones_from_lap` uses the
same rule as the MATLAB zones study (scripts/drs_zones.py): power-on stretches (throttle on, no brake) from
corner exit to the next brake application, kept when they last at least `min_len_s` on the reference lap.
Maps are saved as JSON (`config/drs_zones/*.json`). Simulation thresholds stay simulation-only (kr27-01CFG-dec).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

ZONE_DIR = Path(__file__).resolve().parents[2] / "config" / "drs_zones"


@dataclass
class ZoneMap:
    zones: list[tuple[float, float]]       # [start, end] m along the lap, start < end
    lap_length_m: float | None = None      # closed lap: positions wrap at this length
    name: str = ""
    source: str = ""                       # where the map came from (reference lap, course map, ...)
    meta: dict = field(default_factory=dict)

    def __post_init__(self):
        self.zones = sorted((float(a), float(b)) for a, b in self.zones)
        for a, b in self.zones:
            if not (math.isfinite(a) and math.isfinite(b) and a < b):
                raise ValueError(f"bad zone [{a}, {b}]: start must be before end")

    def contains(self, position_m: float | None) -> bool:
        if position_m is None or not math.isfinite(position_m):
            return False
        if self.lap_length_m:
            position_m %= self.lap_length_m
        return any(a <= position_m <= b for a, b in self.zones)

    def zone_at(self, position_m: float) -> int | None:
        """Index of the zone containing position_m, or None."""
        if self.lap_length_m:
            position_m %= self.lap_length_m
        return next((i for i, (a, b) in enumerate(self.zones) if a <= position_m <= b), None)

    # ------------------------------------------------------------ files
    def to_dict(self) -> dict:
        return {"_WARNING": "DRS zone map for simulation / tooling. Built from a reference lap; check it against the "
                            "real course before any vehicle use.",
                "name": self.name, "source": self.source, "lap_length_m": self.lap_length_m,
                "zones_m": [[round(a, 2), round(b, 2)] for a, b in self.zones], **({"meta": self.meta} if self.meta else {})}

    @classmethod
    def from_dict(cls, d: dict) -> ZoneMap:
        return cls(zones=[tuple(z) for z in d.get("zones_m", [])], lap_length_m=d.get("lap_length_m"),
                   name=d.get("name", ""), source=d.get("source", ""), meta=d.get("meta", {}))

    def save(self, path: Path) -> Path:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict(), indent=1) + "\n", encoding="utf-8")
        return path

    @classmethod
    def load(cls, path: Path | str) -> ZoneMap:
        p = Path(path)
        if not p.is_absolute() and not p.exists():
            p = ZONE_DIR / p
        return cls.from_dict(json.loads(p.read_text(encoding="utf-8")))


# Default rule from kr27-02ZONE-iter: zones on straights (reference lap below 1.0 g lateral), at least 0.5 s.
# It removed every cancelled opening of the power-on rule (kr27-01ZONE-iter) for ~0.04 s/lap of gain.
DEFAULT_MIN_LEN_S = 0.5
DEFAULT_MAX_LAT_G = 1.0
# kr27-04ZONE-iter: zones closer than 1 s on the reference lap make DRS close and re-open in under a second in
# S-bends; each such cluster keeps its longest straight (re-opens 4 -> 1 per endurance lap for ~0.004 s).
DEFAULT_MIN_GAP_S = 1.0


def zones_from_lap(distance_m: list[float], time_s: list[float], throttle: list[float], brake: list[float], *,
                   min_len_s: float, throttle_on: float = 0.30, brake_off: float = 0.03,
                   lat_g: list[float] | None = None, max_lat_g: float | None = None, min_gap_s: float = 0.0,
                   lap_length_m: float | None = None, name: str = "", source: str = "") -> ZoneMap:
    """Zones from a reference lap: power-on stretches (throttle >= throttle_on, brake <= brake_off, both as
    fractions of full scale) from corner exit to the next brake application, at least min_len_s long. With
    lat_g and max_lat_g, only where the lateral acceleration also stays below max_lat_g (straights). With
    min_gap_s, zones closer than that (in time on the lap) to a longer zone are dropped."""
    n = len(distance_m)
    if not (len(time_s) == len(throttle) == len(brake) == n) or (lat_g is not None and len(lat_g) != n):
        raise ValueError("lap arrays must have the same length")
    on = [throttle[i] >= throttle_on and brake[i] <= brake_off
          and (max_lat_g is None or lat_g is None or abs(lat_g[i]) <= max_lat_g) for i in range(n)]
    zones, times, start = [], [], None
    for i, o in enumerate(on + [False]):
        if o and start is None:
            start = i
        elif not o and start is not None:
            if time_s[i - 1] - time_s[start] >= min_len_s and distance_m[i - 1] > distance_m[start]:
                zones.append((distance_m[start], distance_m[i - 1]))
                times.append((time_s[start], time_s[i - 1]))
            start = None
    if min_gap_s > 0:  # same rule as scripts/drs_zones.build_zone_map
        keep = []
        for k in sorted(range(len(zones)), key=lambda k: times[k][0] - times[k][1]):  # longest first
            a, b = times[k]
            if all(a - times[j][1] >= min_gap_s or times[j][0] - b >= min_gap_s for j in keep):
                keep.append(k)
        zones = [zones[k] for k in sorted(keep)]
    return ZoneMap(zones, lap_length_m=lap_length_m, name=name, source=source,
                   meta={"rule": "power-on stretches" + (f" below {max_lat_g:g} g" if max_lat_g is not None and lat_g else ""),
                         "min_len_s": min_len_s, "throttle_on": throttle_on, "brake_off": brake_off,
                         **({"min_gap_s": min_gap_s} if min_gap_s else {}),
                         **({"max_lat_g": max_lat_g} if max_lat_g is not None and lat_g else {})})


def zones_for_source(lap: dict, name: str, source: str, min_len_s: float = DEFAULT_MIN_LEN_S,
                     max_lat_g: float = DEFAULT_MAX_LAT_G, min_gap_s: float = DEFAULT_MIN_GAP_S) -> ZoneMap:
    """Zone map from a replay source's reference lap (pitwall sources: `reference_lap()`)."""
    return zones_from_lap(lap["distance_m"], lap["time_s"], lap["throttle"], lap["brake"], min_len_s=min_len_s,
                          lat_g=lap.get("lat_g"), max_lat_g=max_lat_g, min_gap_s=min_gap_s, name=name, source=source)


def zones_from_synthetic_lap(lap, min_len_s: float = 1.0) -> ZoneMap:
    """Zone map for the DRS simulator's synthetic autocross lap (track.py), built from the lap itself."""
    from .track import BRAKE_BAR_AT_MAX
    sig = [lap.signals_at(t) for t in lap.t]
    return zones_from_lap(lap.s, lap.t, [s["throttle"] for s in sig], [s["brake"] / BRAKE_BAR_AT_MAX for s in sig],
                          min_len_s=min_len_s, throttle_on=0.9, lap_length_m=None, name="synthetic autocross",
                          source="track.py synthetic lap (arbitrary numbers)")
