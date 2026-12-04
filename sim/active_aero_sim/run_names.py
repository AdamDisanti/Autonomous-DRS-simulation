"""Names for simulation runs, in the team's report format (docs/decisions.md, "How records are named").

A MATLAB lap-sim run that can be replayed on the pit wall is named

    kr27-<NN><STRATEGY>-<track>        e.g. kr27-01ZONE-autocross, kr27-03REACT-endurance

  NN        two digits, counting runs of that strategy (one run over both tracks shares its number)
  STRATEGY  ZONE  = DRS zones (primary, kr27-01ZONE-dec) with the reactive backup
            REACT = reactive DRS thresholds only (the old strategy, kept as a reference)
            BASE  = fixed aero, no DRS (vehicle baseline)
  track     autocross, endurance, lotd, ...

Each run folder holds a run.json manifest (what was run, on which aero map, the lap times), which the pit
wall uses for its run list, so a run is recognisable without opening it.
"""
from __future__ import annotations

import json
import re
import time
from pathlib import Path

STRATEGIES = {"ZONE": "DRS zones", "REACT": "reactive DRS only", "BASE": "fixed aero, no DRS"}
NAME_RE = re.compile(r"^kr27-(\d{2})([A-Z]+)-([a-z0-9]+)$")
MANIFEST = "run.json"


def parse(name: str) -> tuple[int, str, str] | None:
    m = NAME_RE.match(name)
    return (int(m[1]), m[2], m[3]) if m else None


def next_number(strategy: str, *roots: Path) -> int:
    """Next free run number for a strategy, looking at every folder that holds runs."""
    used = [p[0] for r in roots if r.exists() for d in r.iterdir() if (p := parse(d.name)) and p[1] == strategy]
    return max(used, default=0) + 1


def run_name(number: int, strategy: str, track: str) -> str:
    if strategy not in STRATEGIES:
        raise ValueError(f"strategy {strategy!r}: one of {', '.join(STRATEGIES)}")
    return f"kr27-{number:02d}{strategy}-{re.sub(r'[^a-z0-9]', '', track.lower())}"


def write_manifest(run_dir: Path, **fields) -> Path:
    name = run_dir.name
    p = parse(name)
    data = {"id": name, "strategy": p[1] if p else fields.get("strategy"), "track": p[2] if p else fields.get("track"),
            "created": time.strftime("%Y-%m-%d"), **fields}
    path = run_dir / MANIFEST
    path.write_text(json.dumps(data, indent=1) + "\n")
    return path


def read_manifest(run_dir: Path) -> dict:
    try:
        return json.loads((run_dir / MANIFEST).read_text())
    except (OSError, ValueError):
        return {}


def label(run_dir: Path) -> str:
    """One line for run lists: id · strategy · gain · aero map · date."""
    m, name = read_manifest(run_dir), run_dir.name
    p = parse(name)
    parts = [name]
    strat = m.get("strategy") or (p[1] if p else None)
    if strat in STRATEGIES:
        parts.append(STRATEGIES[strat] + (f" ({m['zones']} zones)" if m.get("zones") else ""))
    if m.get("gain_vs_locked_s") is not None:
        parts.append(f"{m['gain_vs_locked_s']:+.3f} s vs locked HDF")
    elif m.get("lap_time_s") is not None:
        parts.append(f"{m['lap_time_s']:.3f} s lap")
    if m.get("aero_map"):
        parts.append(m["aero_map"])
    if m.get("created"):
        parts.append(m["created"])
    return " · ".join(parts)
