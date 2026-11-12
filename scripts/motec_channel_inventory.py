"""Verify which channels in a MoTeC CSV export carry real data.

    python scripts/motec_channel_inventory.py [export.csv ...]

Default: every export in car_data/motec_logged/raw_exports/. Writes
car_data/motec_logged/channel_inventory.csv (one row per channel per export)
and prints a summary. Status: LIVE, SUSPECT (data, but decode looks wrong),
PLACEHOLDER (sits at a "no data" value), CONSTANT (never changes: unverified).
"""
from __future__ import annotations

import csv
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))

from pitwall.motec import MotecLog, inventory  # noqa: E402

RAW = ROOT / "car_data" / "motec_logged" / "raw_exports"
OUT = ROOT / "car_data" / "motec_logged" / "channel_inventory.csv"


def main() -> int:
    paths = [Path(p) for p in sys.argv[1:]] or sorted(RAW.glob("*.csv"))
    if not paths:
        print(f"no MoTeC exports found in {RAW}")
        return 1
    rows = []
    for p in paths:
        log = MotecLog.load(p)
        print(f"{p.name}: {len(log.channels) - 1} channels, {len(log.time_s)} samples, {log.duration_s:.1f} s, "
              f"{log.meta.get('Device', '?')} at {log.meta.get('Venue', '?')} on {log.meta.get('Log Date', '?')}")
        inv = inventory(log)
        for r in inv:
            rows.append({"export": p.name, **r})
        print("  " + ", ".join(f"{k} {n}" for k, n in Counter(r["status"] for r in inv).most_common()))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with open(OUT, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {OUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
