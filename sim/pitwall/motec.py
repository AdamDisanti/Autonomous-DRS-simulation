"""Reader for MoTeC i2 / C125 CSV exports.

Export layout: a block of "key","value" metadata rows, a blank line or two, the
channel-name row (starts with "Time"), a units row, a blank row, then samples.
Values are converted to the pit wall's canonical units from the units row, never
guessed from the channel name.
"""
from __future__ import annotations

import csv
import math
import statistics
from dataclasses import dataclass, field
from pathlib import Path

from .channels import BY_KEY, CATALOG, UNIT_CONVERSIONS


@dataclass
class MotecLog:
    path: Path
    meta: dict[str, str]
    channels: list[str]
    units: list[str]
    time_s: list[float] = field(default_factory=list)
    data: dict[str, list[float]] = field(default_factory=dict)  # source units

    @classmethod
    def load(cls, path: str | Path, names: list[str] | None = None, every: int = 1) -> "MotecLog":
        """Load `names` (default: all channels), keeping every Nth sample row."""
        path = Path(path)
        meta: dict[str, str] = {}
        with open(path, newline="", encoding="utf-8", errors="replace") as f:
            reader = csv.reader(f)
            for row in reader:
                if row and row[0] == "Time":
                    header = row
                    break
                for k, v in zip(row[0::3], row[1::3]):  # "key","value",,"key","value"
                    if k:
                        meta[k] = v
            else:
                raise ValueError(f"{path.name}: no 'Time' header row; not a MoTeC CSV export")
            units = next(reader)
            wanted = header if names is None else ["Time", *[n for n in names if n in header]]
            idx = [header.index(n) for n in wanted]
            log = cls(path, meta, header, units)
            cols: list[list[float]] = [[] for _ in idx]
            k = 0
            for row in reader:
                if not row or not row[0]:
                    continue
                if k % every == 0:
                    for c, i in zip(cols, idx):
                        try:
                            c.append(float(row[i]))
                        except (ValueError, IndexError):
                            c.append(math.nan)
                k += 1
        log.time_s = cols[0]
        log.data = {n: c for n, c in zip(wanted[1:], cols[1:])}
        return log

    def unit(self, name: str) -> str:
        return self.units[self.channels.index(name)]

    def canonical(self, key: str) -> list[float] | None:
        """Catalog channel `key` in canonical units, or None if the log lacks it."""
        ch = BY_KEY[key]
        if ch.motec is None or ch.motec not in self.data:
            return None
        raw = self.data[ch.motec]
        conv = UNIT_CONVERSIONS.get(self.unit(ch.motec))
        return [conv[1](v) for v in raw] if conv else list(raw)

    @property
    def duration_s(self) -> float:
        return self.time_s[-1] - self.time_s[0] if self.time_s else 0.0


def catalog_motec_names() -> list[str]:
    return sorted({c.motec for c in CATALOG if c.motec})


def inventory(log: MotecLog) -> list[dict]:
    """Per-channel verification: does each logged channel carry real data?"""
    t = log.time_s
    by_motec: dict[str, list[str]] = {}
    for c in CATALOG:
        if c.motec:
            by_motec.setdefault(c.motec, []).append(c.key)
    columns = {n: tuple(v) for n, v in log.data.items()}
    twins: dict[tuple, list[str]] = {}
    for n, v in columns.items():
        if len(set(v)) > 1:
            twins.setdefault(v, []).append(n)

    rows = []
    for i, name in enumerate(log.channels[1:], 1):
        v = log.data[name]
        finite = [x for x in v if not math.isnan(x)]
        distinct = len(set(finite))
        changes = [t[k] for k in range(1, len(v)) if v[k] != v[k - 1]]
        if distinct <= 1:
            status, why = "CONSTANT", (f"constant {finite[0] if finite else 'blank'} the whole log: unverified "
                                       "(normal for an unused switch/warning, dead for a sensor)")
        elif changes and changes[-1] - changes[0] < 1.0:
            status, why = "PLACEHOLDER", (f"holds a placeholder value; changes only in one {changes[-1] - changes[0]:.2f} s "
                                          f"burst at t={changes[0]:.2f} s")
        else:
            status, why = "LIVE", ""
        same = [n for n in twins.get(columns[name], []) if n != name]
        if same and status == "LIVE":
            status = "SUSPECT"
            why = "identical sample-for-sample to " + ", ".join(same)
        elif same:
            why += "; identical to " + ", ".join(same)
        intervals = [b - a for a, b in zip(changes, changes[1:])]
        rows.append({
            "index": i,
            "motec_channel": name,
            "unit": log.units[i],
            "status": status,
            "min": min(finite) if finite else "",
            "max": max(finite) if finite else "",
            "distinct_values": distinct,
            "median_update_ms": round(statistics.median(intervals) * 1000, 1) if intervals else "",
            "pitwall_keys": " ".join(by_motec.get(name, [])),
            "note": why,
        })
    return rows
