"""Side-view linkage kinematics for the actuator visualizer (SIMULATION ONLY).

PLACEHOLDER GEOMETRY. Every length and pivot comes from
config/linkage_geometry_example_only.json, which is invented until the mechanical
team supplies CAD pivots, lengths and the motor-to-wing calibration curve.

Each channel is drawn as a planar four-bar in the element's side view
(x rearward, z up, mm, origin at the element pivot):

    motor shaft O2 --crank--> A --coupler--> B <--horn-- element pivot O4

The horn is rigid with the element, so the element angle fixes B, and the crank
angle that closes the loop is solved from it. That is the display direction only:
the plant still moves the element directly (plant.py). Phase 3 turns this around
(motor drives, linkage maps to the output) to model motor-vs-output disagreement.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"
GEOMETRY_FILE = "linkage_geometry_example_only.json"


@dataclass(frozen=True)
class Linkage:
    channel: str
    chord_mm: float              # pivot to trailing edge
    le_overhang_mm: float        # pivot to leading edge
    angle_at_hdf_deg: float      # chord angle above +x (rearward) at the HDF end
    direction: int               # +1: element angle grows with plant position, -1: shrinks
    horn_mm: float               # O4 -> B
    horn_offset_deg: float       # horn angle relative to the chord
    motor_xz_mm: tuple[float, float]  # O2, relative to the pivot
    crank_mm: float              # O2 -> A
    coupler_mm: float            # A -> B
    branch: int                  # which of the two loop closures (+1 / -1)

    def element_angle_deg(self, position_deg: float, hdf_position_deg: float) -> float:
        """Plant position (0 = HDF end) -> chord angle in the side view."""
        return self.angle_at_hdf_deg + self.direction * (position_deg - hdf_position_deg)


class LinkageError(ValueError):
    """The loop can't close at this element angle (lengths or pivots are wrong)."""


def load_geometry(name: str = GEOMETRY_FILE) -> dict[str, Linkage]:
    raw = json.loads((CONFIG_DIR / name).read_text(encoding="utf-8"))
    return {ch: Linkage(channel=ch, motor_xz_mm=tuple(g.pop("motor_xz_mm")), **g)
            for ch, g in ((ch, dict(g)) for ch, g in raw["channels"].items())}


def _circle_intersection(c0, r0, c1, r1, branch):
    dx, dz = c1[0] - c0[0], c1[1] - c0[1]
    d = math.hypot(dx, dz)
    if d == 0 or d > r0 + r1 or d < abs(r0 - r1):
        return None
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(max(r0 * r0 - a * a, 0.0))
    mx, mz = c0[0] + a * dx / d, c0[1] + a * dz / d
    return (mx - branch * h * dz / d, mz + branch * h * dx / d)


def pose(g: Linkage, element_angle_deg: float) -> dict:
    """Joint positions (mm) and angles for one element angle. Raises LinkageError."""
    th = math.radians(element_angle_deg)
    te = (g.chord_mm * math.cos(th), g.chord_mm * math.sin(th))
    le = (-g.le_overhang_mm * math.cos(th), -g.le_overhang_mm * math.sin(th))
    hb = th + math.radians(g.horn_offset_deg)
    b = (g.horn_mm * math.cos(hb), g.horn_mm * math.sin(hb))
    o2 = g.motor_xz_mm
    a = _circle_intersection(o2, g.crank_mm, b, g.coupler_mm, g.branch)
    if a is None:
        raise LinkageError(f"{g.channel}: linkage can't close at {element_angle_deg:.1f} deg")
    crank = math.degrees(math.atan2(a[1] - o2[1], a[0] - o2[0]))
    # Transmission angle: between coupler and horn at B. Near 0 or 180 the motor
    # loses leverage on the element; linkage design usually keeps it within 40-140.
    v_cb = (a[0] - b[0], a[1] - b[1])
    v_hb = (-b[0], -b[1])
    cosm = (v_cb[0] * v_hb[0] + v_cb[1] * v_hb[1]) / (g.coupler_mm * g.horn_mm)
    return {
        "element_deg": element_angle_deg,
        "crank_deg": crank,
        "transmission_deg": math.degrees(math.acos(max(-1.0, min(1.0, cosm)))),
        "pivot": (0.0, 0.0), "le": le, "te": te, "horn": b, "crank_pin": a, "motor": o2,
    }


def channel_view(g: Linkage, position_deg: float, hdf_deg: float, ld_deg: float) -> dict:
    """Pose at a plant position plus the travel ends, with the motor crank referenced to HDF."""
    at = pose(g, g.element_angle_deg(position_deg, hdf_deg))
    hdf = pose(g, g.element_angle_deg(hdf_deg, hdf_deg))
    ld = pose(g, g.element_angle_deg(ld_deg, hdf_deg))
    at["motor_rel_deg"] = (at["crank_deg"] - hdf["crank_deg"] + 180) % 360 - 180
    return {"pose": at, "hdf": hdf, "ld": ld}
