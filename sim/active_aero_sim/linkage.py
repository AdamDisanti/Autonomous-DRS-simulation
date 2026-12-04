"""Side-view linkage kinematics for the Aero elements visualization (SIMULATION ONLY).

TRACED FROM CONCEPT SKETCHES, NOT CAD. Every pivot, length and angle comes from
config/aero_linkages_example_only.json. That file was traced from the team's FW3 (front) and RW2 (rear)
concept sketches. Replace it when the mechanical team finalises the CAD.

Each mechanism is a set of rigid bodies turning about fixed pivots, joined by couplers (pushrods):

    FW3  servo turns FA3 directly; couplers from FA3 drive FA2 and FA4
    RW2  motor crank -> bellcrank; bellcrank -> RB2 and -> RA2; RA2 -> RA3 -> RA4 ganged

One parameter u runs the whole mechanism: the driver (servo / motor) turns linearly with u, from the
HDF end (u = 0) to the LD end (u = 1). Every other body follows through the couplers, so flap angles
are generally not linear in u.

The sketches don't give coupler lengths or every horn direction. For each coupler, one horn direction
is left unset (null in the config) and solved here, so that the coupler has the same length at HDF and
at LD ("two-position synthesis"). Both ends of travel then hit the configured flap angles exactly. In
between, the angles follow from the loop closures. The page gets a table of body rotations over u and
interpolates it, for the live view and for dragging elements by hand.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"
GEOMETRY_FILE = "aero_linkages_example_only.json"
SAMPLES = 101             # u = 0, 0.01, ... 1 in the table sent to the page
MIN_TRANSMISSION_DEG = 15  # a coupler closer than this to its horn line has almost no leverage


class LinkageError(ValueError):
    """The geometry can't make a working linkage (no coupler length fits, or the loop can't close)."""


def _e(deg: float) -> tuple[float, float]:
    r = math.radians(deg)
    return math.cos(r), math.sin(r)


def _add(p, r, deg):
    ex, ey = _e(deg)
    return (p[0] + r * ex, p[1] + r * ey)


def _wrap(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def foil(le, chord: float, angle_deg: float, thickness: float, camber: float, n: int = 18) -> list[list[float]]:
    """Closed outline of a cambered section (NACA 4-digit thickness, parabolic camber), chord from `le`."""
    ux, uy = _e(angle_deg)
    nx, ny = -uy, ux
    up, lo = [], []
    for i in range(n + 1):
        x = (1 - math.cos(math.pi * i / n)) / 2
        t = 5 * thickness * chord * (0.2969 * math.sqrt(x) - 0.126 * x - 0.3516 * x * x + 0.2843 * x ** 3 - 0.1036 * x ** 4)
        c = camber * chord * 4 * x * (1 - x)
        bx, by = le[0] + ux * x * chord + nx * c, le[1] + uy * x * chord + ny * c
        up.append([round(bx + nx * t, 2), round(by + ny * t, 2)])
        lo.insert(0, [round(bx - nx * t, 2), round(by - ny * t, 2)])
    return up + lo[1:-1]


class Mechanism:
    """One linkage (FW3 or RW2): bodies, solved horn directions and coupler lengths, rotations over u."""

    def __init__(self, name: str, spec: dict):
        self.name, self.spec = name, spec
        self.bodies = {k: dict(v) for k, v in spec["bodies"].items()}
        drivers = [k for k, b in self.bodies.items() if b["kind"] == "driver"]
        if len(drivers) != 1:
            raise LinkageError(f"{name}: needs exactly one driver body, has {drivers}")
        self.driver = drivers[0]
        self.u = [i / (SAMPLES - 1) for i in range(SAMPLES)]
        self.rot: dict[str, list[float]] = {}  # body -> rotation from HDF (deg) at each u
        self.offsets: dict[tuple[str, str], float] = {}  # (body, pin) -> absolute pin angle at HDF
        self.couplers: list[dict] = []
        for k, b in self.bodies.items():
            if b["kind"] == "fixed":
                continue
            for p, pt in b.get("points", {}).items():
                if pt["offset_deg"] is not None:
                    self.offsets[(k, p)] = self._chord_ref(k) + pt["offset_deg"]
        self.rot[self.driver] = [u * self.delta(self.driver) for u in self.u]
        for link in spec["links"]:
            self._solve_link(link)
        missing = [k for k, b in self.bodies.items() if b["kind"] != "fixed" and k not in self.rot]
        if missing:
            raise LinkageError(f"{name}: no coupler drives {missing}")

    # ------------------------------------------------------------ body helpers
    def _chord_ref(self, body: str) -> float:
        b = self.bodies[body]
        return b["hdf_deg"] if "hdf_deg" in b else 0.0

    def delta(self, body: str) -> float:
        """Rotation from the HDF end to the LD end (deg)."""
        b = self.bodies[body]
        return b["ld_deg"] - b["hdf_deg"] if "hdf_deg" in b else b["rotation_deg"]

    def pin(self, body: str, pin: str, rot: float, offset: float | None = None) -> tuple[float, float]:
        b = self.bodies[body]
        off = self.offsets[(body, pin)] if offset is None else offset
        return _add(b["pivot"], b["points"][pin]["r"], off + rot)

    # ------------------------------------------------------------ solving
    def _solve_link(self, link: dict) -> None:
        (fb, fp), (tb, tp) = link["from"], link["to"]
        if fb not in self.rot:
            raise LinkageError(f"{self.name}: link {fb}->{tb} comes before anything drives {fb}")
        if tb in self.rot:
            raise LinkageError(f"{self.name}: {tb} is driven twice")
        if (tb, tp) in self.offsets and (fb, fp) not in self.offsets:
            raise LinkageError(f"{self.name}: {tb}.{tp} has a fixed offset, so {fb}.{fp} must too (only driven pins are solved)")
        if (fb, fp) in self.offsets:
            candidates = [self.offsets[(fb, fp)]]
        else:  # both pins free: try driving-pin directions every 5 deg and keep the best leverage
            candidates = [float(a) for a in range(0, 360, 5)]
        best = None
        for fo in candidates:
            for trial in self._candidates(fb, fp, tb, tp, fo):
                if best is None or trial["min_transmission_deg"] > best["min_transmission_deg"]:
                    best = trial
        if best is None:
            raise LinkageError(f"{self.name}: no coupler from {fb}.{fp} to {tb}.{tp} reaches both ends of travel "
                               f"without passing through a dead point (move the pins or change the rotations)")
        if best["min_transmission_deg"] < MIN_TRANSMISSION_DEG:
            raise LinkageError(f"{self.name}: {fb}->{tb} coupler has only {best['min_transmission_deg']:.0f} deg of "
                               f"transmission angle somewhere in its travel (needs {MIN_TRANSMISSION_DEG})")
        self.offsets[(fb, fp)], self.offsets[(tb, tp)] = best["from_offset"], best["to_offset"]
        self.rot[tb] = best["rot"]
        self.couplers.append({"from": [fb, fp], "to": [tb, tp], "length": round(best["length"], 3),
                              "min_transmission_deg": round(best["min_transmission_deg"], 1)})

    def _candidates(self, fb, fp, tb, tp, fo):
        """Every working coupler for driving-pin direction fo: the driven pin's direction is solved so the
        coupler is the same length at HDF and LD, then the loop is followed over the whole travel."""
        if (tb, tp) in self.offsets:  # driven pin fixed too: the coupler length is set by the HDF pose
            fixed = self.offsets[(tb, tp)]
            t = self._follow(fb, fp, tb, tp, fo, fixed)
            return [t] if t else []
        f_rot, d_to = self.rot[fb], self.delta(tb)
        r_to, o_to = self.bodies[tb]["points"][tp]["r"], self.bodies[tb]["pivot"]
        p0, p1 = self.pin(fb, fp, f_rot[0], fo), self.pin(fb, fp, f_rot[-1], fo)

        def g(beta):
            return math.dist(p0, _add(o_to, r_to, beta)) - math.dist(p1, _add(o_to, r_to, beta + d_to))

        out, step = [], 2.0
        betas = [i * step for i in range(int(360 / step) + 1)]
        vals = [g(b) for b in betas]
        for b0, b1, v0, v1 in zip(betas, betas[1:], vals, vals[1:]):
            if v0 == 0 or v0 * v1 < 0:
                lo, hi, vlo = b0, b1, v0
                for _ in range(50):
                    mid = (lo + hi) / 2
                    vm = g(mid)
                    if vlo * vm <= 0:
                        hi = mid
                    else:
                        lo, vlo = mid, vm
                t = self._follow(fb, fp, tb, tp, fo, (lo + hi) / 2)
                if t:
                    out.append(t)
        return out

    def _follow(self, fb, fp, tb, tp, fo, to):
        """Close the loop at every u, staying on the branch that starts at the HDF pose. None if it can't."""
        length = math.dist(self.pin(fb, fp, self.rot[fb][0], fo), _add(self.bodies[tb]["pivot"], self.bodies[tb]["points"][tp]["r"], to))
        o, r = self.bodies[tb]["pivot"], self.bodies[tb]["points"][tp]["r"]
        rots, worst, prev = [], 90.0, 0.0
        for fr in self.rot[fb]:
            p = self.pin(fb, fp, fr, fo)
            d = math.dist(p, o)
            if d == 0 or d > r + length or d < abs(r - length):
                return None
            # pin angle on the 'to' body: circle(o, r) meets circle(p, length)
            base = math.degrees(math.atan2(p[1] - o[1], p[0] - o[0]))
            half = math.degrees(math.acos(max(-1.0, min(1.0, (r * r + d * d - length * length) / (2 * r * d)))))
            cands = [_wrap(base + s * half - to) for s in (1, -1)]
            rot = min(cands, key=lambda c: abs(_wrap(c - prev)))
            if abs(_wrap(rot - prev)) > 20:  # jumped branches between samples: the loop passed a dead point
                return None
            rot = prev + _wrap(rot - prev)
            q = _add(o, r, to + rot)
            # transmission angle: coupler vs horn at the driven pin (90 = best leverage)
            hx, hy, cx, cy = q[0] - o[0], q[1] - o[1], p[0] - q[0], p[1] - q[1]
            mu = math.degrees(math.acos(max(-1.0, min(1.0, (hx * cx + hy * cy) / (math.hypot(hx, hy) * math.hypot(cx, cy))))))
            worst = min(worst, mu, 180 - mu)
            rots.append(rot)
            prev = rot
        if abs(rots[0]) > 1e-3 or abs(rots[-1] - self.delta(tb)) > 0.05:
            return None
        sign = 1 if self.delta(tb) > 0 else -1
        if any(sign * (b - a) < -1e-9 for a, b in zip(rots, rots[1:])):
            return None  # reverses mid-travel: the element would overshoot HDF/LD on the way
        return {"from_offset": fo, "to_offset": to, "rot": rots, "length": length, "min_transmission_deg": worst}

    # ------------------------------------------------------------ output for the page
    def view(self) -> dict:
        """Everything the page needs to draw and animate this mechanism (HDF pose + rotation table)."""
        out = self.spec["outline"]
        s, c, e = out["start"], out["curve_ctrl"], out["curve_end"]
        outline = [[round((1 - t) ** 2 * s[i] + 2 * (1 - t) * t * c[i] + t * t * e[i], 1) for i in (0, 1)]
                   for t in (k / 16 for k in range(17))] + out["then"]
        bodies = []
        for k, b in self.bodies.items():
            item = {"id": k, "kind": b["kind"], "label": b.get("label", k)}
            if b["kind"] == "fixed":
                f = b["foil"]
                item["shape"] = foil(f["le"], f["chord"], f["angle_deg"], f["thickness"], f["camber"])
            else:
                item["pivot"] = b["pivot"]
                item["pins"] = {p: [round(v, 3) for v in self.pin(k, p, 0.0)] for p in b.get("points", {})}
                item["rot"] = [round(v, 4) for v in self.rot[k]]
                if "hdf_deg" in b:
                    le = _add(b["pivot"], -b["pivot_frac"] * b["chord"], b["hdf_deg"])
                    item["shape"] = foil(le, b["chord"], b["hdf_deg"], b["thickness"], b["camber"])
                    item["hdf_deg"], item["ld_deg"] = b["hdf_deg"], b["ld_deg"]
                for extra in ("servo", "motor_r"):
                    if extra in b:
                        item[extra] = b[extra]
            bodies.append(item)
        return {"label": self.spec["label"], "outline": outline, "bodies": bodies, "driver": self.driver,
                "driver_rotation_deg": self.delta(self.driver), "couplers": self.couplers, "samples": SAMPLES}

    def angles_at(self, u: float) -> dict[str, float]:
        """Chord angle of every flap (and the driver's rotation) at travel fraction u, by table lookup."""
        x = min(max(u, 0.0), 1.0) * (SAMPLES - 1)
        i = min(int(x), SAMPLES - 2)
        f = x - i
        out = {}
        for k, b in self.bodies.items():
            if k in self.rot:
                r = self.rot[k][i] * (1 - f) + self.rot[k][i + 1] * f
                out[k] = (b["hdf_deg"] + r) if "hdf_deg" in b else r
        return out


def load_mechanisms(name: str = GEOMETRY_FILE) -> tuple[dict[str, Mechanism], dict[str, str]]:
    raw = json.loads((CONFIG_DIR / name).read_text(encoding="utf-8"))
    mechs = {k: Mechanism(k, v) for k, v in raw["mechanisms"].items()}
    channels = dict(raw["channels"])
    for ch, m in channels.items():
        if m not in mechs:
            raise LinkageError(f"channel {ch} uses unknown mechanism {m}")
    return mechs, channels


def geometry_payload(name: str = GEOMETRY_FILE) -> dict:
    """GET /api/aero/geometry: every mechanism's drawing and rotation table, and which channel uses which."""
    raw = json.loads((CONFIG_DIR / name).read_text(encoding="utf-8"))
    try:
        mechs, channels = load_mechanisms(name)
    except LinkageError as e:
        return {"error": str(e), "warning": raw.get("_WARNING", "")}
    return {"warning": raw.get("_WARNING", ""), "source": raw.get("_source", ""), "channels": channels,
            "mechanisms": {k: m.view() for k, m in mechs.items()}}
