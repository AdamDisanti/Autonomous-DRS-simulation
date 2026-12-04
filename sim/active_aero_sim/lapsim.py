"""Quick lap-time sim behind the pit wall's "Rerun" button: change aero / DRS triggers, see lap time move.

A quasi-steady-state point-mass model with two axles, so aero balance matters:
  * corner speed limit: the front or rear axle saturates first (static weight split + that axle's
    share of downforce, with tire load sensitivity);
  * acceleration: wheel power or rear-axle traction, whichever is lower, inside a friction ellipse;
  * braking: all four tires, inside the same ellipse;
  * DRS: the workbench's binary HD/LD controller gates (speed, throttle, brake, lateral g, steering;
    enter/exit dwell, immediate-HD aborts) run along the lap in time, and the flaps blend between
    HD and LD aero over `transition_s`.
  * DRS zones (kr27-01ZONE-dec, the primary strategy): with a ZoneSettings, DRS may only open inside
    zones taken from the same car's locked-HD lap (straights: power on, no brake, below
    `map_max_lat_g`, at least `min_len_s` long), under the zone gates; closing keeps the exit gates and
    immediate-HD guards (no pre-close). Same rules as the patched MATLAB workbench (scripts/drs_zones.py). Aero changes the speed profile, which changes the gates, so
    the two are iterated until the DRS pattern stops changing.

RESEARCH ESTIMATE, NOT A VALIDATED PREDICTION. Grip and power are tuned so the locked-HD laps land
near the friend's MATLAB workbench (team config, 80 whp, +2 kg): autocross 41.5 s, endurance 126.6 s (MATLAB 41.3 / 126.6).
Trust lap-time DIFFERENCES between settings more than absolute times; use the MATLAB check for
anything that matters. The DRS trigger defaults are the workbench's research values, not firmware.
"""
from __future__ import annotations

import csv
import math
from dataclasses import asdict, dataclass
from pathlib import Path

G = 9.81
RHO = 1.225


@dataclass
class AeroMode:
    cl: float          # downforce coefficient (positive = down)
    cd: float
    front_pct: float   # aero balance: % of total downforce on the front axle
    area_m2: float     # reference area (changes between modes because the flaps move)


@dataclass
class Triggers:
    """DRS-open (LD entry) conditions. Exit/abort thresholds keep the workbench's gaps to these."""
    speed_kmh: float = 60.0
    throttle_pct: float = 30.0   # open only at or above this throttle
    brake_pct: float = 3.0       # open only at or below this brake
    steer_deg: float = 5.0       # open only at or below this |road-wheel angle|


@dataclass
class ZoneSettings:
    """DRS zones as the primary strategy (kr27-01ZONE-dec). Defaults: the best no-pre-close rule of
    kr27-02/03ZONE-iter (zones on straights below 1.0 g, >= 0.5 s; open above 45 km/h, throttle >= 50 %,
    below 0.9 g). Simulation research values, not firmware."""
    min_len_s: float = 0.5        # shortest straight kept as a zone (on the reference lap)
    map_max_lat_g: float = 1.0    # zone map: reference lap below this lateral g (straights only)
    min_gap_s: float = 1.0        # zone map: a cluster of zones closer than this keeps its longest (kr27-04ZONE-iter)
    speed_kmh: float = 45.0       # open inside a zone above this speed
    throttle_pct: float = 50.0    # ... at or above this throttle
    ay_g: float = 0.9             # ... below this lateral g


@dataclass
class Vehicle:
    # From the team workbench config (team-preliminary-2026-11-10.json): 293.2 kg + 2 kg DRS hardware,
    # 50 % front, wheelbase, CG height, 80 hp peak at the wheels.
    mass_kg: float = 295.2
    front_mass_frac: float = 0.50
    wheelbase_m: float = 1.5748
    cg_height_m: float = 0.236
    peak_wheel_power_w: float = 80.0 * 745.7
    # Tuned (2026-11-29) to the workbench locked-HD laps: lap time, peak lateral g and peak braking g
    # on autocross (41.32 s, 2.03 g, -1.88 g) and endurance (126.63 s, 2.42 g, -1.96 g). Not measured.
    power_use: float = 0.80      # average share of peak power across the gears / rpm band
    mu_lat: float = 1.58
    mu_long: float = 1.45        # traction
    mu_brake: float = 1.20
    load_sens: float = 0.25      # mu drop per +100 % axle load over static
    crr: float = 0.015
    top_speed_mps: float = 33.0  # gearing / rev limit


@dataclass
class Controller:
    """Workbench binary HD/LD controller (team config). Gaps are measured from the entry triggers."""
    speed_exit_gap_kmh: float = 10.0
    throttle_exit_gap_pct: float = 10.0
    throttle_abort_gap_pct: float = 10.0
    brake_abort_gap_pct: float = 2.0
    steer_exit_gap_deg: float = 0.8
    steer_abort_gap_deg: float = 1.0
    ay_enter_g: float = 0.5
    ay_exit_g: float = 1.05
    ay_abort_g: float = 1.1
    ax_abort_g: float = -0.15
    enter_dwell_s: float = 0.025
    exit_dwell_s: float = 0.05
    transition_s: float = 0.3    # kr27-01AERO-dec: actuator target ~300 ms (R.ACT.1), not demonstrated


# kr27-02AERO-dec team aero map from angle-of-attack sweeps (2026-11-29); LD is a close estimate for now.
# LD keeps its own reference area. (Earlier kr27-01AERO-dec map: HD 4.01/1.55/48.5%/1.102, LD 2.54/0.93/64.8%/1.0078.)
DEFAULT_HD = AeroMode(cl=4.016, cd=1.577, front_pct=52.0, area_m2=1.106)
DEFAULT_LD = AeroMode(cl=3.0, cd=1.0, front_pct=62.0, area_m2=0.963)


@dataclass
class Track:
    id: str
    name: str
    s: list[float]       # distance, m
    kappa: list[float]   # racing-line curvature, 1/m
    closed: bool
    source: str


# ---------------------------------------------------------------- tracks

ROOT = Path(__file__).resolve().parents[2]
TRACK_FILES = {  # extracted racing lines from the workbench's own runs (local car_data, gitignored)
    "autocross": ("Autocross 2026", "car_data/tracks/lapsim_autocross_2026.csv", False),
    "endurance": ("Endurance 2026 (1 lap)", "car_data/tracks/lapsim_endurance_2026.csv", True),
}


def _load_csv_track(tid: str, name: str, path: Path, closed: bool) -> Track:
    s, k = [], []
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            s.append(float(r["distance_m"]))
            k.append(float(r["curvature_1_per_m"]))
    return Track(tid, name, s, k, closed, f"workbench racing line ({path.name})")


def _synthetic_track() -> Track:
    from .track import build_lap  # the dashboard's invented autocross layout
    lap = build_lap()
    s, k, nxt = [], [], 0.0
    for si, ki in zip(lap.s, lap.kappa):
        if si >= nxt:
            s.append(si)
            k.append(ki)
            nxt = si + 1.0
    return Track("synthetic", "Synthetic autocross (invented)", s, k, False, "invented layout (sim/active_aero_sim/track.py)")


def available_tracks(root: Path = ROOT) -> dict[str, Track]:
    out = {}
    for tid, (name, rel, closed) in TRACK_FILES.items():
        if (root / rel).exists():
            out[tid] = _load_csv_track(tid, name, root / rel, closed)
    out["synthetic"] = _synthetic_track()
    return out


# ---------------------------------------------------------------- physics

class _Model:
    def __init__(self, veh: Vehicle, hd: AeroMode, ld: AeroMode):
        self.v = veh
        self.wf = veh.mass_kg * G * veh.front_mass_frac
        self.wr = veh.mass_kg * G * (1 - veh.front_mass_frac)
        # per-mode aero force coefficients: 0.5*rho*A*C (N per (m/s)^2), split to axles
        self.hd = self._coefs(hd)
        self.ld = self._coefs(ld)

    @staticmethod
    def _coefs(m: AeroMode) -> tuple[float, float, float]:
        cla, cda = 0.5 * RHO * m.area_m2 * m.cl, 0.5 * RHO * m.area_m2 * m.cd
        return cla * m.front_pct / 100, cla * (1 - m.front_pct / 100), cda

    def aero(self, f: float) -> tuple[float, float, float]:
        """(front downforce, rear downforce, drag) coefficients with the flaps a fraction f toward LD."""
        return tuple(h + (l - h) * f for h, l in zip(self.hd, self.ld))  # type: ignore[return-value]

    def mu(self, mu0: float, fz: float, fz0: float) -> float:
        return mu0 * max(0.5, 1 - self.v.load_sens * (fz / fz0 - 1))

    def ay_cap(self, v: float, c) -> float:
        q = v * v
        ff, fr = self.wf + q * c[0], self.wr + q * c[1]
        m = self.v.mass_kg
        cap_f = self.mu(self.v.mu_lat, ff, self.wf) * ff / (m * self.v.front_mass_frac)
        cap_r = self.mu(self.v.mu_lat, fr, self.wr) * fr / (m * (1 - self.v.front_mass_frac))
        return min(cap_f, cap_r)

    def v_limit(self, kappa: float, c) -> float:
        top, k = self.v.top_speed_mps, abs(kappa)
        if k < 1e-6 or top * top * k <= self.ay_cap(top, c):
            return top
        lo, hi = 0.0, top
        for _ in range(28):
            mid = 0.5 * (lo + hi)
            if mid * mid * k <= self.ay_cap(mid, c):
                lo = mid
            else:
                hi = mid
        return lo

    def resist(self, v: float, c) -> float:
        q = v * v
        return q * c[2] + self.v.crr * (self.v.mass_kg * G + q * (c[0] + c[1]))

    def drive_force_max(self, v: float, c, usage: float) -> tuple[float, float]:
        """(max drive force, power-limited force) at speed v with lateral grip usage 0..1."""
        veh = self.v
        f_pow = veh.peak_wheel_power_w * veh.power_use / max(v, 1.0)
        rear = self.wr + v * v * c[1]
        mu = self.mu(veh.mu_long, rear, self.wr)
        f_trac = mu * rear / max(0.3, 1 - mu * veh.cg_height_m / veh.wheelbase_m)  # with load transfer
        return min(f_pow, f_trac * math.sqrt(max(0.0, 1 - usage * usage))), f_pow

    def brake_force_max(self, v: float, c, usage: float) -> float:
        fz = self.v.mass_kg * G + v * v * (c[0] + c[1])
        mu = self.mu(self.v.mu_brake, fz, self.v.mass_kg * G)
        return mu * fz * math.sqrt(max(0.0, 1 - usage * usage))


def _usage(model: _Model, v: float, kappa: float, c) -> float:
    return min(1.0, v * v * abs(kappa) / max(model.ay_cap(v, c), 1e-6))


def _speed_profile(model: _Model, s, kappa, f, closed: bool, vlim_cache: dict) -> list[float]:
    n = len(s)
    coefs = [model.aero(fi) for fi in f]
    vlim = []
    for i in range(n):
        key = (i, round(f[i], 4))
        if key not in vlim_cache:
            vlim_cache[key] = model.v_limit(kappa[i], coefs[i])
        vlim.append(vlim_cache[key])
    m = model.v.mass_kg
    ds = [s[i + 1] - s[i] for i in range(n - 1)]

    def forward(v0):
        vf = [0.0] * n
        vf[0] = min(v0, vlim[0])
        for i in range(n - 1):
            v, c = vf[i], coefs[i]
            fmax, _ = model.drive_force_max(v, c, _usage(model, v, kappa[i], c))
            a = (fmax - model.resist(v, c)) / m
            vf[i + 1] = min(math.sqrt(max(v * v + 2 * a * ds[i], 0.0)), vlim[i + 1])
        return vf

    def backward(v_end):
        vb = [0.0] * n
        vb[-1] = min(v_end, vlim[-1])
        for i in range(n - 2, -1, -1):
            v, c = vb[i + 1], coefs[i + 1]
            dec = (model.brake_force_max(v, c, _usage(model, v, kappa[i + 1], c)) + model.resist(v, c)) / m
            vb[i] = min(math.sqrt(v * v + 2 * dec * ds[i]), vlim[i])
        return vb

    if closed:  # flying lap: iterate the wrap-around speed (a few passes settle it)
        v_wrap = min(vlim)
        for _ in range(4):
            vf = forward(v_wrap)
            vb = backward(vf[-1])
            v_wrap = min(vf[-1], vb[0])
    else:       # standing start, free finish (as the workbench autocross)
        vf, vb = forward(0.0), backward(math.inf)
    return [min(a, b) for a, b in zip(vf, vb)]


def _signals(model: _Model, s, kappa, f, v):
    """Per-point time step and the channels the DRS controller reads."""
    n, m, L = len(s), model.v.mass_kg, model.v.wheelbase_m
    out = []
    for i in range(n):
        j = min(i + 1, n - 1)
        ds = s[j] - s[i] if j > i else s[i] - s[i - 1]
        vi, vj = v[i], v[j] if j > i else v[i]
        dt = 2 * ds / max(vi + vj, 0.05)
        ax = (vj * vj - vi * vi) / (2 * ds) if ds > 0 else 0.0
        c = model.aero(f[i])
        need = m * ax + model.resist(vi, c)
        _, f_pow = model.drive_force_max(vi, c, 0.0)
        thr = 100 * min(1.0, max(0.0, need / f_pow)) if need > 0 else 0.0
        brk = 100 * min(1.0, -need / model.brake_force_max(vi, c, 0.0)) if need < 0 else 0.0
        out.append({"dt": dt, "v": vi, "ax_g": ax / G, "ay_g": vi * vi * kappa[i] / G,
                    "thr": thr, "brk": brk, "steer": math.degrees(math.atan(L * kappa[i]))})
    return out


def _in_zones(s: float, zones) -> bool:
    return any(a <= s <= b for a, b in zones)


def _run_drs(sig, trig: Triggers, ctl: Controller, laps: int, s=None, zones=None,
             zs: ZoneSettings | None = None) -> tuple[list[float], list[str]]:
    """Walk the workbench binary HD/LD controller along the lap (reactive), or the zone controller when
    `zones` (list of [start, end] m) and `zs` are given. Returns (flap fraction toward LD,
    controller state HD / TO_LD / LD / TO_HD) per point."""
    ent = {"spd": trig.speed_kmh, "thr": trig.throttle_pct, "brk": trig.brake_pct, "str": trig.steer_deg}
    spd_exit = trig.speed_kmh - ctl.speed_exit_gap_kmh
    thr_exit = trig.throttle_pct - ctl.throttle_exit_gap_pct
    thr_abort = trig.throttle_pct - ctl.throttle_abort_gap_pct
    brk_abort = trig.brake_pct + ctl.brake_abort_gap_pct
    str_exit = trig.steer_deg + ctl.steer_exit_gap_deg
    str_abort = trig.steer_deg + ctl.steer_abort_gap_deg
    zone_mode = zs is not None and zones is not None
    if zone_mode:  # as scripts/drs_zones.zone_config: hold gates must not close DRS the moment it opens
        spd_exit = min(spd_exit, zs.speed_kmh - 5)
        thr_exit = min(thr_exit, zs.throttle_pct - 10)
        z_ay, z_str = min(zs.ay_g, ctl.ay_exit_g), str_exit - 0.3
    # States as in the workbench: HD, LD, and a transition toward either. A transition runs to its
    # end before the gates are looked at again; only an immediate-HD abort interrupts one heading
    # to LD, and nothing interrupts one heading to HD.
    state, pos, dwell = "HD", 0.0, 0.0
    frac, target = [], []
    for lap in range(laps):
        frac, target = [], []
        for i, x in enumerate(sig):
            kmh, ay = x["v"] * 3.6, abs(x["ay_g"])
            abort = (x["brk"] >= brk_abort or x["ax_g"] <= ctl.ax_abort_g or ay >= ctl.ay_abort_g
                     or abs(x["steer"]) >= str_abort or x["thr"] < thr_abort)
            if state == "HD":
                if zone_mode:
                    ok = (not abort and _in_zones(s[i], zones) and kmh >= zs.speed_kmh and x["thr"] >= zs.throttle_pct
                          and x["brk"] <= ent["brk"] and ay <= z_ay and abs(x["steer"]) <= z_str)
                else:
                    ok = (not abort and kmh >= ent["spd"] and x["thr"] >= ent["thr"] and x["brk"] <= ent["brk"]
                          and ay <= ctl.ay_enter_g and abs(x["steer"]) <= ent["str"])
                # dwell = how long the gates have held BEFORE this point (a point is ~30 ms long, more
                # than the 25 ms dwell, so counting the point itself would let one point open the DRS)
                if ok and dwell >= ctl.enter_dwell_s:
                    state, dwell = "TO_LD", 0.0
                else:
                    dwell = dwell + x["dt"] if ok else 0.0
            elif state == "LD":
                if abort:
                    state, dwell = "TO_HD", 0.0
                else:
                    leave = (kmh < spd_exit or x["thr"] < thr_exit or x["brk"] > ent["brk"]
                             or ay > ctl.ay_exit_g or abs(x["steer"]) > str_exit)
                    if leave and dwell >= ctl.exit_dwell_s:
                        state, dwell = "TO_HD", 0.0
                    else:
                        dwell = dwell + x["dt"] if leave else 0.0
            elif state == "TO_LD" and abort:
                state = "TO_HD"
            frac.append(pos)  # aero present at this point; the command acts from here on
            goal = 1.0 if state in ("LD", "TO_LD") else 0.0
            step = x["dt"] / max(ctl.transition_s, 1e-3)
            pos = min(goal, pos + step) if goal > pos else max(goal, pos - step)
            if state == "TO_LD" and pos >= 1.0:
                state = "LD"
            elif state == "TO_HD" and pos <= 0.0:
                state = "HD"
            target.append(state)
    return frac, target


@dataclass
class LapResult:
    lap_time_s: float
    v: list[float]
    f: list[float]
    target: list[str]
    sig: list[dict]
    passes: int = 1
    converged: bool = True
    spread_s: float = 0.0   # lap-time spread between alternating solutions when not converged


def _lap(model, track: Track, trig: Triggers | None, ctl: Controller, max_passes: int = 16,
         zones=None, zs: ZoneSettings | None = None) -> LapResult:
    s, k, n = track.s, track.kappa, len(track.s)
    cache: dict = {}
    f = [0.0] * n
    v = _speed_profile(model, s, k, f, track.closed, cache)
    sig = _signals(model, s, k, f, v)
    if trig is None:  # locked HD
        return LapResult(sum(x["dt"] for x in sig[:-1]), v, f, ["HD"] * n, sig)
    history = []
    for p in range(1, max_passes + 1):
        f_new, target = _run_drs(sig, trig, ctl, laps=2 if track.closed else 1, s=s, zones=zones, zs=zs)
        change = max(abs(a - b) for a, b in zip(f_new, f))
        f = f_new
        v = _speed_profile(model, s, k, f, track.closed, cache)
        sig = _signals(model, s, k, f, v)
        t = sum(x["dt"] for x in sig[:-1])
        history.append((t, v, f, target, sig))
        if change < 1e-3:
            return LapResult(t, v, f, target, sig, p, True)
    # Not settled: the DRS pattern alternates between solutions (a gate sits right at its threshold
    # somewhere, and opening there moves the car back across it). The workbench reports the same
    # thing as coupling_converged = false. Report the slowest recent pass, not the optimistic one,
    # and how far apart the alternatives are.
    recent = history[-4:]
    t, v, f, target, sig = max(recent, key=lambda h: h[0])
    res = LapResult(t, v, f, target, sig, max_passes, False)
    res.spread_s = t - min(h[0] for h in recent)
    return res


def _downsample(n: int, max_pts: int = 700) -> list[int]:
    step = max(1, math.ceil(n / max_pts))
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    return idx


def zone_map(track: Track, base: LapResult, zs: ZoneSettings, brake_pct: float) -> list[list[float]]:
    """DRS zones from the locked-HD lap, as the car would get them from a closed-wing reference lap."""
    from .zones import zones_from_lap
    t, acc = [], 0.0
    for x in base.sig:
        t.append(acc)
        acc += x["dt"]
    zm = zones_from_lap(track.s, t, [x["thr"] / 100 for x in base.sig], [x["brk"] / 100 for x in base.sig],
                        min_len_s=zs.min_len_s, throttle_on=0.30, brake_off=brake_pct / 100,
                        lat_g=[x["ay_g"] for x in base.sig], max_lat_g=zs.map_max_lat_g or None, min_gap_s=zs.min_gap_s)
    return [[round(a, 1), round(b, 1)] for a, b in zm.zones]


def simulate(track: Track, hd: AeroMode = DEFAULT_HD, ld: AeroMode = DEFAULT_LD, triggers: Triggers | None = None,
             vehicle: Vehicle | None = None, controller: Controller | None = None,
             zones: ZoneSettings | None = None, zone_map_m: list | None = None, reactive: bool = True) -> dict:
    """Active-DRS lap vs the same car locked in HD. JSON-ready dict for the dashboard.
    With `zones`, DRS runs on zones (primary) and the reactive-only lap is reported alongside
    (reactive=False skips it). `zone_map_m` uses a given map (e.g. from a measured MoTeC lap)
    instead of one from the model's own locked-HD lap."""
    triggers = triggers or Triggers()
    veh, ctl = vehicle or Vehicle(), controller or Controller()
    model = _Model(veh, hd, ld)
    base = _lap(model, track, None, ctl)
    zmap = (zone_map_m if zone_map_m is not None else zone_map(track, base, zones, triggers.brake_pct)) if zones else None
    act = _lap(model, track, triggers, ctl, zones=zmap, zs=zones)
    reactive = _lap(model, track, triggers, ctl) if zones and reactive else None
    dts = [x["dt"] for x in act.sig]
    # Count like the workbench: an opening is the flaps reaching LD; a move toward LD cut short by an
    # immediate-HD abort (common in fast S-bends) is counted separately.
    openings = sum(1 for a, b in zip(act.target, act.target[1:]) if a != "LD" and b == "LD")
    aborted = sum(1 for a, b in zip(act.target, act.target[1:]) if a == "TO_LD" and b == "TO_HD")
    t_ld = sum(dt for dt, tg in zip(dts[:-1], act.target) if tg == "LD")
    idx = _downsample(len(track.s))
    return {
        "track": {"id": track.id, "name": track.name, "length_m": round(track.s[-1] - track.s[0], 1),
                  "closed": track.closed, "source": track.source},
        "lap_time_s": act.lap_time_s,
        "locked_hd_lap_time_s": base.lap_time_s,
        "drs_gain_s": base.lap_time_s - act.lap_time_s,
        "ld_time_pct": 100 * t_ld / act.lap_time_s,
        "ld_openings": openings,
        "ld_aborted": aborted,
        "max_speed_kmh": max(act.v) * 3.6,
        "converged": act.converged,
        "drs_mode": "zones" if zones else "reactive",
        "zones": zmap,
        "reactive_lap_time_s": reactive.lap_time_s if reactive else None,
        "reactive_gain_s": base.lap_time_s - reactive.lap_time_s if reactive else None,
        "unsettled_spread_s": act.spread_s,
        "passes": act.passes,
        "inputs": {"hd": asdict(hd), "ld": asdict(ld), "triggers": asdict(triggers),
                   "zones": asdict(zones) if zones else None},
        "trace": {
            "s": [round(track.s[i], 1) for i in idx],
            "v_kmh": [round(act.v[i] * 3.6, 2) for i in idx],
            "v_hd_kmh": [round(base.v[i] * 3.6, 2) for i in idx],
            "ld": [round(act.f[i], 3) for i in idx],
        },
    }


def _num(d: dict, key: str, lo: float, hi: float) -> float:
    v = float(d[key])
    if not (math.isfinite(v) and lo <= v <= hi):
        raise ValueError(f"{key}={v} outside {lo}..{hi}")
    return v


def parse_request(msg: dict) -> tuple[AeroMode, AeroMode, Triggers, ZoneSettings | None]:
    """Validate a dashboard request: {hd:{cl,cd,front_pct,area_m2}, ld:{...}, triggers:{...},
    drs_mode: "zones" (default) | "reactive", zones:{min_len_s, map_max_lat_g, speed_kmh, throttle_pct, ay_g}}.
    The triggers are the reactive thresholds: the whole strategy in "reactive", the backup in "zones"."""
    def mode(d: dict, dflt: AeroMode) -> AeroMode:
        d = {**asdict(dflt), **(d or {})}
        return AeroMode(cl=_num(d, "cl", 0, 10), cd=_num(d, "cd", 0.05, 5),
                        front_pct=_num(d, "front_pct", 0, 100), area_m2=_num(d, "area_m2", 0.2, 3))
    t = {**asdict(Triggers()), **(msg.get("triggers") or {})}
    trig = Triggers(speed_kmh=_num(t, "speed_kmh", 0, 200), throttle_pct=_num(t, "throttle_pct", 0, 100),
                    brake_pct=_num(t, "brake_pct", 0, 100), steer_deg=_num(t, "steer_deg", 0, 45))
    dm = msg.get("drs_mode", "zones")
    if dm not in ("zones", "reactive"):
        raise ValueError(f"drs_mode={dm!r}: zones or reactive")
    zs = None
    if dm == "zones":
        z = {**asdict(ZoneSettings()), **(msg.get("zones") or {})}
        zs = ZoneSettings(min_len_s=_num(z, "min_len_s", 0.1, 10), map_max_lat_g=_num(z, "map_max_lat_g", 0, 3),
                          min_gap_s=_num(z, "min_gap_s", 0, 10),
                          speed_kmh=_num(z, "speed_kmh", 0, 200), throttle_pct=_num(z, "throttle_pct", 0, 100),
                          ay_g=_num(z, "ay_g", 0, 3))
    return mode(msg.get("hd"), DEFAULT_HD), mode(msg.get("ld"), DEFAULT_LD), trig, zs


def defaults() -> dict:
    return {"hd": asdict(DEFAULT_HD), "ld": asdict(DEFAULT_LD), "triggers": asdict(Triggers()),
            "drs_mode": "zones", "zones": asdict(ZoneSettings())}

