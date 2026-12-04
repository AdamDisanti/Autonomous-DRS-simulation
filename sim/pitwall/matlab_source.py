"""MATLAB lap-sim source for the mock ESP32: every channel populated, nothing measured.

Replays an Artemis lap-sim run from car_data/matlab_simulated/<run>/ (sim_trace.csv or demo-sim.csv,
plus tire/suspension traces when present). Each channel carries a provenance label:
  matlab    - taken from the lap sim's output, or from it by plain geometry (yaw rate = speed x
              curvature, per-wheel speeds from yaw rate and track width, steering wheel = road wheel x ratio)
  synthetic - the lap sim doesn't model this sensor; a simple made-up model driven by the lap sim's
              speed / rpm / throttle / tire usage stands in (engine temps and pressures, lambda, battery,
              tire temps and pressures, brake pressures, GPS position). ARBITRARY NUMBERS.
"""
from __future__ import annotations

import bisect
import csv
import json
import math
from pathlib import Path

from .channels import CATALOG, OK

STEERING_RATIO = 4.62                    # steering wheel : road wheel (2026-10-12 measurement)
FRONT_TRACK_M, REAR_TRACK_M = 1.207, 1.17
MOTION_RATIO = (0.612, 0.677)            # wheel:spring, front / rear (team-supplied)
BRAKE_KPA_AT_FULL = 2000.0               # synthetic: 100% of the lap's brake proxy ~ 290 psi rear (real log max)
GPS_ORIGIN = (28.6043, -81.1984)         # placeholder: MATLAB track x/y are local metres, not GPS
AMBIENT_C = 30.0
TIRE_COLD_KPA, TIRE_COLD_C = 72.0, 25.0  # ~10.4 psi cold -> ~12-14 psi hot (lap sim tire data target: 12 psi)
ATM_KPA = 101.325

SIM_FILES = ("sim_trace.csv", "demo-sim.csv")
WORKBENCH_CONFIG = "workbench_config.json"  # present when the run was exported from the DRS workbench


def supervisor_thresholds(wb: dict) -> dict:
    """Workbench DRS triggers -> C supervisor config, in the units the mock feeds the supervisor.

    Speed and throttle map one-to-one (both have entry and exit values). The supervisor has a single
    limit for brake, steering, yaw and lateral g that both blocks LD and sends it back to HDF; the
    workbench's LD *entry* gates are used for it (brake 3 %, steering 5 deg, 0.5 g). Checked on the
    2026-11-29 autocross run: DRS open 3.9 s in the replay vs 3.3 s in the workbench, against 6.6 s
    with the workbench's exit values (it opened in bends the workbench waits out). The replay closes
    a little earlier in fast bends than the workbench, which stays open to 1.05 g. Brake goes through
    this source's synthetic pressure model (rear kPa = brake % x 20); steering is the steering-wheel
    angle (road wheel x 4.62). The yaw-rate limit is the yaw at which the lateral-g limit trips at the
    DRS-open speed, so above that speed it never trips first (the workbench has no yaw gate).
    """
    t, tm = wb["thresholds"], wb.get("timing", {})
    entry_mps = t["ld_enter_speed_kmh"] / 3.6
    lat = t["ld_enter_max_abs_ay_g"] * 9.81
    return {
        "ld_entry_speed_mps": entry_mps, "ld_exit_speed_mps": t["ld_exit_speed_kmh"] / 3.6,
        "ld_entry_throttle": t["ld_enter_throttle_pct"] / 100, "ld_exit_throttle": t["ld_exit_throttle_pct"] / 100,
        "ld_entry_debounce_ms": max(5, round(tm.get("ld_enter_s", 0.15) * 1000)),
        "hdf_brake_bar": t["ld_enter_max_brake_pct"] / 100 * BRAKE_KPA_AT_FULL / 100,
        "hdf_steering_rad": math.radians(t["ld_enter_max_abs_steer_deg"] * STEERING_RATIO),
        "hdf_lat_accel_mps2": lat,
        "hdf_yaw_rate_rps": lat / max(entry_mps, 1.0),
    }
CORNERS = ("fl", "fr", "rl", "rr")


def find_runs(matlab_dir: Path) -> list[Path]:
    """Run folders holding a lap-sim trace: DRS zone runs first (newest first), then reactive, then
    fixed-aero baselines (run_names); unnamed folders last, the most complete (with tire traces) first."""
    from active_aero_sim.run_names import parse  # noqa: PLC0415
    order = {"ZONE": 0, "REACT": 1, "BASE": 2}

    def key(d: Path):
        p = parse(d.name)
        return (order.get(p[1], 3), -p[0], p[2]) if p else (4, not (d / "tire_trace.csv").exists(), d.name)
    return sorted((d for d in matlab_dir.glob("*") if d.is_dir() and any((d / f).exists() for f in SIM_FILES)), key=key)


def _read(path: Path) -> dict[str, list[float]]:
    cols: dict[str, list[float]] = {}
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            for k, v in row.items():
                try:
                    cols.setdefault(k, []).append(float(v))
                except (TypeError, ValueError):
                    cols.setdefault(k, []).append(math.nan)
    return cols


def _interp_by(xs: list[float], ys: list[float], x: float) -> float:
    i = bisect.bisect_right(xs, x)
    if i <= 0:
        return ys[0]
    if i >= len(xs):
        return ys[-1]
    x0, x1 = xs[i - 1], xs[i]
    f = 0.0 if x1 == x0 else (x - x0) / (x1 - x0)
    return ys[i - 1] + f * (ys[i] - ys[i - 1])


class MatlabReplay:
    is_real = False

    def __init__(self, run_dir: str | Path):
        run_dir = Path(run_dir)
        sim_path = next(run_dir / f for f in SIM_FILES if (run_dir / f).exists())
        sim = _read(sim_path)
        self.run = run_dir.name
        self.t = sim["Time_s"]
        self.duration_s = self.t[-1]
        from active_aero_sim.run_names import label as run_label  # noqa: PLC0415
        self.label = (f"MATLAB lap sim · {run_label(run_dir)} · {self.duration_s:.1f} s lap · "
                      "CALCULATED by the lap sim, nothing measured")
        dist = sim["Distance_m"]
        self.distance_m = dist
        extra = {}
        for name in ("tire_trace.csv", "suspension_trace.csv"):  # distance-indexed: put them on the sim's rows
            if (run_dir / name).exists():
                tr = _read(run_dir / name)
                for k, v in tr.items():
                    if k not in ("Distance_m", "Speed_kmh"):
                        extra[k] = [_interp_by(tr["Distance_m"], v, d) for d in dist]
        self.has_tire_trace = "Util_FL_percent" in extra
        self.has_suspension = "FrontHeaveCompression_mm" in extra
        self.rows = self._build(sim, extra)
        self.provenance = self._provenance()
        # Workbench runs: run the supervisor with the triggers the lap was simulated with
        self.drs_config: dict | None = None
        if (run_dir / WORKBENCH_CONFIG).exists():
            self.drs_config = supervisor_thresholds(json.loads((run_dir / WORKBENCH_CONFIG).read_text()))
            self.label += " · DRS triggers from the workbench run"

    # ------------------------------------------------------------ per-row channel values
    def _build(self, sim: dict, extra: dict) -> list[dict[str, float]]:
        n = len(self.t)
        rows: list[dict[str, float]] = []
        # synthetic thermal states, integrated over two laps so the replayed lap starts warm
        coolant, oil = 80.0, 88.0
        tires = {c: 55.0 for c in CORNERS}
        heat = {c: [self._tire_heat(sim, extra, i, c) for i in range(n)] for c in CORNERS}
        mean_heat = sum(sum(h) for h in heat.values()) / (4 * n) or 1.0
        gain = 0.02 * 45.0 / mean_heat  # lap-average tire ~ ambient + 45 degC; L/R and F/R differences kept
        for lap in range(2):
            for i in range(n):
                dt = self.t[i] - self.t[i - 1] if i else 0.0
                v = sim["Speed_kmh"][i] / 3.6
                rpm, tps = sim["EngineSpeed_rpm"][i], sim["TPS_percent"][i]
                load = tps / 100.0 * min(1.0, rpm / 11000.0)
                coolant += dt * ((78.0 + 18.0 * load - coolant) / 40.0)
                oil += dt * ((coolant + 12.0 - oil) / 60.0)
                for c in CORNERS:
                    tires[c] += dt * (gain * heat[c][i] - 0.02 * (tires[c] - AMBIENT_C))
                if lap == 1:
                    rows.append(self._row(sim, extra, i, coolant, oil, dict(tires)))
        return rows

    @staticmethod
    def _tire_heat(sim, extra, i, corner) -> float:
        """Synthetic heating input: sliding power ~ |Fy| sin|slip| v + small Fx term (W). Without a
        tire trace, axle tire usage x speed stands in."""
        c = corner.upper()
        v = sim["Speed_kmh"][i] / 3.6
        if f"Fy_{c}_N" in extra:
            return (abs(extra[f"Fy_{c}_N"][i]) * abs(math.sin(math.radians(extra[f"SlipAngle_{c}_deg"][i])))
                    + 0.03 * abs(extra[f"Fx_{c}_N"][i])) * v
        axle = "Front" if c[0] == "F" else "Rear"
        return min(100.0, sim[f"Transient{axle}TireUsage_percent"][i]) * v

    def _row(self, sim, extra, i, coolant, oil, tires) -> dict[str, float]:
        g = lambda k: sim[k][i]  # noqa: E731
        v_kmh, rpm, tps = g("Speed_kmh"), g("EngineSpeed_rpm"), g("TPS_percent")
        v = v_kmh / 3.6
        yaw = v * g("Curvature_1_per_m")                       # rad/s, + = left
        r = {
            "speed_kmh": v_kmh, "gps_speed_kmh": v_kmh, "rpm": rpm, "gear": g("Gear"),
            "throttle_pedal_pct": tps, "throttle_pos_pct": tps * 0.88,
            "steering_deg": g("RoadWheelAngle_deg") * STEERING_RATIO,
            "yaw_rate_dps": math.degrees(yaw),
            "g_lat": g("Ay_g"), "g_long": g("Ax_g"), "g_vert": 1.0,
        }
        # per-wheel speeds from yaw rate and track width (no slip); inside wheels slower
        for c, track in (("fl", FRONT_TRACK_M), ("fr", FRONT_TRACK_M), ("rl", REAR_TRACK_M), ("rr", REAR_TRACK_M)):
            side = -1.0 if c[1] == "l" else 1.0
            r[f"wheel_speed_{c}_kmh"] = max(0.0, (v + side * yaw * track / 2.0) * 3.6)
        # brakes: lap-normalized brake proxy -> pressure; front/rear split from the tire trace's braking forces
        bps = g("BPS_normalized_percent") / 100.0
        front_share = 0.6
        if "Fx_FL_N" in extra:
            fx_f = -min(0.0, extra["Fx_FL_N"][i] + extra["Fx_FR_N"][i])
            fx_r = -min(0.0, extra["Fx_RL_N"][i] + extra["Fx_RR_N"][i])
            if fx_f + fx_r > 50.0:
                front_share = fx_f / (fx_f + fx_r)
        r["brake_rear_kpa"] = bps * BRAKE_KPA_AT_FULL
        r["brake_front_kpa"] = bps * BRAKE_KPA_AT_FULL * front_share / max(1e-3, 1.0 - front_share)
        # suspension: element travel from the lap sim's heave and roll
        if self.has_suspension:
            fh, rh = extra["FrontHeaveCompression_mm"][i], extra["RearHeaveCompression_mm"][i]
            fr_deg, rr_deg = extra["FrontRollAngle_deg"][i], extra["RearRollAngle_deg"][i]
        else:
            fh = rh = 0.0008 * v * v
            fr_deg = rr_deg = 0.38 * g("Ay_g")             # lap sim roll gradient, deg/g
        r["front_heave_mm"], r["rear_heave_mm"] = fh, rh
        r["front_roll_mm"] = math.radians(fr_deg) * FRONT_TRACK_M / 2 * 1000 * MOTION_RATIO[0]
        r["rear_roll_mm"] = math.radians(rr_deg) * REAR_TRACK_M / 2 * 1000 * MOTION_RATIO[1]
        # engine (synthetic)
        load = tps / 100.0
        lam = 0.88 if load > 0.8 else (1.08 if load < 0.05 and rpm > 4000 else 0.97)
        r.update({
            "coolant_temp_c": coolant, "oil_temp_c": oil,
            "oil_pressure_kpa": 60.0 + 0.032 * rpm - 0.4 * (oil - 90.0),
            "fuel_pressure_kpa": 318.0 - 12.0 * load,
            "lambda": lam, "lambda_aim": 0.88 if load > 0.8 else 0.97,
            "battery_v": 13.8 - 0.3 * load, "map_kpa": 28.0 + 72.0 * load,
            "ign_timing_deg": 38.0 - 14.0 * load, "inj_duty_pct": 60.0 * load * min(1.0, rpm / 11000.0),
            "fuel_trim_pct": 0.0, "inlet_air_temp_c": AMBIENT_C + 4.0, "engine_state": 2.0,
            "ecu_warn_coolant_temp": 0.0, "ecu_warn_oil_temp": 0.0, "ecu_warn_oil_pressure": 0.0,
            "ecu_warn_fuel_pressure": 0.0, "ecu_warn_engine_speed": 0.0, "ecu_warn_knock": 0.0,
        })
        # tires (synthetic): temperature from tire usage x speed; pressure follows temperature (ideal gas)
        for c in CORNERS:
            t = tires[c]
            r[f"tire_temp_{c}"] = t
            r[f"tire_press_{c}"] = (TIRE_COLD_KPA + ATM_KPA) * (t + 273.15) / (TIRE_COLD_C + 273.15) - ATM_KPA
        # GPS (synthetic georeference of the lap sim's local x/y)
        x, y = g("TrackX_m"), g("TrackY_m")
        r["gps_lat"] = GPS_ORIGIN[0] + y / 111_320.0
        r["gps_lon"] = GPS_ORIGIN[1] + x / (111_320.0 * math.cos(math.radians(GPS_ORIGIN[0])))
        j = min(i + 1, len(self.t) - 1)
        k = max(i - 1, 0) if j == i else i
        r["gps_heading_deg"] = math.degrees(math.atan2(sim["TrackX_m"][j] - sim["TrackX_m"][k],
                                                       sim["TrackY_m"][j] - sim["TrackY_m"][k])) % 360
        r["gps_sats"] = 10.0
        return r

    def _provenance(self) -> dict[str, str]:
        matlab = {"speed_kmh", "gps_speed_kmh", "rpm", "gear", "throttle_pedal_pct", "steering_deg", "yaw_rate_dps",
                  "g_lat", "g_long", *(f"wheel_speed_{c}_kmh" for c in CORNERS)}
        if self.has_suspension:
            matlab |= {"front_heave_mm", "rear_heave_mm", "front_roll_mm", "rear_roll_mm"}
        keys = self.rows[0].keys()
        return {k: ("matlab" if k in matlab else "synthetic") for k in keys}

    # ------------------------------------------------------------ source API (same as MotecReplay)
    def position_at(self, t_s: float) -> float:
        i = max(0, min(bisect.bisect_right(self.t, t_s) - 1, len(self.t) - 1))
        return self.distance_m[i]

    def reference_lap(self) -> dict:
        """The lap-sim lap as the zone map's reference (DRS zones, kr27-01ZONE-dec)."""
        peak = max(r["brake_rear_kpa"] for r in self.rows) or 1.0
        return {"distance_m": self.distance_m, "time_s": self.t,
                "throttle": [r["throttle_pedal_pct"] / 100 for r in self.rows],
                "brake": [r["brake_rear_kpa"] / peak for r in self.rows], "lat_g": [r["g_lat"] for r in self.rows],
                "gps_lat": [r["gps_lat"] for r in self.rows], "gps_lon": [r["gps_lon"] for r in self.rows]}

    def sample(self, t_s: float) -> dict[str, tuple[float, int]]:
        i = bisect.bisect_right(self.t, t_s)
        i0, i1 = max(0, min(i - 1, len(self.t) - 1)), max(0, min(i, len(self.t) - 1))
        f = 0.0 if i0 == i1 or self.t[i1] == self.t[i0] else (t_s - self.t[i0]) / (self.t[i1] - self.t[i0])
        a, b = self.rows[i0], self.rows[i1]
        out = {}
        for c in CATALOG:
            if c.key not in a:
                continue
            if c.key in ("gear", "gps_heading_deg", "engine_state") or c.group == "ECU warnings":
                v = a[c.key]
            else:
                v = a[c.key] + f * (b[c.key] - a[c.key])
            out[c.key] = (v, OK)
        return out
