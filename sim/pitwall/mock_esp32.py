"""Mock ESP32: stands in for the car-side board until firmware exists.

Each 5 ms tick it does what the real ESP32 will do:
  1. read the latest MoTeC values (here: replayed from a real C125 export, or a
     synthetic lap when no car data is available)
  2. run the active aero supervisor (the same C core) and the synthetic actuator plant
  3. every 20 ms, pack due channels into one telemetry frame (50/10/2 Hz groups)

Frames carry FLAG_SIMULATED so the laptop never mistakes them for the car.
Steering and yaw rate are not measured on the car; they are ESTIMATED from
lateral g and speed so the supervisor has inputs, and are labeled `derived`.
"""
from __future__ import annotations

import bisect
import copy
import math
import random
from pathlib import Path

from active_aero_sim.core import CHANNELS as AERO_CHANNELS
from active_aero_sim.sim import Sim
from active_aero_sim.track import BRAKE_BAR_AT_MAX, build_lap
from active_aero_sim.zones import zones_for_source

from .channels import CATALOG, FAST, INVALID, MEDIUM, NO_SENSOR, NOT_RECEIVED, OK, STALE, Channel
from .motec import MotecLog
from .protocol import FLAG_SIMULATED, Frame, encode

G = 9.80665
# Vehicle constants for the steering/yaw ESTIMATES only (car_data/vehicle/steering, DRS workbench config).
WHEELBASE_M = 1.5748
STEERING_RATIO = 4.62          # steering wheel : road wheel, 2026-10-12 measurement
STEERING_LOCK_DEG = 130.0

TICK_MS = 5
FRAME_EVERY_TICKS = 4          # 50 Hz frames

INJECTIONS = {
    # link between ESP32 and laptop
    "link_down": "Link down (cable unplugged / out of Wi-Fi range)",
    "packet_loss": "Drop 20% of frames",
    "corrupt_bytes": "Corrupt 10% of frames (CRC errors)",
    # vehicle CAN
    "motec_can_silent": "MoTeC CAN bus silent",
    # engine (overlays on the replayed values)
    "low_oil_pressure": "Oil pressure drops to 40 kPa (6 psi)",
    "coolant_overheat": "Coolant overheats (+2 °C/s)",
    "lean_mixture": "Lean mixture (λ 1.18)",
    "low_fuel_pressure": "Fuel pressure drops to 150 kPa",
    # active aero
    "manual_inhibit": "Driver DRS inhibit switch",
    "actuator_power_cut": "Actuator power cut",
    "rear_jam": "Rear wing jammed",
    "position_lost": "GPS / track position lost (zones fall back to reactive)",
}

DRS_INPUT_KEYS = ("speed_kmh", "throttle_pedal_pct", "brake_rear_kpa", "g_lat", "steering_deg", "yaw_rate_dps")


def estimate_steering_yaw(speed_kmh: float, g_lat: float) -> tuple[float, float]:
    """(steering wheel deg, yaw rate deg/s) from a steady-state bicycle model. Estimates, not measurements."""
    v = speed_kmh / 3.6
    ay = g_lat * G
    yaw = math.degrees(ay / v) if v > 3.0 else 0.0
    if v > 5.0:
        road = ay * WHEELBASE_M / (v * v)
        sw = math.degrees(road) * STEERING_RATIO
        sw = max(-STEERING_LOCK_DEG, min(STEERING_LOCK_DEG, sw))
    else:
        sw = 0.0
    return sw, yaw


# ------------------------------------------------------------------ sources
class MotecReplay:
    """Replays a real MoTeC C125 export at 50 Hz (canonical units)."""

    is_real = True
    provenance = None  # per-channel provenance comes from the catalog (measured / dead / no sensor)

    def __init__(self, path: str | Path):
        names = sorted({c.motec for c in CATALOG if c.motec} | {"Distance"})
        self.log = MotecLog.load(path, names=names, every=10)  # 500 Hz -> 50 Hz
        t0 = self.log.time_s[0]
        self.t = [x - t0 for x in self.log.time_s]
        self.duration_s = self.t[-1]
        self.label = f"{Path(path).name} · {self.log.meta.get('Venue', '?')} {self.log.meta.get('Log Date', '')}"
        self.series = {c.key: self.log.canonical(c.key) for c in CATALOG if c.motec}
        # track position: the C125's Distance channel (from wheel speed), in its own units
        dist = self.log.data.get("Distance")
        k = {"ft": 0.3048, "m": 1.0, "km": 1000.0}.get(self.log.unit("Distance") if dist else "", None)
        self.distance_m = [v * k for v in dist] if dist and k else None

    def position_at(self, t_s: float) -> float | None:
        if not self.distance_m:
            return None
        i = max(0, min(bisect.bisect_right(self.t, t_s) - 1, len(self.t) - 1))
        return self.distance_m[i]

    def reference_lap(self) -> dict | None:
        """This lap as the zone map's reference (on the car: a practice lap or the course map)."""
        if not self.distance_m:
            return None
        brake = self.series.get("brake_rear_kpa") or [0.0] * len(self.t)
        peak = max((b for b in brake if b == b), default=0.0) or 1.0
        nz = lambda xs: [0.0 if x != x else x for x in xs]
        return {"distance_m": self.distance_m, "time_s": self.t,
                "throttle": [x / 100 for x in nz(self.series.get("throttle_pedal_pct") or [0.0] * len(self.t))],
                "brake": [x / peak for x in nz(brake)], "lat_g": nz(self.series.get("g_lat") or [0.0] * len(self.t)),
                "gps_lat": self.series.get("gps_lat"), "gps_lon": self.series.get("gps_lon")}

    def sample(self, t_s: float) -> dict[str, tuple[float, int]]:
        i = max(0, min(bisect.bisect_right(self.t, t_s) - 1, len(self.t) - 1))
        out: dict[str, tuple[float, int]] = {}
        for c in CATALOG:
            if c.source in ("esp32", "derived"):
                continue
            series = self.series.get(c.key)
            if c.source in ("no_sensor", "motec_dead") or series is None:
                out[c.key] = (math.nan, NO_SENSOR)
            else:
                v = series[i]
                out[c.key] = (v, INVALID if math.isnan(v) else OK)
        lam = out["lambda"]
        if lam[1] == OK and lam[0] <= 0.0:  # LTC heater warming up
            out["lambda"] = (math.nan, INVALID)
        return out


class SyntheticLap:
    """No car data available: the synthetic autocross lap plus made-up engine values."""

    is_real = False
    provenance = None
    label = "Synthetic lap (no MoTeC log found in car_data/) - ARBITRARY VALUES"
    ORIGIN = (28.6043, -81.1984)  # placeholder map origin

    def __init__(self) -> None:
        self.lap = build_lap()
        self.duration_s = self.lap.duration_s

    def position_at(self, t_s: float) -> float:
        return self.lap.s[self.lap.index_at(t_s)]

    def reference_lap(self) -> dict:
        lap = self.lap
        sig = [lap.signals_at(t) for t in lap.t]
        return {"distance_m": lap.s, "time_s": lap.t, "throttle": [x["throttle"] for x in sig],
                "brake": [x["brake"] / BRAKE_BAR_AT_MAX for x in sig], "lat_g": [x["lat_accel"] / G for x in sig],
                "gps_lat": [self.ORIGIN[0] + y / 111_320.0 for y in lap.y],
                "gps_lon": [self.ORIGIN[1] + x / (111_320.0 * math.cos(math.radians(self.ORIGIN[0]))) for x in lap.x]}

    def sample(self, t_s: float) -> dict[str, tuple[float, int]]:
        lap = self.lap
        s = lap.signals_at(t_s)
        i = lap.index_at(t_s)
        j = min(i + 1, len(lap.t) - 1)
        accel = (lap.v[j] - lap.v[i]) / max(lap.t[j] - lap.t[i], 1e-6)
        kmh = s["speed"] * 3.6
        gear = 1 + sum(kmh > b for b in (35, 55, 75, 95))
        lo = (0, 35, 55, 75, 95)[gear - 1]
        rpm = 4000 + 7000 * min(1.0, max(0.0, (kmh - lo) / 25.0))
        heading = math.degrees(math.atan2(lap.x[j] - lap.x[i], lap.y[j] - lap.y[i])) % 360
        vals = {
            "speed_kmh": kmh, "gps_speed_kmh": kmh, "wheel_speed_fl_kmh": kmh, "rpm": rpm, "gear": gear,
            "throttle_pedal_pct": s["throttle"] * 100, "throttle_pos_pct": s["throttle"] * 88,
            "brake_rear_kpa": s["brake"] * 100.0, "g_lat": s["lat_accel"] / G, "g_long": accel / G, "g_vert": 1.0,
            "front_heave_mm": 0.0, "front_roll_mm": 0.0, "rear_heave_mm": 0.0, "rear_roll_mm": 0.0,
            "coolant_temp_c": 82.0, "oil_pressure_kpa": 120 + rpm * 0.03, "fuel_pressure_kpa": 315.0,
            "lambda": 0.9 if s["throttle"] > 0.8 else 1.0, "lambda_aim": 0.9 if s["throttle"] > 0.8 else 1.0,
            "battery_v": 13.4, "map_kpa": 30 + 70 * s["throttle"], "ign_timing_deg": 30.0, "inj_duty_pct": 40 * s["throttle"],
            "fuel_trim_pct": 0.0, "engine_state": 2.0,
            "gps_lat": self.ORIGIN[0] + lap.y[i] / 111_320.0,
            "gps_lon": self.ORIGIN[1] + lap.x[i] / (111_320.0 * math.cos(math.radians(self.ORIGIN[0]))),
            "gps_heading_deg": heading, "gps_sats": 9.0,
            "ecu_warn_coolant_temp": 0.0, "ecu_warn_oil_temp": 0.0, "ecu_warn_oil_pressure": 0.0,
            "ecu_warn_fuel_pressure": 0.0, "ecu_warn_engine_speed": 0.0, "ecu_warn_knock": 0.0,
        }
        out = {}
        for c in CATALOG:
            if c.source in ("esp32", "derived"):
                continue
            out[c.key] = (vals[c.key], OK) if c.key in vals and c.source != "motec_dead" else (math.nan, NO_SENSOR)
        return out


def default_source(car_data: Path) -> MotecReplay | SyntheticLap:
    logs = sorted((car_data / "motec_logged" / "raw_exports").glob("*.csv"))
    return MotecReplay(logs[0]) if logs else SyntheticLap()


# ------------------------------------------------------------------ the board
class MockEsp32:
    def __init__(self, config: dict, source: MotecReplay | SyntheticLap, seed: int = 0):
        self.config = copy.deepcopy(config)  # own copy: threshold tuning never touches the DRS tab
        if getattr(source, "drs_config", None) and not self.config.get("_drs_from_source"):
            # workbench run: its own DRS triggers. Once only, so a reboot keeps later slider changes.
            self.config.update(source.drs_config, _drs_from_source=True)
        self.source = source
        self.rng = random.Random(seed)
        self.sim = Sim(self.config, tick_ms=TICK_MS, seed=seed)
        self.n_aero = self.sim.n_ch
        # DRS zones (kr27-01ZONE-dec): map from the source's own lap as the reference lap; position each tick
        ref = source.reference_lap() if hasattr(source, "reference_lap") else None
        self.reference = ref
        self.sim.zone_map = zones_for_source(ref, name="replay lap", source=source.label) if ref else None
        self.boot_id = self.rng.randrange(1, 0x10000)
        self.seq = 0
        self.ticks = 0
        self.replay_t = 0.0
        self.loops = 0
        self.injections = {k: False for k in INJECTIONS}
        self._coolant_offset = 0.0
        self._held: dict[str, tuple[float, int]] = {}
        self.last_values: dict[str, tuple[float, int]] = {}

    @property
    def t_ms(self) -> int:
        return self.ticks * TICK_MS

    def reboot(self) -> None:
        """Power-cycle the board: new boot id, sequence and supervisor restart."""
        self.__init__(self.config, self.source, seed=self.rng.randrange(1 << 30))

    def set_ld_entry_speed(self, kmh: float) -> bool:
        """Minimum speed for DRS to open. Exit speed follows, keeping the configured hysteresis gap."""
        cfg = copy.deepcopy(self.config)
        gap = cfg["ld_entry_speed_mps"] - cfg["ld_exit_speed_mps"]
        cfg["ld_entry_speed_mps"] = kmh / 3.6
        cfg["ld_exit_speed_mps"] = max(0.0, kmh / 3.6 - gap)
        if not self.sim.update_config(cfg):
            return False
        self.config = cfg
        return True

    def fault_reset(self) -> None:
        self.sim.fault_reset = True

    # ------------------------------------------------------------ one tick
    def tick(self) -> list[bytes]:
        """Advance 5 ms. Returns the encoded frames to transmit (0 or 1)."""
        self.ticks += 1
        self.replay_t += TICK_MS / 1000.0
        if self.replay_t >= self.source.duration_s:
            self.replay_t = 0.0
            self.loops += 1
        vals = self._read_vehicle()
        self._run_supervisor(vals)
        vals.update(self._drs_values())
        self.last_values = vals
        if self.ticks % FRAME_EVERY_TICKS:
            return []
        return self._transmit(vals)

    def _read_vehicle(self) -> dict[str, tuple[float, int]]:
        inj = self.injections
        vals = self.source.sample(self.replay_t)
        if inj["motec_can_silent"]:
            # no new CAN frames: hold the last values and mark every MoTeC channel stale
            held = self._held or vals
            vals = {k: (v, STALE if st == OK else st) for k, (v, st) in held.items()}
        else:
            self._held = vals
        vals = dict(vals)

        def scale(key, fn, warn_key=None):
            v, st = vals[key]
            if st == OK:
                vals[key] = (fn(v), OK)
                if warn_key:
                    vals[warn_key] = (1.0, OK)

        if inj["low_oil_pressure"]:
            scale("oil_pressure_kpa", lambda v: min(v, 40.0), "ecu_warn_oil_pressure")
        if inj["low_fuel_pressure"]:
            scale("fuel_pressure_kpa", lambda v: min(v, 150.0), "ecu_warn_fuel_pressure")
        if inj["lean_mixture"]:
            scale("lambda", lambda v: 1.18)
        self._coolant_offset = min(self._coolant_offset + 2.0 * TICK_MS / 1000, 45.0) if inj["coolant_overheat"] else 0.0
        if self._coolant_offset:
            scale("coolant_temp_c", lambda v: v + self._coolant_offset,
                  "ecu_warn_coolant_temp" if self._coolant_offset > 25 else None)

        speed, st_s = vals["speed_kmh"]
        glat, st_g = vals["g_lat"]
        if "steering_deg" in vals and "yaw_rate_dps" in vals:
            pass  # the source provides them (MATLAB lap sim): no estimate needed
        elif st_s == OK and st_g == OK:
            sw, yaw = estimate_steering_yaw(speed, glat)
            vals["steering_deg"], vals["yaw_rate_dps"] = (sw, OK), (yaw, OK)
        elif "steering_deg" in self.last_values:
            vals["steering_deg"] = (self.last_values["steering_deg"][0], STALE)
            vals["yaw_rate_dps"] = (self.last_values["yaw_rate_dps"][0], STALE)
        else:
            vals["steering_deg"] = vals["yaw_rate_dps"] = (math.nan, NOT_RECEIVED)
        return vals

    def _run_supervisor(self, vals: dict[str, tuple[float, int]]) -> None:
        sim, inj = self.sim, self.injections
        sim.can_silent = inj["motec_can_silent"]
        sim.manual_inhibit = inj["manual_inhibit"]
        sim.actuator_power = not inj["actuator_power_cut"]
        sim.plant("REAR_MAIN").jammed = inj["rear_jam"]
        sim.position_lost = inj["position_lost"]
        if sim.zone_map is not None:
            sim.position_m = self.source.position_at(self.replay_t)
        if not sim.can_silent:
            v = {k: vals[k][0] for k in DRS_INPUT_KEYS}
            sim.set_vehicle(speed=v["speed_kmh"] / 3.6, throttle=v["throttle_pedal_pct"] / 100.0,
                            brake=v["brake_rear_kpa"] / 100.0, steering=math.radians(v["steering_deg"]),
                            yaw_rate=math.radians(v["yaw_rate_dps"]), lat_accel=v["g_lat"] * G)
        sim.step()
        sim.trace.clear()

    def _drs_values(self) -> dict[str, tuple[float, int]]:
        o, sim = self.sim.out, self.sim
        out = {
            "drs_state": float(o.state), "drs_reason": float(o.reason), "drs_target": float(o.target),
            "drs_command_enabled": float(o.command_enabled), "drs_output_confirmed": float(o.output_confirmed),
            "drs_active_faults": float(o.active_faults), "drs_latched_faults": float(o.latched_faults),
            "drs_inhibit_flags": float(o.inhibit_flags), "drs_manual_inhibit": float(sim.manual_inhibit),
            "drs_actuator_power": float(sim.actuator_power), "drs_transition_count": float(o.transition_count),
            "drs_zone_status": float(o.zone_status), "drs_in_zone": float(bool(sim.inputs.zone.in_zone)),
            "drs_ld_via_zone": float(o.ld_via_zone),
        }
        pos = sim.position_m if sim.zone_map is not None and not sim.position_lost else None
        out_pos = (pos, OK) if pos is not None else (math.nan, INVALID)
        vals = {k: (v, OK) for k, v in out.items()}
        vals["drs_position_m"] = out_pos
        for i in range(self.n_aero):
            ch = AERO_CHANNELS[i]
            fb = sim.inputs.channel[i]
            cmd = o.channel_command_deg[i]
            vals[f"drs_{ch}_cmd_deg"] = (cmd, OK)
            vals[f"drs_{ch}_sensor_deg"] = (fb.measured_output_deg, OK) if fb.output_sensor_ok else (math.nan, INVALID)
            vals[f"drs_{ch}_pos_status"] = (float(o.channel_status[i]), OK)
            vals[f"drs_{ch}_ls_hdf"] = (float(fb.limit_hdf_pressed), OK)
            vals[f"drs_{ch}_ls_ld"] = (float(fb.limit_ld_pressed), OK)
            vals[f"drs_{ch}_ls_check"] = (float(o.ls_check[i]), OK)
            vals[f"drs_{ch}_ls_fault"] = (float(o.ls_fault_cause[i]), OK)
        return vals

    def _transmit(self, vals: dict[str, tuple[float, int]]) -> list[bytes]:
        n = self.ticks // FRAME_EVERY_TICKS
        entries = []
        for c in CATALOG:
            if c.key not in vals or not self._due(c, vals[c.key][1], n):
                continue
            v, st = vals[c.key]
            entries.append((c.id, st, v))
        frame = Frame(self.seq, self.boot_id, self.t_ms, entries, FLAG_SIMULATED)
        self.seq = (self.seq + 1) & 0xFFFF
        inj = self.injections
        if inj["link_down"] or (inj["packet_loss"] and self.rng.random() < 0.2):
            return []
        data = encode(frame)
        if inj["corrupt_bytes"] and self.rng.random() < 0.1:
            k = self.rng.randrange(len(data))
            data = data[:k] + bytes([data[k] ^ 0x5A]) + data[k + 1:]
        return [data]

    @staticmethod
    def _due(c: Channel, status: int, frame_n: int) -> bool:
        if status == NO_SENSOR:
            return frame_n % 25 == 0  # still announce it, at 2 Hz
        every = 1 if c.rate_hz >= FAST else (5 if c.rate_hz >= MEDIUM else 25)
        return frame_n % every == 0

    # ------------------------------------------------------------ for the UI
    def describe(self) -> dict:
        return {
            "source_label": self.source.label, "real_log": self.source.is_real,
            "replay_t": self.replay_t, "duration_s": self.source.duration_s, "loops": self.loops,
            "injections": dict(self.injections), "boot_id": self.boot_id,
            "provenance": self.source.provenance, "matlab_run": getattr(self.source, "run", None),
            "ld_entry_kmh": self.config["ld_entry_speed_mps"] * 3.6, "ld_exit_kmh": self.config["ld_exit_speed_mps"] * 3.6,
            "ld_entry_throttle_pct": self.config["ld_entry_throttle"] * 100,
            "ld_exit_throttle_pct": self.config["ld_exit_throttle"] * 100,
            # a workbench run's own DRS-open speed ("Reset" goes back to it), else None = the config's
            "ld_entry_kmh_run": (self.source.drs_config["ld_entry_speed_mps"] * 3.6
                                 if getattr(self.source, "drs_config", None) else None),
            "zones": self.zone_summary(),
        }

    def zone_summary(self) -> dict | None:
        """The replay's DRS zone map, with each zone's GPS polyline for the pit wall map."""
        zm = self.sim.zone_map
        if zm is None:
            return None
        ref = self.reference
        lat, lon, d = ref.get("gps_lat"), ref.get("gps_lon"), ref["distance_m"]
        zones = []
        for a, b in zm.zones:
            idx = [i for i, s in enumerate(d) if a <= s <= b]
            pts = [[round(lat[i], 7), round(lon[i], 7)] for i in idx[:: max(1, len(idx) // 40)]
                   if lat and lon and lat[i] == lat[i] and lon[i] == lon[i]]
            zones.append({"start_m": round(a, 1), "end_m": round(b, 1), "gps": pts})
        return {"rule": zm.meta.get("rule"), "min_len_s": zm.meta.get("min_len_s"), "max_lat_g": zm.meta.get("max_lat_g"),
                "zones": zones}

