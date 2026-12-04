"""Telemetry channel catalog shared by the ESP32 (mock or real) and the laptop.

Channel ids are part of the wire format: never renumber or reuse an id, only add.

`source` says where a value comes from on the CURRENT car, verified against the
2026-07-13 Lot D C125 export (car_data/motec_logged/channel_inventory.csv):
  motec       - logged on the car and carrying real data
  motec_dead  - configured on the dash but no real data (constant / placeholder value)
  motec_suspect - carries data but the decode looks wrong; show it, never alarm on it
  no_sensor   - requested channel with no sensor on the car yet
  derived     - computed from other channels (an estimate, NOT a measurement)
  esp32       - produced by the active aero supervisor on the ESP32
Canonical units: km/h, degC, kPa, rpm, %, g, deg, deg/s, V, mm, lambda.
"""
from __future__ import annotations

from dataclasses import dataclass

# per-channel status byte carried in every frame entry
OK, NOT_RECEIVED, STALE, INVALID, NO_SENSOR = range(5)
STATUS_NAMES = ("OK", "NOT_RECEIVED", "STALE", "INVALID", "NO_SENSOR")

FAST, MEDIUM, SLOW = 50, 10, 2  # Hz


@dataclass(frozen=True)
class Channel:
    id: int
    key: str
    label: str
    group: str
    unit: str
    rate_hz: int
    source: str
    motec: str | None = None   # exact MoTeC channel name
    lo: float | None = None    # display range for bars/gauges
    hi: float | None = None
    decimals: int = 1
    note: str = ""


def _corner_channels(base: int, key: str, label: str, unit: str, lo: float, hi: float) -> list[Channel]:
    return [Channel(base + i, f"{key}_{c}", f"{label} {c.upper()}", "Tires", unit, SLOW, "no_sensor", None, lo, hi,
                    note="No tire sensor on the car yet")
            for i, c in enumerate(("fl", "fr", "rl", "rr"))]


DRS_CHANNEL_BASE = 112  # 8 ids per aero channel: FL, FR, REAR_MAIN, REAR_AUX
DRS_PER_CHANNEL = ("cmd_deg", "sensor_deg", "pos_status", "ls_hdf", "ls_ld", "ls_check", "ls_fault")

CATALOG: tuple[Channel, ...] = (
    # ---- driver / vehicle
    Channel(1, "speed_kmh", "Vehicle speed", "Driver", "km/h", FAST, "motec", "Wheel Speed FL", 0, 140, 0,
            "Front-left wheel speed (non-driven). The only working wheel-speed sensor."),
    Channel(2, "gps_speed_kmh", "GPS speed", "Driver", "km/h", MEDIUM, "motec", "GPS Speed", 0, 140, 0,
            "About 0.5 s behind real time (team estimate)."),
    Channel(3, "rpm", "Engine speed", "Driver", "rpm", FAST, "motec", "Engine Speed", 0, 14000, 0),
    Channel(4, "gear", "Gear", "Driver", "", MEDIUM, "motec", "Gear", -2, 6, 0,
            "Raw code. Negative codes appear in logs and are undocumented."),
    Channel(5, "throttle_pedal_pct", "Throttle pedal", "Driver", "%", FAST, "motec", "Throttle Pedal", 0, 100, 0),
    Channel(6, "throttle_pos_pct", "Throttle plate", "Driver", "%", FAST, "motec", "Throttle Position", 0, 100, 0),
    Channel(7, "brake_front_kpa", "Brake pressure front", "Driver", "kPa", FAST, "no_sensor", None, 0, 4000, 0,
            "Only rear brake pressure is measured."),
    Channel(8, "brake_rear_kpa", "Brake pressure rear", "Driver", "kPa", FAST, "motec", "Brake Pres Rear", 0, 4000, 0),
    Channel(9, "steering_deg", "Steering wheel angle", "Driver", "deg", FAST, "derived", None, -130, 130, 0,
            "No steering sensor. Estimated from lateral g and speed (bicycle model) so the DRS logic can run."),
    # ---- chassis
    Channel(10, "g_lat", "Lateral g", "Chassis", "g", FAST, "motec", "G Force Lat", -2.5, 2.5, 2),
    Channel(11, "g_long", "Longitudinal g", "Chassis", "g", FAST, "motec", "G Force Long", -2.5, 2.5, 2),
    Channel(12, "g_vert", "Vertical g", "Chassis", "g", FAST, "motec", "G Force Vert", 0, 3, 2),
    Channel(13, "yaw_rate_dps", "Yaw rate", "Chassis", "deg/s", FAST, "derived", None, -90, 90, 0,
            "No gyro. Estimated as lateral acceleration / speed."),
    Channel(14, "wheel_speed_fl_kmh", "Wheel speed FL", "Tires", "km/h", FAST, "motec", "Wheel Speed FL", 0, 140, 0),
    Channel(15, "wheel_speed_fr_kmh", "Wheel speed FR", "Tires", "km/h", FAST, "motec_dead", "Wheel Speed FR", 0, 140, 0,
            "Configured on the dash, but reads a constant 0."),
    Channel(16, "wheel_speed_rl_kmh", "Wheel speed RL", "Tires", "km/h", FAST, "motec_dead", "Wheel Speed RL", 0, 140, 0,
            "Configured on the dash, but reads a constant -0.1."),
    Channel(17, "wheel_speed_rr_kmh", "Wheel speed RR", "Tires", "km/h", FAST, "motec_dead", "Wheel Speed RR", 0, 140, 0,
            "Configured on the dash, but reads a constant -0.1."),
    Channel(18, "front_heave_mm", "Front heave", "Chassis", "mm", FAST, "motec", "Front Heave", -30, 30, 0,
            "Spring/damper element travel, not wheel travel."),
    Channel(19, "front_roll_mm", "Front roll", "Chassis", "mm", FAST, "motec", "Front Roll", -30, 30, 0),
    Channel(20, "rear_heave_mm", "Rear heave", "Chassis", "mm", FAST, "motec", "Rear Heave", -30, 30, 0,
            "Logged sign is inverted relative to front heave (per the Apex Delta review)."),
    Channel(21, "rear_roll_mm", "Rear roll", "Chassis", "mm", FAST, "motec", "Rear Roll", -30, 30, 0),
    # ---- engine
    Channel(30, "coolant_temp_c", "Coolant temp", "Engine", "degC", MEDIUM, "motec", "Coolant Temperature", 40, 120, 0),
    Channel(31, "oil_temp_c", "Oil temp", "Engine", "degC", MEDIUM, "motec_dead", "Engine Oil Temperature", 40, 150, 0,
            "Reads a constant 32 degF (0 degC): sensor not connected or not received."),
    Channel(32, "oil_pressure_kpa", "Oil pressure", "Engine", "kPa", FAST, "motec", "Engine Oil Pressure", 0, 700, 0),
    Channel(33, "fuel_pressure_kpa", "Fuel pressure", "Engine", "kPa", FAST, "motec", "Fuel Pressure Sensor", 0, 500, 0),
    Channel(34, "lambda", "Lambda", "Engine", "λ", FAST, "motec", "La LTC 1", 0.7, 1.3, 3,
            "Reads 0 while the LTC sensor heater is warming up (sent as INVALID)."),
    Channel(35, "lambda_aim", "Lambda aim", "Engine", "λ", MEDIUM, "motec", "Fuel Mixture Aim", 0.7, 1.3, 3),
    Channel(36, "battery_v", "Battery (ECU)", "Engine", "V", MEDIUM, "motec", "Bat Volts ECU", 9, 16, 2),
    Channel(37, "map_kpa", "Manifold pressure", "Engine", "kPa", FAST, "motec", "Inlet Manifold Pressure", 0, 150, 0),
    Channel(38, "ign_timing_deg", "Ignition timing", "Engine", "deg", MEDIUM, "motec", "Ignition Timing", -40, 50, 1),
    Channel(39, "inj_duty_pct", "Injector duty", "Engine", "%", MEDIUM, "motec", "Fuel Inj Primary Duty Cycle", 0, 100, 0),
    Channel(40, "fuel_trim_pct", "Closed-loop fuel trim", "Engine", "%", MEDIUM, "motec", "Fuel Closed Loop Ctrl B1 Trim",
            -25, 25, 1),
    Channel(41, "inlet_air_temp_c", "Inlet air temp", "Engine", "degC", SLOW, "motec_dead", "Inlet Air Temperature", -10, 80, 0,
            "Reads -56 to -73 degC: not a real measurement."),
    Channel(42, "engine_state", "Engine state", "Engine", "", SLOW, "motec", "Engine State", 0, 5, 0,
            "M1 enumeration; meaning of each code TBD from the M1 package."),
    # ---- tires (none fitted)
    *_corner_channels(50, "tire_temp", "Tire temp", "degC", 20, 120),
    *_corner_channels(54, "tire_press", "Tire pressure", "kPa", 50, 120),
    # ---- GPS
    Channel(60, "gps_lat", "GPS latitude", "GPS", "deg", MEDIUM, "motec", "GPS Latitude", None, None, 6,
            "Sent as float32: about 0.2 m resolution."),
    Channel(61, "gps_lon", "GPS longitude", "GPS", "deg", MEDIUM, "motec", "GPS Longitude", None, None, 6,
            "Sent as float32: about 0.8 m resolution."),
    Channel(62, "gps_heading_deg", "GPS heading", "GPS", "deg", MEDIUM, "motec", "GPS Heading", 0, 360, 0),
    Channel(63, "gps_sats", "GPS satellites", "GPS", "", SLOW, "motec", "GPS Sats Used", 0, 20, 0),
    # ---- ECU warning flags (decode suspect in the 2026-07-13 log)
    Channel(70, "ecu_warn_coolant_temp", "ECU warning: coolant temp", "ECU warnings", "", SLOW, "motec",
            "Coolant Temperature Warning", 0, 1, 0),
    Channel(71, "ecu_warn_oil_temp", "ECU warning: oil temp", "ECU warnings", "", SLOW, "motec",
            "Engine Oil Temp Warning", 0, 1, 0),
    Channel(72, "ecu_warn_oil_pressure", "ECU warning: oil pressure", "ECU warnings", "", SLOW, "motec_suspect",
            "Engine Oil Pressure Warning", 0, 1, 0,
            "Identical to the fuel pressure warning and on for most of the lap at normal pressure. Decode suspect."),
    Channel(73, "ecu_warn_fuel_pressure", "ECU warning: fuel pressure", "ECU warnings", "", SLOW, "motec_suspect",
            "Fuel Pressure Warning", 0, 1, 0, "See the oil pressure warning note."),
    Channel(74, "ecu_warn_engine_speed", "ECU warning: engine speed", "ECU warnings", "", SLOW, "motec",
            "Engine Speed Warning", 0, 1, 0),
    Channel(75, "ecu_warn_knock", "ECU warning: knock", "ECU warnings", "", SLOW, "motec", "Knock Warning", 0, 1, 0),
    # ---- active aero supervisor (ESP32)
    Channel(100, "drs_state", "DRS state", "DRS", "", FAST, "esp32", decimals=0),
    Channel(101, "drs_reason", "DRS reason", "DRS", "", FAST, "esp32", decimals=0),
    Channel(102, "drs_target", "DRS target", "DRS", "", FAST, "esp32", decimals=0),
    Channel(103, "drs_command_enabled", "Actuator output enabled", "DRS", "", FAST, "esp32", decimals=0),
    Channel(104, "drs_output_confirmed", "All wings confirmed", "DRS", "", FAST, "esp32", decimals=0),
    Channel(105, "drs_active_faults", "Active faults", "DRS", "", FAST, "esp32", decimals=0),
    Channel(106, "drs_latched_faults", "Latched faults", "DRS", "", FAST, "esp32", decimals=0),
    Channel(107, "drs_inhibit_flags", "Inhibit flags", "DRS", "", FAST, "esp32", decimals=0),
    Channel(108, "drs_manual_inhibit", "Driver inhibit switch", "DRS", "", FAST, "esp32", decimals=0),
    Channel(109, "drs_actuator_power", "Actuator power", "DRS", "", FAST, "esp32", decimals=0),
    Channel(110, "drs_transition_count", "State transitions", "DRS", "", MEDIUM, "esp32", decimals=0),
    # DRS zones (kr27-01ZONE-dec); ids outside the per-channel block 112..143
    Channel(111, "drs_zone_status", "DRS zone mode", "DRS", "", FAST, "esp32", decimals=0,
            note="0 disabled · 1 active (zones) · 2 fallback, no position · 3 fallback, position stale"),
    Channel(144, "drs_in_zone", "Inside a DRS zone", "DRS", "", FAST, "esp32", decimals=0),
    Channel(145, "drs_ld_via_zone", "DRS opened in a zone", "DRS", "", FAST, "esp32", decimals=0),
    Channel(146, "drs_position_m", "Track position", "DRS", "m", MEDIUM, "esp32", decimals=1,
            note="Distance along the lap from the position estimate (replay: C125 Distance / lap-sim distance)."),
    *(Channel(DRS_CHANNEL_BASE + 8 * c + j, f"drs_{ch}_{f}", f"{ch} {f}", "DRS", "deg" if f.endswith("deg") else "",
              FAST, "esp32", decimals=1 if f.endswith("deg") else 0)
      for c, ch in enumerate(("FRONT_LEFT", "FRONT_RIGHT", "REAR_MAIN", "REAR_AUX"))
      for j, f in enumerate(DRS_PER_CHANNEL)),
)

BY_ID = {c.id: c for c in CATALOG}
BY_KEY = {c.key: c for c in CATALOG}
assert len(BY_ID) == len(CATALOG) and len(BY_KEY) == len(CATALOG), "duplicate channel id/key"
assert all(0 < c.id < 256 for c in CATALOG)


def drs_channel_id(aero_channel: int, field: str) -> int:
    return DRS_CHANNEL_BASE + 8 * aero_channel + DRS_PER_CHANNEL.index(field)


# MoTeC unit -> (canonical unit, converter)
UNIT_CONVERSIONS = {
    "mph": ("km/h", lambda v: v * 1.609344),
    "km/h": ("km/h", lambda v: v),
    "F": ("degC", lambda v: (v - 32.0) / 1.8),
    "C": ("degC", lambda v: v),
    "psi": ("kPa", lambda v: v * 6.894757),
    "kPa": ("kPa", lambda v: v),
    "ft": ("m", lambda v: v * 0.3048),
    "G": ("g", lambda v: v),
    "LA": ("λ", lambda v: v),
}
