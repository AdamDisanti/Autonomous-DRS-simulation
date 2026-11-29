"""Servo move feasibility: can a motor swing a wing through a given angle in a given profile?

Used by the dashboard's Actuator testing tab (POST /api/motion). Rigid-body rotation only:

  - direct drive, no gearbox, no aero load, friction or other resistance
  - motor rotor inertia ignored; the load inertia J is all there is
  - peak torque available at every speed up to max RPM
  - starts and ends at rest; constant acceleration, then optional cruise, then constant deceleration
  - no feedback control: this is the requested profile, not a controlled response

The requested accel/decel times are kept as given. Peak speed comes from the travel:
theta = w_peak * (t_acc + t_dec) / 2. If that is above max RPM, the move cruises at max RPM
for whatever travel is left. The required torque is then J * alpha for each phase; if it is
above peak torque the move is reported infeasible with the torque it would need. The profile
is never quietly changed to fit the motor.

Electrical estimate (optional, when the electrical inputs are given), DC-motor equivalent:

  - motor current I = tau / Kt; back-EMF = Kt * omega (Kt in N*m/A equals Ke in V*s/rad)
  - voltage the motor needs V = I * R_winding + Kt * omega (winding inductance ignored)
  - lossless driver: motor power P = V * I = (V_s - I_s * R_wiring) * I_s gives the supply current;
    the power series is at the supply (V_s * I_s), so it includes the wiring loss
  - no no-load current, driver losses or controller current limit; braking power (P < 0) is
    assumed to flow back into the supply, which a boost converter usually can't accept
If the motor needs more voltage than reaches it, or the wiring can't carry the power, the
move is electrically infeasible.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields

RPM_TO_RAD_S = 2 * math.pi / 60


@dataclass(frozen=True)
class MotionInputs:
    peak_torque_nm: float
    max_rpm: float
    inertia_kgm2: float
    accel_ms: float
    decel_ms: float
    travel_deg: float

    ZERO_OK = ()

    def errors(self) -> dict[str, str]:
        out = {}
        for f in fields(self):
            v = getattr(self, f.name)
            if not isinstance(v, (int, float)) or not math.isfinite(v):
                out[f.name] = "enter a number"
            elif v < 0 or (v == 0 and f.name not in self.ZERO_OK):
                out[f.name] = "must be 0 or more" if f.name in self.ZERO_OK else "must be greater than 0"
        return out


@dataclass(frozen=True)
class ElectricalInputs:
    supply_v: float       # actuator supply at its source (e.g. the boost converter output)
    wiring_ohm: float     # supply wiring out and back, plus connectors and fuse
    kt_nm_per_a: float    # motor torque constant
    winding_ohm: float    # motor winding resistance, terminal to terminal

    ZERO_OK = ("wiring_ohm",)
    errors = MotionInputs.errors


ELECTRICAL_KEYS = tuple(f.name for f in fields(ElectricalInputs))


def _parse(cls, raw: dict):
    vals = {}
    for f in fields(cls):
        try:
            vals[f.name] = float(raw.get(f.name))
        except (TypeError, ValueError):
            vals[f.name] = math.nan
    return cls(**vals)


def fastest_move_ms(inp: MotionInputs) -> float:
    """Shortest possible move at full torque both ways, capped at max RPM (for reference)."""
    alpha = inp.peak_torque_nm / inp.inertia_kgm2
    theta, w_max = math.radians(inp.travel_deg), inp.max_rpm * RPM_TO_RAD_S
    t_half = math.sqrt(theta / alpha)
    if alpha * t_half <= w_max:
        return 2 * t_half * 1000
    t_ramp = w_max / alpha
    return (2 * t_ramp + (theta - w_max * t_ramp) / w_max) * 1000


def solve(raw: dict, samples: int = 200) -> dict:
    """Profile, required torques, feasibility and plot series for one set of inputs.

    The electrical estimate is added when any electrical input is present in `raw`.
    """
    inp = _parse(MotionInputs, raw)
    elec = _parse(ElectricalInputs, raw) if any(k in raw for k in ELECTRICAL_KEYS) else None
    errors = {**inp.errors(), **(elec.errors() if elec else {})}
    if errors:
        return {"errors": errors}

    theta = math.radians(inp.travel_deg)
    t_a, t_d = inp.accel_ms / 1000, inp.decel_ms / 1000
    w_max = inp.max_rpm * RPM_TO_RAD_S

    w_needed = 2 * theta / (t_a + t_d)  # peak speed with no cruise
    if w_needed > w_max:
        w_peak = w_max
        t_c = (theta - w_max * (t_a + t_d) / 2) / w_max
    else:
        w_peak, t_c = w_needed, 0.0
    alpha_a, alpha_d = w_peak / t_a, w_peak / t_d
    tau_a, tau_d = inp.inertia_kgm2 * alpha_a, inp.inertia_kgm2 * alpha_d

    issues = []
    for name, tau, phase in (("Acceleration", tau_a, "acceleration"), ("Braking", tau_d, "deceleration")):
        if tau > inp.peak_torque_nm:
            issues.append(f"{name} needs {tau:.3g} N·m but the motor peaks at {inp.peak_torque_nm:.3g} N·m "
                          f"({tau / inp.peak_torque_nm:.0%}). Lengthen the {phase} time, cut the inertia, "
                          f"or use a stronger motor.")
    t_total = t_a + t_c + t_d
    series = _series(t_a, t_c, t_d, w_peak, alpha_a, alpha_d, tau_a, tau_d, samples)
    electrical = _electrical(elec, inp, series) if elec else None
    elec_ok = electrical is None or not electrical["issues"]

    return {
        "inputs": {f.name: getattr(inp, f.name) for f in fields(inp)},
        "feasible": not issues and elec_ok,
        "mechanical_feasible": not issues,
        "electrical_feasible": elec_ok,
        "issues": issues,
        "electrical": electrical,
        "cruise_added": t_c > 0,
        "needed_rpm_without_cruise": w_needed / RPM_TO_RAD_S,
        "peak_rpm": w_peak / RPM_TO_RAD_S,
        "accel_rad_s2": alpha_a,
        "decel_rad_s2": alpha_d,
        "accel_torque_nm": tau_a,
        "brake_torque_nm": tau_d,
        "accel_torque_pct": 100 * tau_a / inp.peak_torque_nm,
        "brake_torque_pct": 100 * tau_d / inp.peak_torque_nm,
        "phases_ms": {"accel": t_a * 1000, "cruise": t_c * 1000, "decel": t_d * 1000},
        "total_ms": t_total * 1000,
        "fastest_possible_ms": fastest_move_ms(inp),
        "series": series,
    }


def _integrate(t_ms: list[float], y: list[float]) -> float:
    """Trapezoid integral over time in seconds (exact for the piecewise-linear series here)."""
    return sum((t_ms[i + 1] - t_ms[i]) / 1000 * (y[i] + y[i + 1]) / 2 for i in range(len(t_ms) - 1))


def _electrical(e: ElectricalInputs, inp: MotionInputs, s: dict) -> dict:
    """Adds current/voltage/power series to `s` and returns the electrical summary."""
    vs, rw, kt, rm = e.supply_v, e.wiring_ohm, e.kt_nm_per_a, e.winding_ohm
    cols = {k: [] for k in ("motor_current_a", "supply_current_a", "wiring_drop_v", "motor_voltage_v",
                            "actuator_voltage_v", "power_w")}
    short_voltage = short_power = None
    for t, tau, rpm in zip(s["t_ms"], s["torque_nm"], s["rpm"]):
        i_m = tau / kt
        v_m = i_m * rm + kt * rpm * RPM_TO_RAD_S
        p = v_m * i_m
        if rw == 0:
            i_s = p / vs
        else:
            disc = vs * vs - 4 * rw * p
            if disc < 0:  # more power than the wiring can pass: cap at its maximum-power point
                short_power = short_power or (t, p)
                disc = 0.0
            i_s = (vs - math.sqrt(disc)) / (2 * rw)
        v_act = vs - i_s * rw
        if abs(v_m) > v_act + 1e-9 and short_voltage is None:
            short_voltage = (t, abs(v_m), v_act)
        for k, v in zip(cols, (i_m, i_s, i_s * rw, v_m, v_act, vs * i_s)):  # power at the supply, wiring loss included
            cols[k].append(v)
    s.update(cols)

    t_ms, dur = s["t_ms"], (s["t_ms"][-1] - s["t_ms"][0]) / 1000
    rms = lambda ys: math.sqrt(_integrate(t_ms, [y * y for y in ys]) / dur)  # noqa: E731
    issues = []
    if short_voltage:
        t, need, have = short_voltage
        issues.append(f"At {t:.1f} ms the motor needs {need:.3g} V but only {have:.3g} V reaches it, so it can't "
                      f"make the requested torque at that speed. Raise the supply voltage, cut the winding or wiring "
                      f"resistance, or slow the move.")
    if short_power:
        t, p = short_power
        issues.append(f"At {t:.1f} ms the motor draws {p:.3g} W, more than {vs * vs / (4 * rw):.3g} W, the most the "
                      f"wiring can deliver from {vs:.3g} V. Use heavier wiring or a higher supply voltage.")
    no_load_rpm = vs / kt / RPM_TO_RAD_S
    return {
        "inputs": {f.name: getattr(e, f.name) for f in fields(e)},
        "issues": issues,
        "current_at_peak_torque_a": inp.peak_torque_nm / kt,
        "peak_motor_current_a": max(abs(i) for i in cols["motor_current_a"]),
        "rms_motor_current_a": rms(cols["motor_current_a"]),
        "peak_supply_current_a": max(cols["supply_current_a"]),
        "rms_supply_current_a": rms(cols["supply_current_a"]),
        "peak_motor_voltage_v": max(abs(v) for v in cols["motor_voltage_v"]),
        "peak_wiring_drop_v": max(cols["wiring_drop_v"]),
        "min_actuator_voltage_v": min(cols["actuator_voltage_v"]),
        "max_actuator_voltage_v": max(cols["actuator_voltage_v"]),
        "min_headroom_v": min(va - abs(vm) for va, vm in zip(cols["actuator_voltage_v"], cols["motor_voltage_v"])),
        "back_emf_at_max_rpm_v": kt * inp.max_rpm * RPM_TO_RAD_S,
        "no_load_rpm": no_load_rpm,
        "peak_power_w": max(cols["power_w"]),
        "energy_drawn_j": _integrate(t_ms, [max(p, 0.0) for p in cols["power_w"]]),
        "energy_returned_j": 0.0 - _integrate(t_ms, [min(p, 0.0) for p in cols["power_w"]]),  # no "-0"
        "winding_heat_j": _integrate(t_ms, [i * i * rm for i in cols["motor_current_a"]]),
        "wiring_heat_j": _integrate(t_ms, [i * i * rw for i in cols["supply_current_a"]]),
    }


def _state(t: float, t_a: float, t_c: float, t_d: float, w_peak: float, alpha_a: float, alpha_d: float):
    """(angle rad, speed rad/s) at time t: theta = integral of omega."""
    if t <= t_a:
        return 0.5 * alpha_a * t * t, alpha_a * t
    th_a = 0.5 * w_peak * t_a
    if t <= t_a + t_c:
        return th_a + w_peak * (t - t_a), w_peak
    u = min(t - t_a - t_c, t_d)
    return th_a + w_peak * t_c + w_peak * u - 0.5 * alpha_d * u * u, w_peak - alpha_d * u


def _series(t_a, t_c, t_d, w_peak, alpha_a, alpha_d, tau_a, tau_d, samples) -> dict:
    t_end = t_a + t_c + t_d
    bounds = [0.0, t_a, t_a + t_c, t_end]
    ts = sorted(set([t_end * i / samples for i in range(samples + 1)] + bounds))
    out = {"t_ms": [], "pos_deg": [], "rpm": [], "torque_nm": []}

    def add(t, torque):
        th, w = _state(t, t_a, t_c, t_d, w_peak, alpha_a, alpha_d)
        out["t_ms"].append(t * 1000)
        out["pos_deg"].append(math.degrees(th))
        out["rpm"].append(w / RPM_TO_RAD_S)
        out["torque_nm"].append(torque)

    def torque_at(t):
        return tau_a if t < t_a else 0.0 if t < t_a + t_c else -tau_d

    for t in ts:
        if t in bounds:  # torque steps here: emit both sides so the plot shows a vertical edge
            add(t, 0.0 if t == 0 else torque_at(t - 1e-12))
        add(t, 0.0 if t >= t_end else torque_at(t))
    return out
