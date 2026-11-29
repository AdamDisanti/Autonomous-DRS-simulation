"""Actuator testing tab: servo move feasibility (motion_profile.solve) and POST /api/motion."""
import json
import math
import sys
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from active_aero_sim.motion_profile import RPM_TO_RAD_S, fastest_move_ms, solve, MotionInputs

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "dashboard"))
import server  # noqa: E402

BASE = dict(peak_torque_nm=3.0, max_rpm=1000.0, inertia_kgm2=0.01, accel_ms=60.0, decel_ms=60.0, travel_deg=40.0)


def run(**kw):
    return solve({**BASE, **kw})


def integrate(r):
    """Trapezoid-integrate the returned speed series: theta = integral of omega."""
    s = r["series"]
    th = sum((s["t_ms"][i + 1] - s["t_ms"][i]) / 1000 * (s["rpm"][i + 1] + s["rpm"][i]) / 2 * RPM_TO_RAD_S
             for i in range(len(s["t_ms"]) - 1))
    return math.degrees(th)


def test_triangular_profile_hand_calculation():
    r = run()
    theta = math.radians(40)
    w = 2 * theta / 0.120  # theta = w_peak * (t_a + t_d) / 2
    assert not r["cruise_added"] and r["phases_ms"]["cruise"] == 0
    assert r["peak_rpm"] == pytest.approx(w / RPM_TO_RAD_S)
    assert r["accel_rad_s2"] == pytest.approx(w / 0.060)
    assert r["accel_torque_nm"] == pytest.approx(0.01 * w / 0.060)  # tau = J * alpha
    assert r["total_ms"] == pytest.approx(120)
    assert r["feasible"]


def test_asymmetric_times_give_different_torques():
    r = run(accel_ms=40, decel_ms=80)
    assert r["accel_torque_nm"] == pytest.approx(2 * r["brake_torque_nm"])
    assert r["total_ms"] == pytest.approx(120)


def test_speed_limit_adds_a_cruise_at_max_rpm():
    r = run(max_rpm=100)  # the triangle would need 111 RPM
    assert r["cruise_added"] and r["needed_rpm_without_cruise"] == pytest.approx(111.111, rel=1e-4)
    assert r["peak_rpm"] == pytest.approx(100)
    assert max(r["series"]["rpm"]) == pytest.approx(100)
    # accel/decel times stay as requested; the cruise covers the rest of the travel
    w = 100 * RPM_TO_RAD_S
    assert r["phases_ms"]["accel"] == 60 and r["phases_ms"]["decel"] == 60
    assert r["phases_ms"]["cruise"] == pytest.approx((math.radians(40) - w * 0.060) / w * 1000)


@pytest.mark.parametrize("kw", [{}, {"max_rpm": 100}, {"accel_ms": 10, "decel_ms": 90}])
def test_series_starts_and_ends_at_rest_and_covers_the_travel(kw):
    r = run(**kw)
    s = r["series"]
    assert s["rpm"][0] == 0 and s["rpm"][-1] == pytest.approx(0, abs=1e-9)
    assert s["pos_deg"][0] == 0 and s["pos_deg"][-1] == pytest.approx(40)
    assert integrate(r) == pytest.approx(40, rel=1e-3)
    assert s["torque_nm"][0] == 0 and s["torque_nm"][-1] == 0
    assert max(s["torque_nm"]) == pytest.approx(r["accel_torque_nm"])
    assert min(s["torque_nm"]) == pytest.approx(-r["brake_torque_nm"])


def test_too_little_torque_is_flagged_not_fixed():
    r = run(peak_torque_nm=1.0)
    assert not r["feasible"]
    assert r["accel_torque_nm"] > 1.0 and r["accel_torque_pct"] > 100
    assert any("Acceleration" in i for i in r["issues"]) and any("Braking" in i for i in r["issues"])
    assert r["total_ms"] == pytest.approx(120)  # the requested profile is kept


def test_fastest_move_is_never_slower_than_a_feasible_request():
    for kw in ({}, {"max_rpm": 100}, {"inertia_kgm2": 0.002}):
        r = run(**kw)
        assert r["fastest_possible_ms"] <= r["total_ms"] + 1e-9
    # full torque, no speed cap: t = 2 * sqrt(theta / alpha)
    inp = MotionInputs(**{**BASE, "max_rpm": 1e9})
    assert fastest_move_ms(inp) == pytest.approx(2000 * math.sqrt(math.radians(40) / 300))


@pytest.mark.parametrize("field,value", [("inertia_kgm2", 0), ("accel_ms", -5), ("travel_deg", None), ("max_rpm", "abc")])
def test_bad_inputs_are_reported_per_field(field, value):
    r = run(**{field: value})
    assert set(r) == {"errors"} and field in r["errors"]


ELEC = dict(supply_v=24.0, wiring_ohm=0.05, kt_nm_per_a=0.25, winding_ohm=0.5)


def test_mechanical_only_request_has_no_electrical_block():
    assert run()["electrical"] is None


def test_electrical_hand_calculation():
    r = run(**ELEC)
    e, s = r["electrical"], r["series"]
    i_a = r["accel_torque_nm"] / 0.25
    assert s["motor_current_a"][1] == pytest.approx(i_a)          # just after start: I = tau / Kt
    assert s["motor_voltage_v"][1] == pytest.approx(i_a * 0.5)    # at rest: only I*R
    k = s["t_ms"].index(60.0)                                      # end of acceleration, before the torque step
    w = s["rpm"][k] * RPM_TO_RAD_S
    assert s["motor_voltage_v"][k] == pytest.approx(i_a * 0.5 + 0.25 * w)  # plus back-EMF
    p = s["motor_voltage_v"][k] * i_a
    i_s = s["supply_current_a"][k]
    assert (24 - i_s * 0.05) * i_s == pytest.approx(p)             # supply delivers the motor's power
    assert e["peak_wiring_drop_v"] == pytest.approx(max(s["supply_current_a"]) * 0.05)
    assert e["current_at_peak_torque_a"] == pytest.approx(12)
    assert r["feasible"] and not e["issues"]


@pytest.mark.parametrize("kw", [{}, {"winding_ohm": 0.01}, {"wiring_ohm": 0.5, "max_rpm": 100}])
def test_energy_balances(kw):
    # Start and end at rest: everything drawn from the supply, net of what braking returns, ends up as heat.
    r = run(**{**ELEC, **kw})
    assert r["feasible"]
    e = r["electrical"]
    assert e["energy_drawn_j"] - e["energy_returned_j"] == pytest.approx(e["winding_heat_j"] + e["wiring_heat_j"], rel=2e-3)


def test_braking_returns_energy_and_lifts_the_supply():
    e = run(**{**ELEC, "winding_ohm": 0.01})["electrical"]
    assert e["energy_returned_j"] > 0 and e["max_actuator_voltage_v"] > 24


def test_not_enough_voltage_is_flagged():
    r = run(**{**ELEC, "supply_v": 4.0})
    assert r["mechanical_feasible"] and not r["electrical_feasible"] and not r["feasible"]
    assert "needs" in r["electrical"]["issues"][0] and r["electrical"]["min_headroom_v"] < 0


def test_wiring_that_cant_carry_the_power_is_flagged():
    r = run(**{**ELEC, "supply_v": 12.0, "wiring_ohm": 2.0})
    assert any("wiring can deliver" in i for i in r["electrical"]["issues"])


def test_zero_wiring_resistance_is_allowed_but_zero_kt_is_not():
    assert run(**{**ELEC, "wiring_ohm": 0})["electrical"]["peak_wiring_drop_v"] == 0
    assert set(run(**{**ELEC, "kt_nm_per_a": 0})["errors"]) == {"kt_nm_per_a"}


def test_endpoint_answers_with_the_result():
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(live=None, pit=None, tiles=None))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{httpd.server_address[1]}"
    try:
        req = urllib.request.Request(url + "/api/motion", data=json.dumps(BASE).encode(),
                                     headers={"Content-Type": "application/json"})
        r = json.load(urllib.request.urlopen(req))
        assert r["feasible"] and r["total_ms"] == pytest.approx(120)
        assert b"function showMotor" in urllib.request.urlopen(url + "/static/motor.js").read()
    finally:
        httpd.shutdown()
