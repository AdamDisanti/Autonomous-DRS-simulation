"""Pit wall lap-time sim (lapsim.py), its MATLAB config mapping, and the /api/lapsim endpoints.

Uses hand-made and the invented synthetic tracks only: the real tracks live in gitignored car_data/.
"""
import json
import math
import sys
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from active_aero_sim import lapsim as L
from active_aero_sim.lapsim_matlab import build_config

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "dashboard"))
import server  # noqa: E402


def track(kappa, length=400.0, closed=False):
    n = int(length) + 1
    return L.Track("t", "test", [float(i) for i in range(n)], [kappa] * n, closed, "test")


EASY = L.Triggers(speed_kmh=40, throttle_pct=30, brake_pct=3, steer_deg=5)


def test_circle_speed_matches_hand_calculation():
    # No aero, no load change: the axle limit is plain mu*g, so v = sqrt(mu*g/kappa).
    veh = L.Vehicle(load_sens=0.0)
    flat = L.AeroMode(cl=0.0, cd=0.0, front_pct=50, area_m2=1.0)
    m = L._Model(veh, flat, flat)
    assert m.v_limit(0.05, m.aero(0.0)) == pytest.approx(math.sqrt(veh.mu_lat * L.G / 0.05), rel=1e-6)


def test_identical_modes_give_exactly_zero_gain():
    r = L.simulate(L.available_tracks()["synthetic"], ld=L.DEFAULT_HD, triggers=EASY)
    assert r["drs_gain_s"] == pytest.approx(0.0, abs=1e-9)


def test_low_drag_on_a_straight_is_faster_and_opens_once():
    r = L.simulate(track(0.0), triggers=EASY)
    assert r["drs_gain_s"] > 0.02
    assert r["ld_openings"] == 1 and r["converged"]


def test_unreachable_speed_trigger_keeps_drs_shut():
    r = L.simulate(track(0.0), triggers=L.Triggers(speed_kmh=199, throttle_pct=30, brake_pct=3, steer_deg=5))
    assert r["ld_openings"] == 0 and r["lap_time_s"] == pytest.approx(r["locked_hd_lap_time_s"])


def test_steering_trigger_gates_the_drs():
    # R = 250 m: road-wheel angle atan(1.5748/250) = 0.36 deg, lateral g stays under the 0.5 g gate.
    gentle = track(1 / 250)
    shut = L.simulate(gentle, triggers=L.Triggers(speed_kmh=40, throttle_pct=30, brake_pct=3, steer_deg=0.2))
    opened = L.simulate(gentle, triggers=L.Triggers(speed_kmh=40, throttle_pct=30, brake_pct=3, steer_deg=1.0))
    assert shut["ld_openings"] == 0
    assert opened["ld_openings"] >= 1 and opened["drs_gain_s"] > 0


def test_stricter_throttle_trigger_never_opens_more():
    t = L.available_tracks()["synthetic"]
    pct = [L.simulate(t, triggers=L.Triggers(speed_kmh=40, throttle_pct=thr, brake_pct=3, steer_deg=5))["ld_time_pct"]
           for thr in (10, 60, 100)]
    assert pct[0] >= pct[1] >= pct[2]


def test_aero_balance_moves_the_corner_limit():
    # All downforce on the front axle starves the rear, so the corner speed drops vs a balance
    # that matches the 50 % weight split.
    m = L._Model(L.Vehicle(), L.AeroMode(4.0, 1.5, 50, 1.1), L.AeroMode(4.0, 1.5, 100, 1.1))
    assert m.v_limit(0.05, m.aero(1.0)) < m.v_limit(0.05, m.aero(0.0))


def test_more_downforce_is_faster_through_corners():
    t = L.available_tracks()["synthetic"]
    lo = L.simulate(t, hd=L.AeroMode(2.0, 1.55, 48.5, 1.102), triggers=EASY)
    hi = L.simulate(t, hd=L.AeroMode(4.0, 1.55, 48.5, 1.102), triggers=EASY)
    assert hi["locked_hd_lap_time_s"] < lo["locked_hd_lap_time_s"]


def test_closed_track_runs_a_flying_lap():
    r = L.simulate(track(1 / 30, length=2 * math.pi * 30, closed=True), triggers=EASY)
    assert r["trace"]["v_kmh"][0] > 30  # no standing start on a closed lap


@pytest.mark.parametrize("msg", [{"hd": {"cl": -1}}, {"ld": {"front_pct": 120}}, {"triggers": {"steer_deg": float("nan")}}])
def test_out_of_range_inputs_are_rejected(msg):
    with pytest.raises(ValueError):
        L.parse_request(msg)


def test_matlab_config_keeps_gaps_and_rereferences_ld():
    base = {"aero": {"area_m2": 1.0, "modes": {"HD": {}, "LD": {}}}, "thresholds": {
        "ld_enter_speed_kmh": 60, "ld_exit_speed_kmh": 50, "ld_enter_throttle_pct": 30, "ld_exit_throttle_pct": 20,
        "immediate_hd_throttle_pct": 20, "ld_enter_max_brake_pct": 3, "immediate_hd_brake_pct": 5,
        "ld_enter_max_abs_steer_deg": 5, "ld_exit_abs_steer_deg": 5.8, "immediate_hd_abs_steer_deg": 6}}
    cfg = build_config(base, L.DEFAULT_HD, L.DEFAULT_LD, L.Triggers(80, 50, 2, 3), "autocross")
    th, ld = cfg["thresholds"], cfg["aero"]["modes"]["LD"]
    assert (th["ld_exit_speed_kmh"], th["ld_exit_throttle_pct"], th["immediate_hd_throttle_pct"]) == (70, 40, 40)
    assert th["immediate_hd_brake_pct"] == 4 and th["ld_exit_abs_steer_deg"] == pytest.approx(3.8)
    assert cfg["aero"]["area_m2"] == 1.102 and cfg["track"] == "autocross"
    assert ld["cl_down"] * 1.102 == pytest.approx(2.54 * 1.0078) and ld["front_fraction"] == pytest.approx(0.648)
    assert base["thresholds"]["ld_enter_speed_kmh"] == 60  # base config untouched


def test_endpoints():
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(live=None, pit=None, tiles=None))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{httpd.server_address[1]}"

    def post(path, body):
        req = urllib.request.Request(url + path, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
        return json.load(urllib.request.urlopen(req))
    try:
        info = json.load(urllib.request.urlopen(url + "/api/lapsim/info"))
        assert "synthetic" in [t["id"] for t in info["tracks"]] and info["defaults"]["hd"]["cl"] == 4.01
        r = post("/api/lapsim", {"track": "synthetic", **info["defaults"]})
        assert r["lap_time_s"] > 0 and len(r["trace"]["s"]) == len(r["trace"]["v_kmh"])
        with pytest.raises(urllib.error.HTTPError) as e:
            post("/api/lapsim", {"track": "nope"})
        assert e.value.code == 400
        with pytest.raises(urllib.error.HTTPError) as e:  # synthetic track isn't in the MATLAB workbench
            post("/api/lapsim/matlab", {"track": "synthetic"})
        assert e.value.code == 400
        assert b"speedTrigger" in urllib.request.urlopen(url + "/static/lapsim.js").read()
    finally:
        httpd.shutdown()
