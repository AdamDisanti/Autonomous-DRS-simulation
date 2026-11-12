"""Actuator visualizer: linkage kinematics and the dashboard's /api/actuators data.

The geometry is a placeholder (config/linkage_geometry_example_only.json); these tests check
the solver and that every configured channel can be drawn over its whole travel.
"""
import json
import math
import sys
import threading
import urllib.request
from dataclasses import replace
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from active_aero_sim.core import CHANNELS
from active_aero_sim.linkage import LinkageError, channel_view, load_geometry, pose

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "dashboard"))
import server  # noqa: E402


@pytest.fixture(scope="module")
def geo():
    return load_geometry()


def test_every_channel_has_geometry(geo):
    assert set(CHANNELS) <= set(geo)


@pytest.mark.parametrize("i,ch", list(enumerate(CHANNELS)))
def test_loop_closes_over_the_whole_travel(geo, cfg, i, ch):
    g = geo[ch]
    hdf, ld = cfg["channels"]["hdf_position_deg"][i], cfg["channels"]["ld_position_deg"][i]
    for k in range(21):
        p = pose(g, g.element_angle_deg(hdf + (ld - hdf) * k / 20, hdf))
        a, b, o2 = p["crank_pin"], p["horn"], p["motor"]
        assert math.dist(a, b) == pytest.approx(g.coupler_mm)
        assert math.dist(a, o2) == pytest.approx(g.crank_mm)
        assert math.dist(b, (0, 0)) == pytest.approx(g.horn_mm)
        assert 30 < p["transmission_deg"] < 150, (ch, k, p["transmission_deg"])


def test_motor_angle_is_zero_at_hdf_and_moves_toward_ld(geo, cfg):
    g = geo["REAR_MAIN"]
    hdf, ld = cfg["channels"]["hdf_position_deg"][2], cfg["channels"]["ld_position_deg"][2]
    assert channel_view(g, hdf, hdf, ld)["pose"]["motor_rel_deg"] == pytest.approx(0, abs=1e-9)
    assert abs(channel_view(g, ld, hdf, ld)["pose"]["motor_rel_deg"]) > 30


def test_impossible_geometry_raises(geo):
    with pytest.raises(LinkageError):
        pose(replace(geo["FRONT_LEFT"], coupler_mm=1.0), 30.0)


def test_dashboard_serves_actuator_poses():
    live = server.LiveSim("simulation_example_only.json")
    live.control({"vehicle": dict(speed=30.0, throttle=1.0, brake=0.0, steering=0.0, yaw_rate=0.0, lat_accel=0.0)})
    with live.lock:
        live.sim.run_until(lambda s: s.state == "REDUCED_DRAG", 5000)
        live.sim.run_until(lambda s: s.out.output_confirmed, 2000)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(live, pit=None, tiles=None))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{httpd.server_address[1]}"
    try:
        a = json.load(urllib.request.urlopen(base + "/api/actuators"))
        assert a["state"] == "REDUCED_DRAG"
        rear = next(c for c in a["channels"] if c["channel"] == "REAR_MAIN")
        assert rear["status"] == "CONFIRMED" and rear["ls_ld"] and not rear["ls_hdf"]
        assert rear["pose"]["element_deg"] == pytest.approx(rear["ld"]["element_deg"], abs=0.5)
        assert rear["command_pose"]["element_deg"] == pytest.approx(rear["ld"]["element_deg"])
        js = urllib.request.urlopen(base + "/static/actuators.js").read()
        assert b"function pollAct" in js
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(base + "/static/..%2Fserver.py")
    finally:
        httpd.shutdown()
