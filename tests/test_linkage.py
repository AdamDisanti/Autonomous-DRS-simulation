"""Aero elements visualization: FW3 / RW2 linkage kinematics and the dashboard data behind them.

The geometry is traced from concept sketches (config/aero_linkages_example_only.json), not CAD. These
tests check that every configured mechanism really is a working linkage over its whole travel: rigid
couplers, both ends of travel on the configured angles, no reversal, no dead point.
"""
import copy
import json
import math
import sys
import threading
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from active_aero_sim.core import CHANNELS
from active_aero_sim.linkage import CONFIG_DIR, GEOMETRY_FILE, MIN_TRANSMISSION_DEG, LinkageError, Mechanism, geometry_payload, load_mechanisms

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "dashboard"))
import server  # noqa: E402
from pitwall.service import PitWallService  # noqa: E402

RAW = json.loads((CONFIG_DIR / GEOMETRY_FILE).read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def geo():
    return geometry_payload()


def _rot(p, o, deg):
    a = math.radians(deg)
    return (o[0] + math.cos(a) * (p[0] - o[0]) - math.sin(a) * (p[1] - o[1]),
            o[1] + math.sin(a) * (p[0] - o[0]) + math.cos(a) * (p[1] - o[1]))


def test_every_channel_has_a_mechanism(geo):
    assert "error" not in geo
    assert set(CHANNELS) <= set(geo["channels"])
    assert geo["channels"]["FRONT_LEFT"] == geo["channels"]["FRONT_RIGHT"] == "FW3"
    assert geo["channels"]["REAR_MAIN"] == "RW2"


@pytest.mark.parametrize("name", ["FW3", "RW2"])
def test_couplers_stay_rigid_over_the_whole_travel(geo, name):
    m = geo["mechanisms"][name]
    bodies = {b["id"]: b for b in m["bodies"]}
    for c in m["couplers"]:
        a, b = bodies[c["from"][0]], bodies[c["to"][0]]
        for i in range(m["samples"]):
            p = _rot(a["pins"][c["from"][1]], a["pivot"], a["rot"][i])
            q = _rot(b["pins"][c["to"][1]], b["pivot"], b["rot"][i])
            assert math.dist(p, q) == pytest.approx(c["length"], abs=5e-3), (name, c, i)
        assert c["min_transmission_deg"] >= MIN_TRANSMISSION_DEG


@pytest.mark.parametrize("name", ["FW3", "RW2"])
def test_flaps_hit_hdf_and_ld_exactly_and_never_reverse(name):
    mechs, _ = load_mechanisms()
    m = mechs[name]
    for body, spec in RAW["mechanisms"][name]["bodies"].items():
        if "hdf_deg" not in spec:
            continue
        assert m.angles_at(0)[body] == pytest.approx(spec["hdf_deg"], abs=1e-3)
        assert m.angles_at(1)[body] == pytest.approx(spec["ld_deg"], abs=0.05)
        angles = [m.angles_at(k / 50)[body] for k in range(51)]
        sign = 1 if spec["ld_deg"] > spec["hdf_deg"] else -1
        assert all(sign * (b - a) >= -1e-6 for a, b in zip(angles, angles[1:])), body


def test_driver_turns_linearly_from_hdf_to_ld(geo):
    rw2 = geo["mechanisms"]["RW2"]
    motor = next(b for b in rw2["bodies"] if b["id"] == rw2["driver"])
    assert motor["rot"][0] == 0 and motor["rot"][-1] == pytest.approx(rw2["driver_rotation_deg"])
    assert motor["rot"][50] == pytest.approx(rw2["driver_rotation_deg"] / 2)


def test_impossible_geometry_is_reported_not_drawn():
    spec = copy.deepcopy(RAW["mechanisms"]["FW3"])
    spec["bodies"]["FA2"]["pivot"] = [900, 900]  # far out of reach of FA3's horn
    spec["bodies"]["FA2"]["points"]["drive"]["r"] = 1
    with pytest.raises(LinkageError):
        Mechanism("FW3", spec)


def _serve(live, pit):
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.make_handler(live, pit=pit, tiles=None))
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd, f"http://127.0.0.1:{httpd.server_address[1]}"


def test_dashboard_serves_actuators_geometry_and_pit_aero():
    live = server.LiveSim("simulation_example_only.json")
    live.control({"vehicle": dict(speed=30.0, throttle=1.0, brake=0.0, steering=0.0, yaw_rate=0.0, lat_accel=0.0)})
    with live.lock:
        live.sim.run_until(lambda s: s.state == "REDUCED_DRAG", 5000)
        live.sim.run_until(lambda s: s.out.output_confirmed, 2000)
    pit = PitWallService(live.config)
    httpd, base = _serve(live, pit)
    try:
        a = json.load(urllib.request.urlopen(base + "/api/actuators"))
        assert a["state"] == "REDUCED_DRAG" and a["paused"] is False
        rear = next(c for c in a["channels"] if c["channel"] == "REAR_MAIN")
        assert rear["status"] == "CONFIRMED" and rear["ls_ld"] and not rear["ls_hdf"]
        assert rear["true_deg"] == pytest.approx(rear["ld_position_deg"], abs=0.5)
        g = json.load(urllib.request.urlopen(base + "/api/aero/geometry"))
        assert set(g["mechanisms"]) == {"FW3", "RW2"} and "NOT" in g["warning"].upper()
        p = json.load(urllib.request.urlopen(base + "/api/pitwall/aero"))
        assert p["running"] is False and p["kind"] == "mock"  # the replay waits for Start
        assert len(p["aero"]["hdf_position_deg"]) >= 3
        for f in ("aeroviz.js", "actuators.js", "pitlayout.js", "pitlayout.css", "aeroviz.css"):
            assert len(urllib.request.urlopen(base + "/static/" + f).read()) > 500, f
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(base + "/static/..%2Fserver.py")
    finally:
        httpd.shutdown()
