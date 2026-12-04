"""Distance / GPS DRS zones (decision kr27-01ZONE-dec): zone maps and the C supervisor's zone mode.

Rules under test:
  * with a valid, fresh position, DRS opens only inside a zone, on the zone gates (corner exit allowed)
  * a zone ending does not close DRS (no pre-close); braking / stability thresholds close it at once
  * an LD period opened in a zone is held with the zone exit thresholds
  * no position (lost, never received, stale) -> reactive fallback with the long opening delay
  * the core refuses zone configs whose gates sit outside the HDF stability limits
"""
import copy
import math

import pytest

from active_aero_sim.core import config_from_dict, config_is_complete
from active_aero_sim.scenario import load_config, run
from active_aero_sim.sim import Sim
from active_aero_sim.zones import ZoneMap, zones_from_lap

CFG = load_config("simulation_example_only.json")
Z = CFG["zones"]
STRAIGHT = dict(speed=28.0, throttle=1.0, brake=0.0, steering=0.0, yaw_rate=0.0, lat_accel=0.0)
CORNER_EXIT = dict(speed=13.0, throttle=0.7, brake=0.0, steering=0.05, yaw_rate=0.15, lat_accel=3.0)


def test_zone_map_lookup_wraps_and_round_trips(tmp_path):
    m = ZoneMap([(100, 150), (10, 40)], lap_length_m=1000.0, name="t")
    assert m.zones == [(10.0, 40.0), (100.0, 150.0)]
    assert m.contains(20) and m.contains(1120) and not m.contains(60) and not m.contains(None) and not m.contains(math.nan)
    assert m.zone_at(120) == 1
    again = ZoneMap.load(m.save(tmp_path / "z.json"))
    assert again.zones == m.zones and again.lap_length_m == 1000.0
    with pytest.raises(ValueError):
        ZoneMap([(50, 10)])


def test_zones_from_lap_keeps_long_power_on_stretches():
    t = [i * 0.1 for i in range(40)]
    s = [i * 2.0 for i in range(40)]
    thr = [1.0] * 15 + [0.0] * 5 + [1.0] * 5 + [0.0] * 15   # 1.4 s on, then 0.4 s on
    brk = [0.0] * 15 + [0.5] * 5 + [0.0] * 5 + [0.5] * 15
    m = zones_from_lap(s, t, thr, brk, min_len_s=1.0)
    assert m.zones == [(0.0, 28.0)]


def zone_sim(zones=((0.0, 500.0),), position=100.0, **over) -> Sim:
    cfg = copy.deepcopy(CFG)
    cfg["zones"].update(over)
    sim = Sim(cfg)
    sim.zone_map = ZoneMap(list(zones))
    sim.position_m = position
    sim.set_vehicle(**{k: 0.0 for k in STRAIGHT})
    assert sim.run_until(lambda s: s.state == "HIGH_DOWNFORCE", 2000)
    return sim


def test_zone_opens_on_corner_exit_where_reactive_never_would():
    sim = zone_sim()
    sim.set_vehicle(**CORNER_EXIT)  # 13 m/s, 0.3 g: below the reactive 20 m/s / 0.9 throttle gates
    assert sim.run_until(lambda s: s.state == "REDUCED_DRAG", 1000)
    assert sim.reason == "ZONE_ELIGIBLE" and sim.out.ld_via_zone and sim.trace[-1]["zone_status"] == "ACTIVE"
    first = next(r for r in sim.trace if r["reason"] == "ZONE_DEBOUNCING")
    assert sim.now - first["t_ms"] >= Z["entry_debounce_ms"]


def test_outside_a_zone_dRS_stays_closed_even_on_a_straight():
    sim = zone_sim(position=800.0)
    sim.set_vehicle(**STRAIGHT)
    sim.run(2000)
    assert sim.state == "HIGH_DOWNFORCE" and sim.reason == "HDF_OUTSIDE_ZONE"


def test_zone_end_does_not_close_but_braking_does_at_once():
    sim = zone_sim()
    sim.set_vehicle(**STRAIGHT)
    assert sim.run_until(lambda s: s.state == "REDUCED_DRAG", 1000)
    sim.position_m = 900.0  # past the zone: no pre-close
    sim.run(500)
    assert sim.state == "REDUCED_DRAG" and sim.reason == "ZONE_ELIGIBLE"
    sim.set_vehicle(brake=CFG["hdf_brake_bar"] + 1.0)
    sim.step()
    assert sim.state == "HIGH_DOWNFORCE" and sim.reason == "STABILITY_BRAKING"
    sim.set_vehicle(brake=0.0)
    sim.run(1000)  # still outside the zone: no re-open
    assert sim.state == "HIGH_DOWNFORCE" and sim.reason == "HDF_OUTSIDE_ZONE"


def test_zone_ld_is_held_with_the_zone_exit_thresholds():
    sim = zone_sim()
    sim.set_vehicle(**CORNER_EXIT)
    assert sim.run_until(lambda s: s.state == "REDUCED_DRAG", 1000)
    sim.set_vehicle(speed=Z["exit_speed_mps"] + 0.5, throttle=Z["exit_throttle"] + 0.05)  # below the reactive exit
    sim.run(300)
    assert sim.state == "REDUCED_DRAG"
    sim.set_vehicle(throttle=Z["exit_throttle"] - 0.1)
    sim.step()
    assert sim.state == "HIGH_DOWNFORCE" and sim.reason == "LD_CONDITIONS_LOST"


@pytest.mark.parametrize("fault,status", [("position_lost", "FALLBACK_NO_POSITION"), ("position_stale", "FALLBACK_STALE")])
def test_no_position_falls_back_to_reactive_with_the_long_delay(fault, status):
    sim = zone_sim()
    setattr(sim, fault, True)
    sim.run(CFG["zones"]["input_timeout_ms"] + 50)  # a stale estimate is trusted until it times out
    assert sim.trace[-1]["zone_status"] == status
    sim.set_vehicle(**CORNER_EXIT)
    sim.run(500)
    assert sim.state == "HIGH_DOWNFORCE"  # corner exit is not enough for the reactive gates
    sim.set_vehicle(**STRAIGHT)
    assert sim.run_until(lambda s: s.state == "REDUCED_DRAG", 2000)
    assert sim.reason == "LD_ELIGIBLE" and not sim.out.ld_via_zone
    first = next(r for r in sim.trace if r["reason"] == "LD_DEBOUNCING")
    assert sim.now - first["t_ms"] >= CFG["ld_entry_debounce_ms"]


def test_no_zone_map_behaves_exactly_like_before():
    sim = Sim(CFG)
    sim.set_vehicle(**STRAIGHT)
    assert sim.run_until(lambda s: s.state == "REDUCED_DRAG", 3000)
    assert all(r["zone_status"] == "FALLBACK_NO_POSITION" for r in sim.trace[5:])


@pytest.mark.parametrize("bad", [
    {"entry_max_lat_accel_mps2": CFG["hdf_lat_accel_mps2"] + 1},   # would open straight into a stability close
    {"entry_max_steering_rad": CFG["hdf_steering_rad"] + 0.1},
    {"entry_max_yaw_rate_rps": CFG["hdf_yaw_rate_rps"] + 0.1},
    {"exit_speed_mps": Z["entry_speed_mps"] + 1},                  # inverted hysteresis
    {"exit_throttle": Z["entry_throttle"] + 0.1},
    {"entry_debounce_ms": None},
])
def test_core_refuses_unsafe_or_incomplete_zone_configs(bad):
    cfg = copy.deepcopy(CFG)
    cfg["zones"].update(bad)
    assert not config_is_complete(config_from_dict(cfg))
    cfg["zones"]["enabled"] = False  # zone values are ignored when zone mode is off
    assert config_is_complete(config_from_dict(cfg))


def test_real_config_keeps_zones_tbd():
    real = load_config("controls_thresholds.json")
    assert real["zones"]["enabled"] is True and all(v is None for k, v in real["zones"].items() if k not in ("enabled", "_note"))


def test_synthetic_lap_with_zones_opens_drs_only_in_zones():
    sc = {"scenario_id": "zones_synthetic", "duration_ms": 60000, "profile": "autocross", "profile_start_ms": 1000, "zones": "synthetic",
          "vehicle": [], "events": [], "expect": {}}
    sim, _ = run(sc)
    ld = [r for r in sim.trace if r["state"] == "REDUCED_DRAG"]
    assert ld and all(r["ld_via_zone"] for r in ld)
    opens = [r for a, r in zip(sim.trace, sim.trace[1:]) if r["state"] == "REDUCED_DRAG" and a["state"] != "REDUCED_DRAG"]
    assert all(r["in_zone"] for r in opens)


def _write(path, header, rows):
    path.write_text(",".join(header) + "\n" + "\n".join(",".join(str(v) for v in r) for r in rows) + "\n")
    return path


def test_zone_map_tool_reads_matlab_and_motec_laps(tmp_path, monkeypatch):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    import drs_zone_map as T
    # 2 s full throttle, brake, then 0.5 s throttle: one zone >= 1 s
    rows = [(i * 0.1, i * 3.0, 100 if i < 20 or 25 <= i < 30 else 0, 0 if i < 20 or 25 <= i < 30 else 80, i * 3.0, 0)
            for i in range(30)]
    m = _write(tmp_path / "m.csv", ["Time_s", "Distance_m", "TPS_percent", "BPS_normalized_percent", "TrackX_m", "TrackY_m"], rows)
    zmap, lap = T.build(m, "t", 1.0, 30, 3)
    assert lap["kind"] == "MATLAB lap trace" and zmap.zones == [(0.0, 57.0)] and lap["xy"]
    mo = _write(tmp_path / "mo.csv", ["Time_s", "Distance_m", "Throttle_percent", "Brake_pressure_psi", "Latitude_deg", "Longitude_deg"],
                [(t, d, thr, b * 3, 28.6 + d * 1e-6, -81.2) for t, d, thr, b, _, _ in rows])
    zmap2, lap2 = T.build(mo, "t", 1.0, 30, 3)
    assert lap2["kind"] == "MoTeC extract" and zmap2.zones == zmap.zones
    with pytest.raises(SystemExit):
        T.read_lap(_write(tmp_path / "x.csv", ["a", "b"], [(1, 2)]))
    monkeypatch.setattr(T, "ZONE_DIR", tmp_path / "zones")
    monkeypatch.setattr(T, "PICTURES", tmp_path / "pics")
    assert T.main([str(m), "--name", "unit"]) == 0 and (tmp_path / "zones" / "unit.json").exists()
