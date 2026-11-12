"""End-of-travel limit switches: confirmation evidence, cross-checks, latching and reset.

Team decision (2026-10-28): one switch at each end of travel per linkage, and
CONFIRMED needs the output sensor in tolerance AND that end's switch pressed.
"""
import copy

from active_aero_sim.core import config_from_dict, config_is_complete
from active_aero_sim.invariants import check as check_invariants
from active_aero_sim.sim import Sim
from conftest import to_hdf, to_ld

CHS = ("FRONT_LEFT", "FRONT_RIGHT", "REAR_MAIN")


def test_switches_confirm_both_ends_without_false_faults(make_sim):
    sim = to_ld(make_sim())
    r = sim.trace[-1]
    for ch in CHS:
        assert r[f"{ch}_status"] == "CONFIRMED"
        assert r[f"{ch}_ls_ld"] and not r[f"{ch}_ls_hdf"]
    sim.set_vehicle(brake=30.0)
    assert sim.run_until(lambda s: s.out.output_confirmed, 1000)
    r = sim.trace[-1]
    assert all(r[f"{ch}_ls_hdf"] and not r[f"{ch}_ls_ld"] for ch in CHS)
    # Travelling between the ends must never look like a switch mismatch fault.
    assert not any("LIMIT_SWITCH" in row["active_faults"] for row in sim.trace)


def test_dead_hdf_switch_blocks_confirmation_and_latches(make_sim, cfg):
    sim = to_ld(make_sim())
    start = len(sim.trace)
    sim.plant("REAR_MAIN").hdf_switch_stuck_released = True
    sim.set_vehicle(brake=30.0)
    sim.run(600)
    r = sim.trace[-1]
    assert abs(r["REAR_MAIN_sensor"] - cfg["channels"]["hdf_position_deg"][2]) < 0.01, "sensor says HDF"
    assert r["REAR_MAIN_status"] != "CONFIRMED", "switch disagrees, so HDF is not confirmed"
    assert "LIMIT_SWITCH" in r["latched_faults"]
    assert r["REAR_MAIN_ls_fault"] == "NOT_PRESSED_AT_END"
    assert r["FRONT_LEFT_ls_fault"] == "OK"
    assert sim.state == "COMMANDED_FALLBACK" and not sim.out.output_confirmed
    assert all(row["REAR_MAIN_status"] != "CONFIRMED" for row in sim.trace[start:])


def test_ld_switch_stuck_pressed_at_hdf_latches(make_sim):
    sim = to_hdf(make_sim())
    sim.plant("FRONT_LEFT").ld_switch_stuck_pressed = True
    sim.run(100)
    r = sim.trace[-1]
    assert r["FRONT_LEFT_ls_fault"] == "BOTH_PRESSED"  # HDF switch is genuinely pressed too
    assert "LIMIT_SWITCH" in r["latched_faults"]
    assert sim.state == "COMMANDED_FALLBACK"


def test_switch_pressed_away_from_its_end(make_sim):
    sim = to_hdf(make_sim())
    p = sim.plant("FRONT_RIGHT")
    sim.set_vehicle(speed=30.0, throttle=1.0)
    assert sim.run_until(lambda s: 10.0 < p.position_deg < 15.0, 2000)
    p.jammed = True  # parked mid-travel, far from both ends
    p.ld_switch_stuck_pressed = True
    sim.run(100)
    r = sim.trace[-1]
    assert r["FRONT_RIGHT_ls_fault"] == "PRESSED_AWAY"
    assert "LIMIT_SWITCH" in r["latched_faults"]


def test_both_pressed_is_caught_without_output_sensor(make_sim):
    sim = to_hdf(make_sim())
    p = sim.plant("FRONT_RIGHT")
    p.sensor_failed = True
    p.ld_switch_stuck_pressed = True
    sim.run(100)
    r = sim.trace[-1]
    assert r["FRONT_RIGHT_status"] == "UNKNOWN", "a pressed switch alone never confirms"
    assert r["FRONT_RIGHT_ls_fault"] == "BOTH_PRESSED"
    assert {"OUTPUT_SENSOR", "LIMIT_SWITCH"} <= set(r["latched_faults"].split("|"))


def test_glitch_shorter_than_debounce_is_ignored(make_sim, cfg):
    sim = to_hdf(make_sim())
    p = sim.plant("REAR_MAIN")
    p.ld_switch_stuck_pressed = True
    sim.run(cfg["limit_switches"]["debounce_ms"] - 2 * sim.tick_ms)
    assert sim.trace[-1]["REAR_MAIN_ls_check"] == "BOTH_PRESSED"
    p.ld_switch_stuck_pressed = False
    sim.run(200)
    assert sim.state == "HIGH_DOWNFORCE"
    assert not any("LIMIT_SWITCH" in row["latched_faults"] for row in sim.trace)


def test_reset_clears_only_after_switch_agrees(make_sim, cfg):
    sim = to_hdf(make_sim())
    p = sim.plant("FRONT_LEFT")
    p.hdf_switch_stuck_released = True
    sim.run(100)
    assert sim.state == "COMMANDED_FALLBACK"
    sim.fault_reset = True  # still broken: reset ignored
    sim.step()
    assert "LIMIT_SWITCH" in sim.trace[-1]["latched_faults"]
    assert sim.trace[-1]["FRONT_LEFT_ls_fault"] == "NOT_PRESSED_AT_END"

    p.hdf_switch_stuck_released = False
    sim.step()
    sim.fault_reset = True
    sim.step()
    r = sim.trace[-1]
    assert r["latched_faults"] == "" and r["FRONT_LEFT_ls_fault"] == "OK"
    sim.run(cfg["fault_recovery_stable_ms"] + 10)
    assert sim.state == "WAIT_FOR_VALID_INPUTS"


def test_uninstalled_switch_is_ignored(cfg):
    cfg = copy.deepcopy(cfg)
    cfg["limit_switches"]["ld_installed"] = [True, True, False, False]  # no rear LD switch
    sim = Sim(cfg)
    sim.plant("REAR_MAIN").ld_switch_stuck_released = True
    to_ld(sim)  # rear LD confirmed by the output sensor alone
    sim.plant("REAR_MAIN").ld_switch_stuck_pressed = True
    sim.set_vehicle(brake=30.0)
    sim.run(300)
    assert sim.out.output_confirmed and sim.state == "HIGH_DOWNFORCE"
    assert not any(row["latched_faults"] for row in sim.trace)
    assert not check_invariants(sim.trace, cfg)


def test_config_needs_switch_windows_only_when_installed(cfg):
    cfg = copy.deepcopy(cfg)
    cfg["limit_switches"]["debounce_ms"] = None
    assert not config_is_complete(config_from_dict(cfg))
    cfg["limit_switches"]["hdf_installed"] = [False] * 4
    cfg["limit_switches"]["ld_installed"] = [False] * 4
    cfg["limit_switches"]["expect_pressed_deg"] = None
    assert config_is_complete(config_from_dict(cfg))


def test_inverted_switch_window_is_rejected(cfg):
    cfg = copy.deepcopy(cfg)
    ls = cfg["limit_switches"]
    ls["expect_pressed_deg"], ls["expect_released_deg"] = ls["expect_released_deg"], ls["expect_pressed_deg"]
    assert not config_is_complete(config_from_dict(cfg))
