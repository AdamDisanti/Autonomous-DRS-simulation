"""DRS switching study (scripts/drs_switching.py) and the workbench patch (scripts/workbench_patch.py).
None of these start MATLAB."""
import json
import sys
from pathlib import Path

import pytest

from active_aero_sim import matlab_env as E

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import drs_switching as S  # noqa: E402
import workbench_patch as P  # noqa: E402

BASE = json.loads(E.CURRENT_CONFIG.read_text())


def test_task_grid_covers_every_setting_and_keeps_closing_untouched():
    tasks = S.switching_tasks(BASE)
    per_track = len(S.SETS) * (len(S.DWELL_S) * len(S.LOCKOUT_S) * len(S.AY_ENTER_G) + len(S.ZONE_MIN_S) * len(S.ZONE_CLOSE)) + 2
    assert len(tasks) == 2 * per_track and [t["id"] for t in tasks] == list(range(1, len(tasks) + 1))
    assert all(t["window_metrics"] for t in tasks)
    for t in tasks:
        if t["kind"] != "active":
            continue
        th, tm = t["config"]["thresholds"], t["config"]["timing"]
        if t["tags"]["set"] == "team":  # closing gates and guards stay the config's
            for k in ("ld_exit_abs_ay_g", "ld_exit_abs_steer_deg", "ld_exit_speed_kmh", "immediate_hd_abs_ay_g", "immediate_hd_brake_pct"):
                assert th[k] == BASE["thresholds"][k], k
        if t["tags"]["mode"] == "reactive":
            assert tm["ld_exit_s"] == BASE["timing"]["ld_exit_s"] and tm["zone_preview"] is False
            assert th["ld_enter_max_abs_ay_g"] <= th["ld_exit_abs_ay_g"]
        else:  # zones: no dwell (1 us, because dwell_step fires at elapsed >= required), no lockout
            assert tm["zone_preview"] is True and tm["ld_enter_s"] == tm["ld_exit_s"] == 1e-6 and tm["ld_min_hd_s"] == 0


def test_reference_task_is_the_unchanged_team_config():
    refs = [t for t in S.switching_tasks(BASE) if t["tags"].get("check") == "reference_active"]
    assert len(refs) == 2
    for t in refs:
        assert t["config"]["thresholds"] == BASE["thresholds"]
        assert t["config"]["timing"]["ld_enter_s"] == BASE["timing"]["ld_enter_s"] and t["config"]["timing"]["ld_min_hd_s"] == 0


def _row(track, kind="active", lap=41.0, openings=(), **tags):
    return {"track": track, "kind": kind, "lap_time_s": lap, "converged": True, "critical_fault_samples": 0,
            "peak_tire_usage_pct": 90.0, "peak_transient_usage_pct": 90.0, "peak_steering_torque_usage_pct": 50.0,
            "openings": [{"hold_s": h, "aborted": h == 0, "outside_hold_s": 0.1, "max_ay_g": 0.4, "max_brake_pct": 0}
                         for h in openings],
            "tags": {"candidate": tags.pop("cid", "x"), **tags}}


def test_trade_off_analysis_on_synthetic_laps():
    rows = [_row("autocross", "static", 41.20), _row("autocross", "locked", 41.24),
            _row("autocross", lap=41.20, openings=(0, 0, 0.3, 0.9), mode="reactive", cid="fast-chatty"),
            _row("autocross", lap=41.21, openings=(0.9, 1.2), mode="reactive", cid="clean"),
            _row("autocross", lap=41.20, openings=(0.2, 0.5, 1.4), mode="zones", set="team", zone_min_s=0, zone_close="early"),
            _row("autocross", lap=41.201, openings=(0.5, 1.4), mode="zones", set="team", zone_min_s=0.75, zone_close="early"),
            _row("autocross", lap=41.21, openings=(1.4,), mode="zones", set="team", zone_min_s=1.5, zone_close="early")]
    a = S.analyze(rows)
    by = {r["tags"]["candidate"]: r for r in a["rows"] if r["tags"].get("mode") == "reactive"}
    assert by["fast-chatty"]["n_open"] == 4 and by["fast-chatty"]["aborted"] == 2 and by["fast-chatty"]["min_hold_s"] == 0
    assert by["clean"]["gain_vs_locked_s"] == pytest.approx(0.03)
    f = dict(S.frontier(a["rows"], "autocross"))
    assert f[0.0]["tags"]["candidate"] == "fast-chatty" and f[0.5]["tags"]["candidate"] == "clean" and f[1.0] is None
    hv = S.hold_value(a["rows"], "autocross", "team", "early")
    assert [s["dropped"] for s in hv["steps"]] == [1, 1]
    assert hv["steps"][0]["dropped_holds_s"] == [0.2] and hv["steps"][0]["per_opening_s"] == pytest.approx(0.001)
    assert hv["knee"]["tags"]["zone_min_s"] == 0.75  # keeps 39 of 40 ms; dropping the 0.5 s opening would lose 25%
    assert S.recommend(a["rows"], "autocross", hv)["tags"]["candidate"] == "clean"


def test_single_opening_from_matlab_json_is_a_dict():
    r = _row("autocross")
    r["openings"] = {"hold_s": 1.0, "aborted": False}  # jsonencode of a 1x1 struct array
    assert S.openings_of(r) == [{"hold_s": 1.0, "aborted": False}]


def test_patch_refuses_a_changed_workbench(tmp_path, monkeypatch):
    monkeypatch.setattr(P, "SOURCE", tmp_path / "AVD_ActiveAero.m")
    (tmp_path / "AVD_ActiveAero.m").write_text("function varargout = AVD_ActiveAero(action,varargin)\nend\n")
    with pytest.raises(SystemExit, match="anchor"):
        P.build(tmp_path / "out")


@pytest.mark.skipif(not P.SOURCE.exists(), reason="workbench kit not installed")
def test_patch_applies_cleanly_to_the_installed_workbench(tmp_path):
    out = P.build(tmp_path) / "AVD_ActiveAero.m"
    text = out.read_text()
    assert text.count(P.TAG) >= len(P.EDITS) and "function zone = ucf_zone_preview(" in text
    assert "'ld_min_hd_s',0" in text and "'zone_preview',false" in text  # off by default
    assert P.SOURCE.read_text() != text  # the original is untouched; the copy is separate
