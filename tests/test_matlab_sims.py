"""Cross-platform MATLAB helpers (matlab_env.py) and the `aero.py matlab` front door (scripts/matlab_sims.py).
None of these start MATLAB."""
import json
import sys
import zipfile
from pathlib import Path

import pytest

from active_aero_sim import matlab_env as E

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import matlab_sims as M  # noqa: E402


def test_windows_finds_the_newest_matlab_release():
    found = {r"C:\Program Files\MATLAB\R2024a\bin\matlab.exe", r"C:\Program Files\MATLAB\R2025b\bin\matlab.exe"}
    exe = E.find_matlab(env={}, platform="win32", globber=lambda p: [f for f in found if p.startswith(r"C:\Program Files")],
                        which=lambda _: None)
    assert exe.endswith(r"R2025b\bin\matlab.exe") and E.matlab_release(exe) == "R2025b"


def test_macos_and_overrides():
    mac = E.find_matlab(env={}, platform="darwin", which=lambda _: None,
                        globber=lambda p: ["/Applications/MATLAB_R2026b.app/bin/matlab", "/Applications/MATLAB_R2025a.app/bin/matlab"])
    assert "R2026b" in mac
    assert E.find_matlab(env={"MATLAB_EXE": "D:/m/matlab.exe"}, platform="win32") == "D:/m/matlab.exe"
    assert E.find_matlab(env={}, platform="linux", globber=lambda p: [], which=lambda _: "/usr/bin/matlab") == "/usr/bin/matlab"
    assert E.find_matlab(env={}, platform="win32", globber=lambda p: [], which=lambda _: None) is None


def test_paths_become_matlab_literals_on_any_os():
    assert E.mq(r"C:\Users\o'neil\repo") == "'C:/Users/o''neil/repo'"


@pytest.mark.parametrize("cpus,ram,want", [(8, 16, 6), (16, 8, 2), (4, 64, 2), (2, 4, 1)])
def test_worker_count_respects_cores_and_memory(cpus, ram, want):
    assert E.suggested_workers(cpus=cpus, ram_gb=ram) == want


def kit(tmp_path, names):
    z = tmp_path / "kit.zip"
    with zipfile.ZipFile(z, "w") as f:
        for n in names:
            f.writestr(n, "x")
    return z


@pytest.mark.parametrize("bad", ["../evil.txt", "/etc/passwd", "Lap sim/drs_workbench/../../x", "other/file.txt",
                                 "C:/Windows/x.dll"])
def test_install_refuses_paths_outside_the_kit(tmp_path, bad):
    with zipfile.ZipFile(kit(tmp_path, ["Lap sim/drs_workbench/engine/a.m", bad])) as z, pytest.raises(SystemExit):
        M.safe_members(z)


def test_pack_then_install_round_trip(tmp_path, monkeypatch):
    src, dst = tmp_path / "src", tmp_path / "dst"
    for f in ("Lap sim/drs_workbench/engine/a.m", "Lap sim/drs_workbench/cache/big.mat",
              "car_data/tracks/lapsim_autocross_2026.csv", "car_data/tracks/private_notes.csv"):
        (src / f).parent.mkdir(parents=True, exist_ok=True)
        (src / f).write_text(f)
    monkeypatch.setattr(M, "ROOT", src)
    arcs = [a for _, a in M.kit_files()]
    assert arcs == ["Lap sim/drs_workbench/engine/a.m", "car_data/tracks/lapsim_autocross_2026.csv"]  # no cache, no other files
    monkeypatch.setattr(M, "SHARE", tmp_path / "share")
    assert M.cmd_pack(type("A", (), {"out": None})()) == 0
    zip_path = next((tmp_path / "share").glob("*.zip"))
    monkeypatch.setattr(M, "ROOT", dst)
    monkeypatch.setattr(E, "WORKBENCH", dst / "Lap sim" / "drs_workbench")
    monkeypatch.setattr(M, "cmd_doctor", lambda a: 0)
    assert M.cmd_install(type("A", (), {"zip": str(zip_path), "force": False})()) == 0
    assert (dst / "Lap sim/drs_workbench/engine/a.m").read_text() == "Lap sim/drs_workbench/engine/a.m"
    with pytest.raises(SystemExit):  # second install without --force keeps the existing workbench
        M.cmd_install(type("A", (), {"zip": str(zip_path), "force": False})())


def test_run_builds_configs_from_the_team_config(tmp_path, monkeypatch):
    monkeypatch.setattr(M, "RUNS", tmp_path)
    assert M.main(["run", "--name", "t", "--speed", "50", "--tracks", "autocross", "--dry-run"]) == 0
    cfg = json.loads((tmp_path / "t" / "autocross" / "config.json").read_text())
    base = json.loads(E.CURRENT_CONFIG.read_text())
    assert cfg["track"] == "autocross" and cfg["aero"]["modes"] == base["aero"]["modes"]  # aero untouched
    th = cfg["thresholds"]
    gap = base["thresholds"]["ld_enter_speed_kmh"] - base["thresholds"]["ld_exit_speed_kmh"]
    assert th["ld_enter_speed_kmh"] == 50 and th["ld_exit_speed_kmh"] == 50 - gap
    with pytest.raises(SystemExit):
        M.main(["run", "--name", "bad/name", "--dry-run"])
    with pytest.raises(SystemExit):
        M.main(["run", "--name", "t2", "--hd", "4,1.5", "--dry-run"])


def test_reference_laps_match_the_tracked_config():
    ref = json.loads(E.REFERENCE_LAPS.read_text())
    assert (E.TEAM_CONFIGS / ref["config"]).exists() and ref["laps"]["autocross"]["locked_hd"] > 0
