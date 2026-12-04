"""Assetto Corsa KR27 car generator: model structure, data files and the install step.

Can't run the game here, so these check what AC needs to load the car (node names, file set,
self-consistent kn5) and that the physics files carry the team numbers they claim to.
"""
import configparser
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts" / "assetto_corsa"))

import install  # noqa: E402
import kr27 as K  # noqa: E402
from build_car import build, car_folder  # noqa: E402
from kn5 import read_kn5  # noqa: E402
from physics import derived  # noqa: E402

REQUIRED_DATA = ("car.ini", "engine.ini", "power.lut", "drivetrain.ini", "suspensions.ini", "tyres.ini",
                 "brakes.ini", "aero.ini", "setup.ini", "lods.ini", "cameras.ini", "ai.ini", "sounds.ini",
                 "colliders.ini", "electronics.ini")


@pytest.fixture(scope="module")
def cars(tmp_path_factory):
    out = tmp_path_factory.mktemp("cars")
    return {v: build(v, out) for v in K.VARIANTS}


def read_ini(path):
    cp = configparser.ConfigParser(inline_comment_prefixes=(";",), strict=True)
    cp.optionxform = str
    cp.read(path, encoding="utf-8")
    return cp


def read_lut(path):
    return [tuple(float(x) for x in ln.split("|")) for ln in path.read_text().splitlines() if ln.strip()]


def test_car_folders_have_what_ac_loads(cars):
    for variant, car in cars.items():
        assert car.name == car_folder(variant)
        assert (car / f"{car.name}.kn5").exists() and (car / "collider.kn5").exists()
        assert (car / "ui" / "ui_car.json").exists()
        assert any((car / "skins").iterdir())
        for name in REQUIRED_DATA:
            assert (car / "data" / name).exists(), name
        lods = read_ini(car / "data" / "lods.ini")
        assert lods["LOD_0"]["FILE"] == f"{car.name}.kn5"
        # Every LUT an ini points to must exist.
        for ini_file in (car / "data").glob("*.ini"):
            for value in ini_file.read_text().split():
                if value.endswith(".lut"):
                    assert (car / "data" / value.split("=")[-1]).exists(), (ini_file.name, value)


def test_setup_ini_has_no_spaces_around_equals(cars):
    # AC crashes on "KEY = VALUE" in setup.ini.
    for car in cars.values():
        for f in (car / "data").glob("*.ini"):
            for line in f.read_text().splitlines():
                if "=" in line and not line.startswith(";"):
                    assert " =" not in line and "= " not in line, (f.name, line)


def test_model_has_required_nodes_and_is_well_formed(cars):
    car = cars["48hp"]
    model = read_kn5(car / f"{car.name}.kn5")  # raises on any structural error
    names = {n[2] for n in model["nodes"]}
    for corner in ("LF", "RF", "LR", "RR"):
        assert f"WHEEL_{corner}" in names and f"SUSP_{corner}" in names
    assert "STEER_HR" in names
    for m in model["materials"]:
        assert m["maps"]["txDiffuse"] in model["textures"]
    # Wheel dummies sit at the physics wheel centres.
    a, b = derived(48.3)["a"], derived(48.3)["b"]
    pos = {n[2]: n[3] for n in model["nodes"] if n[1] == 1}
    assert pos["WHEEL_LF"] == pytest.approx((K.FRONT_TRACK_M / 2, K.TIRE_RADIUS_M, a), abs=1e-5)
    assert pos["WHEEL_RR"] == pytest.approx((-K.REAR_TRACK_M / 2, K.TIRE_RADIUS_M, -b), abs=1e-5)
    collider = read_kn5(car / "collider.kn5")
    assert collider["materials"][0]["shader"] == "GL"


def test_physics_carries_team_numbers(cars):
    car = cars["48hp"]
    c = read_ini(car / "data" / "car.ini")
    assert float(c["BASIC"]["TOTALMASS"]) == K.MASS_KG
    assert float(c["CONTROLS"]["STEER_LOCK"]) == K.STEER_LOCK_DEG
    s = read_ini(car / "data" / "suspensions.ini")
    assert float(s["BASIC"]["WHEELBASE"]) == K.WHEELBASE_M
    assert float(s["FRONT"]["TRACK"]) == K.FRONT_TRACK_M and float(s["REAR"]["TRACK"]) == K.REAR_TRACK_M
    assert float(s["FRONT"]["BASEY"]) + K.TIRE_RADIUS_M == pytest.approx(K.CG_HEIGHT_M)

    # Corner springs + ARB reproduce the setup-baseline roll stiffness (N*m/deg).
    t = K.FRONT_TRACK_M
    k_roll = (float(s["FRONT"]["SPRING_RATE"]) * t * t / 2 + float(s["ARB"]["FRONT"]) * t * t) * math.pi / 180
    assert k_roll == pytest.approx(K.FRONT_ROLL_STIFFNESS_NM_DEG, rel=0.01)

    # Aero: kr27-01AERO-dec HD downforce split and drag area at 1 m^2 reference.
    front = read_lut(car / "data" / "wing_front_AOA_CL.lut")[0][1]
    rear = read_lut(car / "data" / "wing_rear_AOA_CL.lut")[0][1]
    assert front + rear == pytest.approx(K.AERO_CL_A, rel=1e-3)
    assert front / (front + rear) == pytest.approx(K.AERO_FRONT_FRACTION, rel=1e-3)
    assert read_lut(car / "data" / "wing_body_AOA_CD.lut")[0][1] == pytest.approx(K.AERO_CD_A, rel=1e-3)

    d = read_ini(car / "data" / "drivetrain.ini")
    assert float(d["GEARS"]["FINAL"]) == pytest.approx(K.PRIMARY_REDUCTION * K.FINAL_REDUCTION, rel=1e-4)


@pytest.mark.parametrize("variant", sorted(K.VARIANTS))
def test_power_variants_hit_their_peak_wheel_hp(cars, variant):
    pts = read_lut(cars[variant] / "data" / "power.lut")
    peak_hp = max(rpm * nm * 2 * math.pi / 60 / 745.7 for rpm, nm in pts if rpm <= K.LIMITER_RPM)
    assert peak_hp == pytest.approx(K.VARIANTS[variant]["whp"], rel=0.01)


def test_install_borrows_sound_and_driver_from_the_users_game(tmp_path, monkeypatch):
    ac = tmp_path / "assettocorsa"
    donor = ac / "content" / "cars" / "tatuusfa1"
    (donor / "sfx").mkdir(parents=True)
    (donor / "sfx" / "tatuusfa1.bank").write_bytes(b"BANK")
    (donor / "animations").mkdir()
    (donor / "animations" / "steer.ksanim").write_bytes(b"ANIM")
    (donor / "driver_base_pos.knh").write_bytes(b"KNH")
    (ac / "content" / "sfx").mkdir(parents=True)
    (ac / "content" / "sfx" / "GUIDs.txt").write_text(
        "{a} event:/cars/tatuusfa1/engine_ext\n{b} bank:/tatuusfa1\n{c} event:/cars/other/engine_ext\n")
    (ac / "content" / "driver").mkdir()
    (ac / "content" / "driver" / "driver.kn5").write_bytes(b"K")
    other = ac / "content" / "cars" / "someone_elses_car"
    other.mkdir()
    monkeypatch.setattr(install, "OUT", tmp_path / "build")
    monkeypatch.setattr(sys, "argv", ["install.py", "--ac-root", str(ac)])

    assert install.main() == 0
    car = ac / "content" / "cars" / "ucf_kr27_48hp"
    assert (car / "sfx" / "ucf_kr27_48hp.bank").read_bytes() == b"BANK"
    guids = (car / "sfx" / "GUIDs.txt").read_text()
    assert "event:/cars/ucf_kr27_48hp/engine_ext" in guids and "bank:/ucf_kr27_48hp" in guids
    assert "other" not in guids
    assert read_ini(car / "data" / "driver3d.ini")["MODEL"]["NAME"] == "driver"
    assert (ac / "content" / "cars" / "ucf_kr27_80hp" / f"ucf_kr27_80hp.kn5").exists()
    assert other.exists()  # other cars untouched
