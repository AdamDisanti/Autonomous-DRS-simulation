"""Build the KR27 cars and install them into Assetto Corsa (Windows).

    py scripts\\assetto_corsa\\install.py
    py scripts\\assetto_corsa\\install.py --ac-root "D:\\SteamLibrary\\steamapps\\common\\assettocorsa"

AC needs an FMOD sound bank and a driver pose that this repo can't generate, so they are copied from
a base-game car in YOUR Assetto Corsa install (default: Tatuus FA01, folder tatuusfa1). Nothing
third-party is stored in the repo. Only the ucf_kr27_* folders in content/cars are replaced.
"""
from __future__ import annotations

import argparse
import re
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import kr27 as K  # noqa: E402
from build_car import OUT, build, car_folder  # noqa: E402
from physics import ini  # noqa: E402

DRIVER_MODELS = ("driver", "driver_80", "driver_70", "driver_60", "driver_no_HANS")


def find_ac_root() -> Path | None:
    steam_dirs = [Path(r"C:\Program Files (x86)\Steam"), Path(r"C:\Program Files\Steam")]
    libraries = []
    for steam in steam_dirs:
        vdf = steam / "steamapps" / "libraryfolders.vdf"
        if vdf.exists():
            libraries += [Path(p.replace("\\\\", "\\")) for p in re.findall(r'"path"\s+"([^"]+)"', vdf.read_text(errors="ignore"))]
        libraries.append(steam)
    for lib in libraries:
        ac = lib / "steamapps" / "common" / "assettocorsa"
        if (ac / "content" / "cars").is_dir():
            return ac
    return None


def install_sound(car: Path, ac: Path, donor: str) -> str:
    src = ac / "content" / "cars" / donor / "sfx"
    bank = src / f"{donor}.bank"
    if not bank.exists():
        return f"no sound: {bank} not found (try --sound-donor <another car folder>)"
    guids_file = src / "GUIDs.txt"
    if guids_file.exists():
        lines = guids_file.read_text(errors="ignore").splitlines()
    else:  # Kunos cars keep their GUIDs in the shared content/sfx/GUIDs.txt
        shared = ac / "content" / "sfx" / "GUIDs.txt"
        lines = [ln for ln in shared.read_text(errors="ignore").splitlines()
                 if f"/cars/{donor}/" in ln or ln.rstrip().endswith(f"bank:/{donor}")] if shared.exists() else []
    if not lines:
        return f"no sound: no GUIDs found for {donor}"
    dst = car / "sfx"
    dst.mkdir(exist_ok=True)
    shutil.copyfile(bank, dst / f"{car.name}.bank")
    (dst / "GUIDs.txt").write_text("\n".join(ln.replace(donor, car.name) for ln in lines) + "\n")
    return f"sound from {donor} ({len(lines)} events)"


def install_driver(car: Path, ac: Path, donor: str) -> str:
    donor_dir = ac / "content" / "cars" / donor
    pose, anim = donor_dir / "driver_base_pos.knh", donor_dir / "animations" / "steer.ksanim"
    model = next((m for m in DRIVER_MODELS if (ac / "content" / "driver" / f"{m}.kn5").exists()), None)
    if not (pose.exists() and anim.exists() and model):
        return f"no driver figure (needs {pose.name}, animations/steer.ksanim from {donor} and a content/driver model)"
    shutil.copyfile(pose, car / "driver_base_pos.knh")
    (car / "animations").mkdir(exist_ok=True)
    shutil.copyfile(anim, car / "animations" / "steer.ksanim")
    (car / "data" / "driver3d.ini").write_text(ini([
        ("MODEL", {"NAME": model, "POSITION": (0, 0, 0)}),
        ("STEER_ANIMATION", {"NAME": "steer.ksanim", "LOCK": 360}),
    ], f"Driver pose borrowed from {donor} at install time. Move with POSITION (x left, y up, z forward)."),
        newline="\r\n")
    return f"driver {model}, pose from {donor}"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ac-root", type=Path, help="assettocorsa folder (auto-detected from Steam if omitted)")
    ap.add_argument("--sound-donor", default="tatuusfa1", help="car folder whose engine sound to use")
    ap.add_argument("--driver-donor", default="tatuusfa1", help="car folder whose driver pose to use")
    args = ap.parse_args()

    ac = args.ac_root or find_ac_root()
    if not ac or not (ac / "content" / "cars").is_dir():
        print("Assetto Corsa not found. Pass --ac-root <path to the assettocorsa folder>.")
        return 2

    for variant in sorted(K.VARIANTS):
        built = build(variant, OUT)
        target = ac / "content" / "cars" / car_folder(variant)
        if target.exists():
            shutil.rmtree(target)
        shutil.copytree(built, target)
        print(f"{target}\n  {install_sound(target, ac, args.sound_donor)}\n  {install_driver(target, ac, args.driver_donor)}")
    print("\nDone. In Content Manager: Drive > pick a track > Car: 'UCF Knights Racing KR27'.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
