"""Build the KR27 Assetto Corsa driver-training cars (48 whp and 80 whp, closed-wing aero).

    python scripts/assetto_corsa/build_car.py            # -> build/assetto_corsa/content/cars/
    python scripts/assetto_corsa/install.py              # build + install into Assetto Corsa (Windows)

Each car folder holds a plain data/ folder (no data.acd), a placeholder model and the UI files.
Sound and the driver figure come from a base-game car at install time (install.py), because they
can't be generated. SIMULATION ONLY: not validated against the real car.
"""
from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import kr27 as K  # noqa: E402
from kn5 import write_kn5  # noqa: E402
from model import build_collider, build_model, png  # noqa: E402
from physics import data_files, derived, top_speed_kmh, torque_points  # noqa: E402

OUT = ROOT / "build" / "assetto_corsa" / "content" / "cars"
BRAND = "Knights Racing"


def car_folder(variant: str) -> str:
    return f"ucf_kr27_{variant}"


def screen_name(variant: str) -> str:
    return f"UCF Knights Racing KR27 ({K.VARIANTS[variant]['whp']:g} whp)"


def ui_json(variant: str) -> dict:
    whp = K.VARIANTS[variant]["whp"]
    d = derived(whp)
    pts = [(rpm, nm) for rpm, nm in torque_points(d["torque_scale"]) if 2000 <= rpm <= K.LIMITER_RPM]
    power = [(rpm, nm * rpm * 2 * 3.141592653589793 / 60 / 745.7) for rpm, nm in pts]
    return {
        "name": screen_name(variant),
        "brand": BRAND,
        "description": (
            "UCF Knights Racing KR27 Formula SAE car, closed-wing (high-downforce) configuration, "
            f"{whp:g} wheel hp. {K.VARIANTS[variant]['note']}<br><br>"
            "Driver-training model built from the team's lap-sim inputs (mass, geometry, springs, "
            "dampers, kr27-01AERO-dec aero map, LC0 tire fit, gearing, brake hydraulics). Placeholder 3D model "
            "until the CAD export arrives. Not validated against the real car."
        ),
        "tags": ["#Formula SAE", "rwd", "race", "singleseater", "semiautomatic", "UCF", "KR27"],
        "class": "race",
        "specs": {
            "bhp": f"{whp:g} whp",
            "torque": f"{max(nm for _, nm in pts):.0f} Nm",
            "weight": f"{K.MASS_KG:g} kg",
            "topspeed": f"{top_speed_kmh(d['torque_scale']):.0f} km/h",
            "acceleration": "--",
            "pwratio": f"{K.MASS_KG / whp:.2f} kg/hp",
            "range": 30,
        },
        "torqueCurve": [[str(rpm), f"{nm:.1f}"] for rpm, nm in pts],
        "powerCurve": [[str(rpm), f"{hp:.1f}"] for rpm, hp in power],
        "author": "UCF Knights Racing (generated)",
        "version": "0.1-placeholder",
    }


def build(variant: str, out: Path = OUT) -> Path:
    folder = car_folder(variant)
    car = out / folder
    if car.exists():
        shutil.rmtree(car)
    (car / "data").mkdir(parents=True)

    for name, text in data_files(variant, screen_name(variant)).items():
        (car / "data" / name).write_text(text.replace("__KN5__", f"{folder}.kn5"), encoding="utf-8", newline="\r\n")

    write_kn5(car / f"{folder}.kn5", *build_model())
    write_kn5(car / "collider.kn5", *build_collider())

    (car / "ui").mkdir()
    (car / "ui" / "ui_car.json").write_text(json.dumps(ui_json(variant), indent=2), encoding="utf-8")
    gold, black = (255, 201, 4, 255), (24, 24, 26, 255)

    def badge(x, y):
        dx, dy = x - 63.5, y - 63.5
        rr = dx * dx + dy * dy
        return gold if rr < 60 ** 2 and not (rr < 44 ** 2 and abs(dx) > 10) else (black if rr < 60 ** 2 else (0, 0, 0, 0))

    (car / "ui" / "badge.png").write_bytes(png(128, 128, badge))

    skin = car / "skins" / "knights_black_gold"
    skin.mkdir(parents=True)
    (skin / "ui_skin.json").write_text(json.dumps({
        "skinname": "Knights black and gold", "drivername": "", "country": "USA", "team": BRAND,
        "number": "27", "priority": 1}, indent=2), encoding="utf-8")
    (skin / "livery.png").write_bytes(png(64, 64, lambda x, y: gold if y < 22 else black))
    return car


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--variant", choices=sorted(K.VARIANTS), action="append",
                    help="build only this variant (repeatable; default all)")
    args = ap.parse_args()
    for variant in args.variant or sorted(K.VARIANTS):
        car = build(variant, args.out)
        d = derived(K.VARIANTS[variant]["whp"])
        print(f"{car}\n  top speed ~{top_speed_kmh(d['torque_scale']):.0f} km/h, springs {d['k_f']:.0f}/{d['k_r']:.0f} N/m, "
              f"ARB {d['arb_f']:.0f}/{d['arb_r']:.0f} N/m, brakes {d['brake_max_torque']:.0f} Nm "
              f"({d['brake_front_share']:.1%} front)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
