# KR27 for Assetto Corsa (driver training)

Two cars, generated from the team's vehicle numbers, closed-wing (high-downforce) aero only:

| Car folder | Name in game | Power |
|---|---|---|
| `ucf_kr27_48hp` | UCF Knights Racing KR27 (48.3 whp) | Straight-line log fit (dyno sheet showed 46.2 whp) |
| `ucf_kr27_80hp` | UCF Knights Racing KR27 (80.1 whp) | Workbook torque curve as entered |

This is a training and fun tool, **not a validated vehicle model**. The 3D model is a placeholder until
the CAD export arrives.

## Install (Windows, needs Assetto Corsa + Content Manager)

```
py scripts\assetto_corsa\install.py
```

This builds both cars and copies them into `assettocorsa\content\cars\`. It finds Steam libraries
automatically; otherwise pass `--ac-root "D:\SteamLibrary\steamapps\common\assettocorsa"`.
Engine sound and the driver figure are borrowed from the base-game Tatuus FA01 in your own install
(`--sound-donor` / `--driver-donor` to pick another car folder). Re-run after any change.

To only build (any OS): `python scripts/assetto_corsa/build_car.py` writes to `build/assetto_corsa/`.
Tests: `pytest tests/test_assetto_corsa.py`.

## Where the numbers come from

All inputs and their sources are in [`kr27.py`](kr27.py); derived values (wheel rates, anti-roll bars,
dampers, brake torque, hardpoints) are calculated in [`physics.py`](physics.py).

| Area | Basis | Confidence |
|---|---|---|
| Mass, CoG, wheelbase, tracks, yaw inertia | Vehicle workbook | Good (inertia is the workbook's estimate) |
| Steering | 2026-10-12 measurement: 130° to lock, 4.62:1 | Good |
| Springs, roll stiffness | Setup baseline (KR25 springs, decoupled heave/roll mapped to corner springs + ARBs) | Medium |
| Dampers | Öhlins TTX25 C12/R12 slopes; one corner damper has to cover heave and roll | Low-medium |
| Aero | kr27-01AERO-dec HD map: CL·A 4.42, CD·A 1.71 m², 48.5 % front; no ride-height or pitch sensitivity | Medium (CFD, not tested) |
| Tires | LC0 TTC lateral fit (μ 2.65 at 720 N, load exponent 0.795) × the team's 0.65 track calibration | Medium lateral, low longitudinal/thermal |
| Engine, gearing | Workbook torque curve and ratios; 48 hp = same curve scaled | Shape good, level is the open question |
| Brakes | Workbook hydraulics at an 800 N pedal: 951 N·m, 74.6 % front | Medium |
| Suspension geometry | **Invented** to match KPI, caster, scrub, trail and roll-centre heights | Placeholder until CAD hardpoints |
| Unsprung mass, tire vertical rate, engine inertia, diff locking | Typical FSAE values | Placeholder |

Cross-check: the 2026-07-13 Lot D log sustained about 1.2–1.3 g lateral and 1.3 g braking. The model
should allow roughly 1.5–1.6 g at the limit.

## First drive: what to check and report back

Nothing here could be run in the game yet (it was built on a Mac), so the first session is a shakedown.
Send `Documents\Assetto Corsa\logs\log.txt` if anything fails.

1. The car loads and shows in the car list (if not, the log names the missing file or key).
2. It sits level on the ground: wheels touching, body not floating or sunk (`GRAPHICS_OFFSET`, `BASEY`, `ROD_LENGTH`).
3. Steering turns the right way, and full lock is about 28–29° at the road wheel (Content Manager's
   steering app). If it's inverted, flip the sign of `LINEAR_STEER_ROD_RATIO`.
4. Downforce pushes down, not up (Aero app). If the car gets lighter with speed, flip the CL LUT sign.
5. Top speed in 6th is about 112 km/h (48 hp) or 114 km/h (80 hp, rev-limited).
6. Drive Lot D-like corners. Does steady cornering top out near 1.5 g and braking near 1.5–1.7 g?
7. If the model looks inside-out or invisible from some angles, tell me (face winding).

## What to export from the CAD (`KR27 Master.SLDASM`)

The assembly file alone isn't enough: it only references the part files. Any one of these works:

1. **Pack and Go** of the master assembly (File → Pack and Go → zip), so all `.SLDPRT` files come along, or
2. **STEP (AP214)** of the whole car in millimetres, plus the origin and axes used.

And from the suspension lead, a **hardpoint table** per corner (car coordinates, stating the origin and
axes): upper and lower wishbone inboard front/rear and outboard ball joints, tie-rod (toe link) inner
and outer, pushrod and rocker points, wheel centre, and static ride height. Corner weights and unsprung
masses would replace the remaining placeholders.

The CAD and the third-party reference car stay out of git (`.gitignore`).
