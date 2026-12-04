"""KR27 numbers for the Assetto Corsa driver-training car, with where each one came from.

Sources (local, gitignored): car_data/vehicle/setup/QuasiNutsack_Vehicle_Template.xlsx ("workbook"),
car_data/vehicle/setup/kr27_setup_baseline.json ("setup baseline"), docs/decisions.md kr27-01AERO-dec (aero),
the 2026-07-13 Lot D MoTeC log ("log") and the LC0 tire data ("TTC"; licensed to the team, only
the fitted numbers below are kept). PLACEHOLDER marks a guess with no team source yet.

Closed-wing (HD) aero only: no DRS, no actuator mass (team request 2026-11-11).
"""
from __future__ import annotations

# --- mass and layout ----------------------------------------------------------------------------
MASS_KG = 293.2                  # workbook: vehicle plus driver
FRONT_MASS_FRACTION = 0.43       # workbook / setup baseline
WHEELBASE_M = 1.5748             # workbook
CG_HEIGHT_M = 0.236              # workbook
FRONT_TRACK_M = 1.207            # workbook
REAR_TRACK_M = 1.170             # workbook
YAW_INERTIA_KGM2 = 86.97         # workbook ("approximation is okay for early design sweeps")
HUB_MASS_FRONT_KG = 9.5          # PLACEHOLDER unsprung mass per corner (wheel, tire, upright, brake)
HUB_MASS_REAR_KG = 10.0          # PLACEHOLDER
SPRUNG_HEIGHT_BOX_M = 0.45       # PLACEHOLDER height of the inertia box (sets roll/pitch inertia)

# --- steering (2026-10-12 measurement) ------------------------------------------------------------
STEER_LOCK_DEG = 130.0           # steering wheel, centre to lock
STEER_RATIO = 4.619488858024068  # steering wheel deg / road wheel deg
STEERING_ARM_M = 2.55 * 0.0254   # workbook "Pitman Arm Length" (tie-rod lever about the kingpin)

# --- suspension (setup baseline / workbook; KR25-derived springs and dampers) ---------------------
FRONT_HEAVE_SPRING_N_M = 70051.0
REAR_HEAVE_SPRING_N_M = 87563.0
HEAVE_MOTION_RATIO = 1.22        # axle heave rate = spring * MR^2
FRONT_ROLL_STIFFNESS_NM_DEG = 883.347
REAR_ROLL_STIFFNESS_NM_DEG = 899.185
DAMPER_LOW_N_S_M = 5800.0        # Ohlins TTX25 C12/R12, low speed (all eight adjusters)
DAMPER_HIGH_HEAVE_N_S_M = 1100.0
DAMPER_HIGH_ROLL_N_S_M = 1800.0
DAMPER_KNEE_M_S = 0.025          # at the damper
ROLL_MOTION_RATIO = 1.15
STATIC_CAMBER_DEG = -1.1         # front and rear
FRONT_KPI_DEG = 9.9              # KR25 suspension deck
FRONT_CASTER_DEG = 3.6
FRONT_SCRUB_M = 0.325 * 0.0254
FRONT_TRAIL_M = 0.13 * 0.0254
FRONT_ROLL_CENTER_M = 0.4 * 0.0254
REAR_ROLL_CENTER_M = 0.6 * 0.0254
RIDE_HEIGHT_M = 0.030            # workbook aero reference ride height

# --- tires: Hoosier LC0 16.0x7.5-10, 12 psi -------------------------------------------------------
TIRE_RADIUS_M = 0.2032           # 16.0 in diameter
RIM_RADIUS_M = 0.127             # 10 in rim
TIRE_WIDTH_M = 0.19              # PLACEHOLDER tread width for a 7.5 in section
TIRE_FZ0_N = 720.0               # static corner load, 293.2 kg / 4
# TTC (12 psi, 0 deg inclination) peak Fy/Fz: about 3.1 at 400 N, 2.6 at 700 N, 2.5 at 1100 N.
# Power-law fit: mu = 2.65 * (Fz / 720 N) ** (0.795 - 1). The team's on-track calibration scales
# TTC lateral capacity by 0.65 (workbook "Tire Data Lateral Scale"), giving 1.72 at 720 N.
TIRE_DY_REF = 2.65 * 0.65
TIRE_LS_EXPY = 0.795
TIRE_DX_REF = 1.75               # workbook longitudinal mu 1.8 at 719 N; no TTC drive/brake sweep
TIRE_LS_EXPX = 0.82              # PLACEHOLDER, assumed close to lateral
TIRE_PEAK_SLIP_DEG = 9.5         # TTC lateral peaks sit at 10-12 deg on the belt; trimmed for asphalt
TIRE_PRESSURE_PSI = 12.0
TIRE_RATE_N_M = 110000.0         # PLACEHOLDER vertical stiffness, typical 10 in FSAE slick at 12 psi
# Log check: the 2026-07-13 Lot D lap sustained about 1.2-1.3 g lateral and 1.3 g braking (1st/99th
# percentile) at 72 km/h top speed. These tires give roughly 1.5-1.6 g at the limit, which leaves
# room for a driver who wasn't at the limit in a parking lot.

# --- aero: kr27-01AERO-dec high-downforce (closed) map --------------------------------------------------------
AERO_CL_A = 4.01 * 1.102         # 4.419 m^2
AERO_CD_A = 1.55 * 1.102         # 1.708 m^2
AERO_FRONT_FRACTION = 0.485

# --- engine and drivetrain (workbook) ------------------------------------------------------------
# Workbook torque curve, rpm -> Nm. Taken as wheel torque: the lap sim treats it as 80 whp with
# curve-to-wheel efficiency 1, and AC's power.lut has no separate drivetrain loss.
TORQUE_CURVE = [
    (3000, 42.03), (3400, 41.352), (3800, 39.319), (4200, 43.386), (4600, 50.165), (5000, 50.165),
    (5500, 52.199), (6000, 53.555), (6500, 54.233), (7000, 54.233), (7500, 54.233), (8000, 56.605),
    (8500, 58.87), (9000, 57.622), (9500, 56.944), (10000, 56.266), (10500, 54.233), (11000, 49.148),
    (11500, 46.098), (11900, 43.386),
]
CURVE_PEAK_WHP = 80.1            # setup baseline "sourceCurveIntendedPeakWheelPowerHp"
LIMITER_RPM = 12500              # ECU limit in the log (12498) and dyno pull limit
IDLE_RPM = 2500                  # PLACEHOLDER
ENGINE_INERTIA_KGM2 = 0.05       # PLACEHOLDER, 600 cc four-cylinder crank and clutch
PRIMARY_REDUCTION = 1.974
FINAL_REDUCTION = 3.4545
GEARS = [2.69, 2.11, 1.76, 1.52, 1.35, 1.23]
SHIFT_TIME_S = 0.18              # workbook (includes torque interruption)
DIFF_POWER = 0.45                # PLACEHOLDER lock fractions for the 45/60 deg ramp plate diff
DIFF_COAST = 0.25
DIFF_PRELOAD_NM = 20.0

# Two power configurations (team request 2026-11-11).
VARIANTS = {
    "48hp": {"whp": 48.3, "note": "Straight-line log fit (provisional, non-unique); dyno sheet showed 46.2 whp."},
    "80hp": {"whp": 80.1, "note": "Workbook torque curve as entered (lap-sim source curve)."},
}

# --- brakes (workbook hydraulics) ----------------------------------------------------------------
BRAKE_PEDAL_FORCE_N = 800.0      # PLACEHOLDER hard stop
PEDAL_RATIO = 4.43
BIAS_BAR_FRONT = 0.60
FRONT_MC_D_M = 0.015875
REAR_MC_D_M = 0.022225
CALIPER_PISTON_D_M = 0.025       # 4-piston, 2 per side
PAD_MU = 0.4
DISC_OD_M = 0.17526
PAD_HEIGHT_M = 0.007

# --- fuel (PLACEHOLDER) ---------------------------------------------------------------------------
FUEL_L = 6.0
MAX_FUEL_L = 7.0
