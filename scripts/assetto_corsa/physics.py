"""Build the Assetto Corsa data/ folder (ini + lut text) for the KR27 from kr27.py.

Conventions used here (checked against working community cars, not an official Kunos spec):
- Suspension hardpoints are relative to the wheel centre: X towards the car centreline, Y up, Z forward.
- aero.ini and colliders.ini positions are relative to the CoG; DRIVEREYES and cameras are relative
  to the model origin (ground, under the CoG).
- power.lut is wheel torque (rpm|Nm); brake MAX_TORQUE * FRONT_SHARE is the torque at each front wheel.
"""
from __future__ import annotations

import math

import kr27 as K

G = 9.81
RHO = 1.225


def _fmt(v) -> str:
    if isinstance(v, float):
        return f"{v:.6g}"
    if isinstance(v, (tuple, list)):
        return ",".join(_fmt(float(x)) for x in v)
    return str(v)


def ini(sections: list[tuple[str, dict]], header_comment: str = "") -> str:
    """KEY=VALUE with no spaces around '=' (AC's setup parser crashes on 'KEY = VALUE')."""
    out = [f"; {line}" for line in header_comment.splitlines()] + ([""] if header_comment else [])
    for name, keys in sections:
        out.append(f"[{name}]")
        out += [f"{k}={_fmt(v)}" for k, v in keys.items()]
        out.append("")
    return "\n".join(out)


def lut(points) -> str:
    return "\n".join(f"{_fmt(float(x))}|{_fmt(float(y))}" for x, y in points) + "\n"


# --------------------------------------------------------------------------------------- geometry
def axle_distances():
    a = (1 - K.FRONT_MASS_FRACTION) * K.WHEELBASE_M  # CoG to front axle
    b = K.FRONT_MASS_FRACTION * K.WHEELBASE_M        # CoG to rear axle
    return a, b


def _intersect(p1, p2, p3, p4):
    """Front-view line intersection (x, y); None when parallel."""
    d = (p1[0] - p2[0]) * (p3[1] - p4[1]) - (p1[1] - p2[1]) * (p3[0] - p4[0])
    if abs(d) < 1e-12:
        return None
    t = ((p1[0] - p3[0]) * (p3[1] - p4[1]) - (p1[1] - p3[1]) * (p3[0] - p4[0])) / d
    return (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))


def roll_center_height(lo_out, lo_in, up_out, up_in, half_track, r):
    ic = _intersect(lo_out, lo_in, up_out, up_in)
    if ic is None:  # parallel arms: RC line is parallel to them through the contact patch
        slope = (lo_in[1] - lo_out[1]) / (lo_in[0] - lo_out[0])
        return slope * half_track
    contact = (0.0, -r)
    slope = (ic[1] - contact[1]) / (ic[0] - contact[0])
    return slope * half_track  # height above ground at the centreline


def dwb_hardpoints(track, kpi_deg, caster_deg, scrub, trail, rc_target, steering_arm, leading):
    """Placeholder double-wishbone geometry that reproduces the known KPI, caster, scrub, trail and
    roll-centre height. Arm lengths and pickup spreads are invented until CAD hardpoints arrive."""
    r = K.TIRE_RADIUS_M
    half = track / 2
    tk, tc = math.tan(math.radians(kpi_deg)), math.tan(math.radians(caster_deg))

    def kingpin(y):
        return scrub + (y + r) * tk, trail - (y + r) * tc

    y_lb, y_ub = -0.100, 0.110          # ball joints inside a 10 in rim
    x_li, x_ui = half - 0.15, half - 0.19  # chassis pickups 150 / 190 mm from the centreline
    y_li = -0.095
    lb, ub = kingpin(y_lb), kingpin(y_ub)

    def rc(y_ui):
        return roll_center_height((lb[0], y_lb), (x_li, y_li), (ub[0], y_ub), (x_ui, y_ui), half, r)

    lo_y, hi_y = 0.0, 0.25               # bisection on the upper inner pickup height
    for _ in range(80):
        mid = (lo_y + hi_y) / 2
        if (rc(mid) - rc_target) * (rc(lo_y) - rc_target) <= 0:
            hi_y = mid
        else:
            lo_y = mid
    y_ui = (lo_y + hi_y) / 2

    y_t = -0.03
    kx, kz = kingpin(y_t)
    tz = kz + steering_arm if leading else kz - steering_arm
    pts = {
        "WBCAR_TOP_FRONT": (x_ui, y_ui, 0.11), "WBCAR_TOP_REAR": (x_ui, y_ui, -0.11),
        "WBCAR_BOTTOM_FRONT": (x_li, y_li, 0.13), "WBCAR_BOTTOM_REAR": (x_li, y_li, -0.13),
        "WBTYRE_TOP": (ub[0], y_ub, ub[1]), "WBTYRE_BOTTOM": (lb[0], y_lb, lb[1]),
        "WBCAR_STEER": (x_li, y_t, tz), "WBTYRE_STEER": (kx + 0.015, y_t, tz),
    }
    return pts, rc(y_ui)


# ------------------------------------------------------------------------------- derived numbers
def derived(whp: float) -> dict:
    a, b = axle_distances()
    m = K.MASS_KG
    m_unsprung = 2 * K.HUB_MASS_FRONT_KG + 2 * K.HUB_MASS_REAR_KG
    m_s = m - m_unsprung

    # Inertia box: AC derives sprung inertia from box dimensions. Match the workbook yaw inertia
    # after taking out the wheels' contribution at the corners.
    i_unsprung = (2 * K.HUB_MASS_FRONT_KG * ((K.FRONT_TRACK_M / 2) ** 2 + a ** 2)
                  + 2 * K.HUB_MASS_REAR_KG * ((K.REAR_TRACK_M / 2) ** 2 + b ** 2))
    i_s = K.YAW_INERTIA_KGM2 - i_unsprung
    box_w = 0.60
    box_l = math.sqrt(12 * i_s / m_s - box_w ** 2)

    # Decoupled heave/roll springs -> AC corner springs + anti-roll bars.
    # Corner wheel rate = half the axle heave rate. Corner springs also resist roll (k t^2 / 2),
    # so the ARB supplies the rest of the axle roll stiffness (ARB moment = k_arb * t^2 * phi).
    mr2 = K.HEAVE_MOTION_RATIO ** 2
    k_f = K.FRONT_HEAVE_SPRING_N_M * mr2 / 2
    k_r = K.REAR_HEAVE_SPRING_N_M * mr2 / 2

    def arb(k_roll_deg, k_corner, t):
        return max(0.0, (k_roll_deg * 180 / math.pi - k_corner * t * t / 2) / (t * t))

    arb_f = arb(K.FRONT_ROLL_STIFFNESS_NM_DEG, k_f, K.FRONT_TRACK_M)
    arb_r = arb(K.REAR_ROLL_STIFFNESS_NM_DEG, k_r, K.REAR_TRACK_M)

    # Dampers: AC corner dampers serve heave and roll; average the two per-wheel equivalents.
    rm2 = K.ROLL_MOTION_RATIO ** 2
    damp_slow = (K.DAMPER_LOW_N_S_M * mr2 / 2 + K.DAMPER_LOW_N_S_M * rm2) / 2
    damp_fast = (K.DAMPER_HIGH_HEAVE_N_S_M * mr2 / 2 + K.DAMPER_HIGH_ROLL_N_S_M * rm2) / 2
    damp_knee = K.DAMPER_KNEE_M_S / K.HEAVE_MOTION_RATIO

    # Ride height: rods take up static spring and tire deflection so the car sits at design height.
    load_f = (m * K.FRONT_MASS_FRACTION / 2) * G
    load_r = (m * (1 - K.FRONT_MASS_FRACTION) / 2) * G
    sprung_f = load_f - K.HUB_MASS_FRONT_KG * G
    sprung_r = load_r - K.HUB_MASS_REAR_KG * G
    rod_f = sprung_f / k_f + load_f / K.TIRE_RATE_N_M
    rod_r = sprung_r / k_r + load_r / K.TIRE_RATE_N_M

    # Brakes from the hydraulics at a hard pedal.
    mc_force = K.BRAKE_PEDAL_FORCE_N * K.PEDAL_RATIO
    clamp_area = 2 * math.pi / 4 * K.CALIPER_PISTON_D_M ** 2  # pistons per side
    r_eff = K.DISC_OD_M / 2 - K.PAD_HEIGHT_M / 2

    def wheel_torque(share, mc_d):
        p = mc_force * share / (math.pi / 4 * mc_d ** 2)
        return 2 * K.PAD_MU * p * clamp_area * r_eff

    t_front = wheel_torque(K.BIAS_BAR_FRONT, K.FRONT_MC_D_M)
    t_rear = wheel_torque(1 - K.BIAS_BAR_FRONT, K.REAR_MC_D_M)

    scale = whp / K.CURVE_PEAK_WHP
    return {
        "a": a, "b": b, "box": (box_w, K.SPRUNG_HEIGHT_BOX_M, box_l),
        "k_f": k_f, "k_r": k_r, "arb_f": arb_f, "arb_r": arb_r,
        "damp_slow": damp_slow, "damp_fast": damp_fast, "damp_knee": damp_knee,
        "rod_f": rod_f, "rod_r": rod_r,
        "brake_max_torque": t_front + t_rear, "brake_front_share": t_front / (t_front + t_rear),
        "torque_scale": scale, "final": K.PRIMARY_REDUCTION * K.FINAL_REDUCTION,
    }


def torque_points(scale: float):
    lead = [(0, 20.0), (1000, 28.0), (2000, 36.0)]
    tail = [(12000, 42.0), (12500, 40.0), (13000, 30.0)]
    return [(rpm, round(nm * scale, 3)) for rpm, nm in lead + K.TORQUE_CURVE + tail]


def top_speed_kmh(scale: float) -> float:
    d = derived(K.CURVE_PEAK_WHP * scale)
    ratio = K.GEARS[-1] * d["final"]
    pts = torque_points(scale)

    def torque(rpm):
        for (r0, t0), (r1, t1) in zip(pts, pts[1:]):
            if r0 <= rpm <= r1:
                return t0 + (t1 - t0) * (rpm - r0) / (r1 - r0)
        return 0.0

    v = 1.0
    while v < 80:
        rpm = v / K.TIRE_RADIUS_M * ratio * 60 / (2 * math.pi)
        if rpm > K.LIMITER_RPM:
            break
        drive = torque(rpm) * ratio / K.TIRE_RADIUS_M
        if drive < 0.5 * RHO * K.AERO_CD_A * v * v:
            break
        v += 0.05
    return v * 3.6


# ----------------------------------------------------------------------------------------- files
def data_files(variant: str, screen_name: str) -> dict[str, str]:
    whp = K.VARIANTS[variant]["whp"]
    d = derived(whp)
    a, b = d["a"], d["b"]
    r = K.TIRE_RADIUS_M
    head = (f"KR27 driver-training car, {variant} ({whp} whp), generated by scripts/assetto_corsa/build_car.py.\n"
            "Do not hand-edit: change kr27.py / physics.py and rebuild. Simulation only, not validated.")
    files: dict[str, str] = {}

    files["car.ini"] = ini([
        ("HEADER", {"VERSION": 2}),
        ("INFO", {"SCREEN_NAME": screen_name, "SHORT_NAME": "KR27"}),
        ("BASIC", {"GRAPHICS_OFFSET": (0, -K.CG_HEIGHT_M, 0), "GRAPHICS_PITCH_ROTATION": 0.0,
                   "TOTALMASS": K.MASS_KG, "INERTIA": d["box"]}),
        ("GRAPHICS", {"DRIVEREYES": (0, 0.88, -0.05), "ONBOARD_EXPOSURE": 30, "OUTBOARD_EXPOSURE": 30,
                      "ON_BOARD_PITCH_ANGLE": -3.0, "BUMPER_CAMERA_POS": (0, 0.30, 1.20),
                      "BONNET_CAMERA_POS": (0, 0.62, 0.55), "MIRROR_POSITION": (0, 0.80, 0.30),
                      "SHAKE_MUL": 1.0, "USE_ANIMATED_SUSPENSIONS": 0, "FUEL_LIGHT_MIN_LITERS": 1,
                      "BUMPER_CAMERA_PITCH": -2, "BONNET_CAMERA_PITCH": 0, "CHASE_CAMERA_PITCH": 0}),
        ("CONTROLS", {"FFMULT": 2.0, "STEER_ASSIST": 1.0, "STEER_LOCK": K.STEER_LOCK_DEG,
                      "STEER_RATIO": round(K.STEER_RATIO, 3),
                      # Rack travel per road-wheel degree = steering arm * pi/180; positive = tie rod ahead of axle.
                      "LINEAR_STEER_ROD_RATIO": round(K.STEERING_ARM_M * math.pi / 180, 6)}),
        ("FUEL", {"CONSUMPTION": 0.0006, "FUEL": K.FUEL_L, "MAX_FUEL": K.MAX_FUEL_L}),
        ("FUELTANK", {"POSITION": (0, -0.05, -0.25)}),
        ("RIDE", {"PICKUP_FRONT_HEIGHT": -(K.CG_HEIGHT_M - K.RIDE_HEIGHT_M),
                  "PICKUP_REAR_HEIGHT": -(K.CG_HEIGHT_M - K.RIDE_HEIGHT_M)}),
        ("PIT_STOP", {"TYRE_CHANGE_TIME_SEC": 10, "FUEL_LITER_TIME_SEC": 1, "BODY_REPAIR_TIME_SEC": 10,
                      "ENGINE_REPAIR_TIME_SEC": 2, "SUSP_REPAIR_TIME_SEC": 10}),
    ], head)

    def axle(track, hub, k, rod, pts):
        return {
            "TYPE": "DWB", "BASEY": round(K.CG_HEIGHT_M - r, 4), "TRACK": track, "ROD_LENGTH": round(rod, 4),
            "HUB_MASS": hub, **{n: tuple(round(c, 4) for c in p) for n, p in pts.items()},
            "TOE_OUT": 0.0, "STATIC_CAMBER": K.STATIC_CAMBER_DEG,
            "SPRING_RATE": round(k), "PROGRESSIVE_SPRING_RATE": 0, "BUMP_STOP_RATE": 150000,
            "BUMPSTOP_UP": 0.035, "BUMPSTOP_DN": 0.035, "PACKER_RANGE": 0,
            "DAMP_BUMP": round(d["damp_slow"]), "DAMP_FAST_BUMP": round(d["damp_fast"]),
            "DAMP_FAST_BUMPTHRESHOLD": round(d["damp_knee"], 4),
            "DAMP_REBOUND": round(d["damp_slow"]), "DAMP_FAST_REBOUND": round(d["damp_fast"]),
            "DAMP_FAST_REBOUNDTHRESHOLD": round(d["damp_knee"], 4),
        }

    front_pts, _ = dwb_hardpoints(K.FRONT_TRACK_M, K.FRONT_KPI_DEG, K.FRONT_CASTER_DEG, K.FRONT_SCRUB_M,
                                  K.FRONT_TRAIL_M, K.FRONT_ROLL_CENTER_M, K.STEERING_ARM_M, leading=True)
    rear_pts, _ = dwb_hardpoints(K.REAR_TRACK_M, 6.0, 0.0, 0.01, 0.0, K.REAR_ROLL_CENTER_M, 0.07, leading=False)
    files["suspensions.ini"] = ini([
        ("HEADER", {"VERSION": 1}),
        ("BASIC", {"WHEELBASE": K.WHEELBASE_M, "CG_LOCATION": K.FRONT_MASS_FRACTION}),
        ("ARB", {"FRONT": round(d["arb_f"] / 500) * 500, "REAR": round(d["arb_r"] / 500) * 500}),
        ("FRONT", axle(K.FRONT_TRACK_M, K.HUB_MASS_FRONT_KG, d["k_f"], d["rod_f"], front_pts)),
        ("REAR", axle(K.REAR_TRACK_M, K.HUB_MASS_REAR_KG, d["k_r"], d["rod_r"], rear_pts)),
        ("GRAPHICS_OFFSETS", {k: 0.0 for k in ("WHEEL_LF", "SUSP_LF", "WHEEL_RF", "SUSP_RF",
                                               "WHEEL_LR", "SUSP_LR", "WHEEL_RR", "SUSP_RR")}),
        ("DAMAGE", {"MIN_VELOCITY": 40, "GAIN": 0.0002, "MAX_DAMAGE": 0.03, "DEBUG_LOG": 0}),
    ], head)

    def tyre(name, short):
        return {
            "NAME": name, "SHORT_NAME": short, "WIDTH": K.TIRE_WIDTH_M, "RADIUS": r,
            "RIM_RADIUS": K.RIM_RADIUS_M, "ANGULAR_INERTIA": 0.22, "DAMP": 300, "RATE": K.TIRE_RATE_N_M,
            "DY0": round(K.TIRE_DY_REF, 4), "DY1": -0.05, "DX0": K.TIRE_DX_REF, "DX1": -0.05,
            "WEAR_CURVE": "kr27_lc0_wear.lut", "SPEED_SENSITIVITY": 0.002, "RELAXATION_LENGTH": 0.05,
            "ROLLING_RESISTANCE_0": 5, "ROLLING_RESISTANCE_1": 0.0007, "ROLLING_RESISTANCE_SLIP": 2500,
            "FLEX": 0.0006, "CAMBER_GAIN": 0.12, "DCAMBER_0": 1.2, "DCAMBER_1": -13,
            "FRICTION_LIMIT_ANGLE": K.TIRE_PEAK_SLIP_DEG, "XMU": 0.28,
            "PRESSURE_STATIC": K.TIRE_PRESSURE_PSI, "PRESSURE_SPRING_GAIN": 3500, "PRESSURE_FLEX_GAIN": 0.4,
            "PRESSURE_RR_GAIN": 0.5, "PRESSURE_D_GAIN": 0.006, "PRESSURE_IDEAL": K.TIRE_PRESSURE_PSI + 1,
            "FZ0": K.TIRE_FZ0_N, "LS_EXPY": K.TIRE_LS_EXPY, "LS_EXPX": K.TIRE_LS_EXPX,
            "DX_REF": K.TIRE_DX_REF, "DY_REF": round(K.TIRE_DY_REF, 4), "FLEX_GAIN": 0.03,
            "FALLOFF_LEVEL": 0.85, "FALLOFF_SPEED": 3, "CX_MULT": 1.0, "RADIUS_ANGULAR_K": 0.01,
            "BRAKE_DX_MOD": 0.05,
        }

    thermal = {
        "SURFACE_TRANSFER": 0.02, "PATCH_TRANSFER": 0.00027, "CORE_TRANSFER": 0.0005,
        "INTERNAL_CORE_TRANSFER": 0.004, "FRICTION_K": 0.045, "ROLLING_K": 0.15, "SURFACE_ROLLING_K": 0.9,
        "PERFORMANCE_CURVE": "kr27_lc0_tcurve.lut", "GRAIN_GAMMA": 1.0, "GRAIN_GAIN": 0.0,
        "BLISTER_GAMMA": 1.0, "BLISTER_GAIN": 0.0, "COOL_FACTOR": 2.5,
    }
    files["tyres.ini"] = ini([
        ("HEADER", {"VERSION": 10}),
        ("VIRTUALKM", {"USE_LOAD": 1}),
        ("COMPOUND_DEFAULT", {"INDEX": 0}),
        ("FRONT", tyre("Hoosier LC0 16x7.5-10", "LC0")),
        ("REAR", tyre("Hoosier LC0 16x7.5-10", "LC0")),
        ("THERMAL_FRONT", thermal),
        ("THERMAL_REAR", thermal),
    ], head)
    # FSAE slicks run cool; broad window, peak 50-70 C. PLACEHOLDER shape, no temperature data.
    files["kr27_lc0_tcurve.lut"] = lut([(0, 0.88), (20, 0.93), (35, 0.97), (50, 1.0), (70, 1.0),
                                        (90, 0.97), (110, 0.92), (140, 0.85)])
    files["kr27_lc0_wear.lut"] = lut([(0, 100), (20, 100), (40, 99.5), (80, 98), (120, 96), (200, 92)])

    # Aero: the kr27-01AERO-dec HD map as two downforce points on the axles (exact 48.5% balance at any speed,
    # no pitch/ride-height sensitivity) plus all drag on the body. Area = CHORD * SPAN = 1 m^2,
    # so each LUT value is a CL*A or CD*A share. Positive CL = downforce.
    cl_front = K.AERO_CL_A * K.AERO_FRONT_FRACTION
    cl_rear = K.AERO_CL_A * (1 - K.AERO_FRONT_FRACTION)
    zones = {f"ZONE_{z}_{c}": 0.0 for z in ("FRONT", "REAR", "LEFT", "RIGHT") for c in ("CL", "CD")}

    def wing(name, pos, cl_lut, cd_lut):
        return {"NAME": name, "CHORD": 1.0, "SPAN": 1.0, "POSITION": pos, "LUT_AOA_CL": cl_lut,
                "LUT_AOA_CD": cd_lut, "CL_GAIN": 1.0, "CD_GAIN": 1.0, "ANGLE": 0.0, **zones, "YAW_CL_GAIN": 0.0}

    files["aero.ini"] = ini([
        ("HEADER", {"VERSION": 3}),
        ("WING_0", wing("BODY", (0, 0.20, 0), "wing_body_AOA_CL.lut", "wing_body_AOA_CD.lut")),
        ("WING_1", wing("FRONT", (0, 0.0, a), "wing_front_AOA_CL.lut", "wing_zero.lut")),
        ("WING_2", wing("REAR", (0, 0.0, -b), "wing_rear_AOA_CL.lut", "wing_zero.lut")),
    ], head + f"\nD19 HD: CL*A {K.AERO_CL_A:.3f}, CD*A {K.AERO_CD_A:.3f} m^2, {K.AERO_FRONT_FRACTION:.1%} front.")

    def flat(v):
        return lut([(-90, v), (0, v), (90, v)])

    files["wing_body_AOA_CL.lut"] = flat(0.0)
    files["wing_body_AOA_CD.lut"] = flat(round(K.AERO_CD_A, 4))
    files["wing_front_AOA_CL.lut"] = flat(round(cl_front, 4))
    files["wing_rear_AOA_CL.lut"] = flat(round(cl_rear, 4))
    files["wing_zero.lut"] = flat(0.0)

    files["engine.ini"] = ini([
        ("HEADER", {"VERSION": 1, "POWER_CURVE": "power.lut", "COAST_CURVE": "FROM_COAST_REF"}),
        ("ENGINE_DATA", {"ALTITUDE_SENSITIVITY": 0.1, "INERTIA": K.ENGINE_INERTIA_KGM2,
                         "LIMITER": K.LIMITER_RPM, "LIMITER_HZ": 30, "MINIMUM": K.IDLE_RPM,
                         "DEFAULT_TURBO_ADJUSTMENT": 0}),
        ("COAST_REF", {"RPM": K.LIMITER_RPM, "TORQUE": 18, "NON_LINEARITY": 0}),
        ("COAST_DATA", {"COAST0": 0, "COAST1": 0, "COAST": 0.0}),
        ("DAMAGE", {"TURBO_BOOST_THRESHOLD": 10, "TURBO_DAMAGE_K": 0, "RPM_THRESHOLD": 13500, "RPM_DAMAGE_K": 1}),
    ], head + f"\npower.lut = workbook curve x {d['torque_scale']:.4f} ({whp} whp peak). "
              + K.VARIANTS[variant]["note"])
    files["power.lut"] = lut(torque_points(d["torque_scale"]))

    files["drivetrain.ini"] = ini([
        ("HEADER", {"VERSION": 3}),
        ("TRACTION", {"TYPE": "RWD"}),
        ("GEARS", {"COUNT": len(K.GEARS), "GEAR_R": -3.0,
                   **{f"GEAR_{i + 1}": g for i, g in enumerate(K.GEARS)}, "FINAL": round(d["final"], 4)}),
        ("DIFFERENTIAL", {"POWER": K.DIFF_POWER, "COAST": K.DIFF_COAST, "PRELOAD": K.DIFF_PRELOAD_NM}),
        ("GEARBOX", {"CHANGE_UP_TIME": round(K.SHIFT_TIME_S * 1000), "CHANGE_DN_TIME": round(K.SHIFT_TIME_S * 1000),
                     "AUTO_CUTOFF_TIME": 0, "SUPPORTS_SHIFTER": 0, "VALID_SHIFT_RPM_WINDOW": 2000,
                     "CONTROLS_WINDOW_GAIN": 0.4, "INERTIA": 0.005}),
        ("CLUTCH", {"MAX_TORQUE": 150}),
        ("AUTOCLUTCH", {"UPSHIFT_PROFILE": "NONE", "DOWNSHIFT_PROFILE": "NONE", "USE_ON_CHANGES": 0,
                        "MIN_RPM": 3000, "MAX_RPM": 5000, "FORCED_ON": 0}),
        ("AUTOBLIP", {"ELECTRONIC": 0, "POINT_0": 10, "POINT_1": 150, "POINT_2": 250, "LEVEL": 0.7}),
        ("AUTO_SHIFTER", {"UP": 12000, "DOWN": 6500, "SLIP_THRESHOLD": 0.95, "GAS_CUTOFF_TIME": 0.1}),
        ("DOWNSHIFT_PROTECTION", {"ACTIVE": 1, "OVERREV": 500, "LOCK_N": 1}),
        ("DAMAGE", {"RPM_WINDOW_K": 100}),
    ], head + f"\nFINAL = primary {K.PRIMARY_REDUCTION} x final {K.FINAL_REDUCTION}.")

    files["brakes.ini"] = ini([
        ("HEADER", {"VERSION": 1}),
        ("DATA", {"MAX_TORQUE": round(d["brake_max_torque"]), "FRONT_SHARE": round(d["brake_front_share"], 3),
                  "HANDBRAKE_TORQUE": 0, "COCKPIT_ADJUSTABLE": 1, "ADJUST_STEP": 0.5}),
    ], head + f"\nHydraulics at {K.BRAKE_PEDAL_FORCE_N:.0f} N pedal (PLACEHOLDER): balance bar {K.BIAS_BAR_FRONT:.0%} front,"
              f" MCs {K.FRONT_MC_D_M * 1000:.2f}/{K.REAR_MC_D_M * 1000:.2f} mm -> wheel torque share.")

    files["electronics.ini"] = ini([
        ("ABS", {"SLIP_RATIO_LIMIT": 0.15, "CURVE": "", "PRESENT": 0, "ACTIVE": 0, "RATE_HZ": 0}),
        ("TRACTION_CONTROL", {"SLIP_RATIO_LIMIT": 0.15, "CURVE": "", "PRESENT": 0, "ACTIVE": 0,
                              "RATE_HZ": 0, "MIN_SPEED_KMH": 0}),
    ], head + "\nThe car has no ABS or traction control.")

    def setup_item(name, label, lo, hi, step, x, y, tab="GENERIC", help_id=""):
        return (name, {"SHOW_CLICKS": 0, "TAB": tab, "NAME": label, "MIN": lo, "MAX": hi, "STEP": step,
                       "POS_X": x, "POS_Y": y, "HELP": help_id or f"HELP_{name}"})

    files["setup.ini"] = ini([
        ("DISPLAY_METHOD", {"SHOW_CLICKS": 0}),
        ("GEARS", {"USE_GEARSET": 0}),
        setup_item("PRESSURE_LF", "Pressure LF", 8, 16, 1, 0, 0, "TYRES", "HELP_LF_PRESSURE"),
        setup_item("PRESSURE_RF", "Pressure RF", 8, 16, 1, 1, 0, "TYRES", "HELP_RF_PRESSURE"),
        setup_item("PRESSURE_LR", "Pressure LR", 8, 16, 1, 0, 1, "TYRES", "HELP_LR_PRESSURE"),
        setup_item("PRESSURE_RR", "Pressure RR", 8, 16, 1, 1, 1, "TYRES", "HELP_RR_PRESSURE"),
        setup_item("FUEL", "Fuel", 1, int(K.MAX_FUEL_L), 1, 0.5, 0, help_id="HELP_FUEL"),
        setup_item("FRONT_BIAS", "Brake bias", 55, 85, 1, 0.5, 1, help_id="HELP_FRONT_BIAS"),
        setup_item("ARB_FRONT", "ARB front", 0, 20000, 500, 0, 2, help_id="HELP_ARB_FRONT"),
        setup_item("ARB_REAR", "ARB rear", 0, 20000, 500, 1, 2, help_id="HELP_ARB_REAR"),
    ])

    files["ai.ini"] = ini([
        ("HEADER", {"VERSION": 4}),
        ("GEARS", {"UP": 11800, "DOWN": 6000, "SLIP_THRESHOLD": 1.05, "GAS_CUTOFF_TIME": 0.1}),
        ("PEDALS", {"GASGAIN": 3.0, "BRAKE_HINT": 1.0, "TRAIL_HINT": 0.7}),
        ("STEER", {"STEER_GAIN": 1.0}),
        ("LOOKAHEAD", {"BASE": 12, "SPEED_GAIN": 0.12, "GAS_BRAKE_LOOKAHEAD": 8}),
        ("ULTRA_GRIP", {"VALUE": 1.0}),
        ("PHYSICS_HINTS", {"AERO_HINT": 1.0}),
        ("TYRES", {"HINT": 1.0}),
        ("UNDERSTEER", {"HINT": 1.0}),
        ("DRAG", {"SLIP_RATIO_LIMIT": 5}),
    ])

    files["sounds.ini"] = ini([
        ("ENGINE", {"POSITION": "rear"}),
        ("SKIDS", {"ENTRY_POINT": 0.35, "MIX_VOLUME": 0.6, "PITCH_BASE": 0.7, "PITCH_GAIN": 0.25, "DISTANCE_SCALE": 15}),
        ("WIND", {"SPEED_GAIN_0": 0, "SPEED_GAIN_1": 0.0002, "VOLUME_GAIN": 0.3, "PITCH_REFERENCE": 30,
                  "PITCH_GAIN": 0.3, "DISTANCE_SCALE": 2}),
        ("TYRE_ROLLING", {"SPEED_GAIN_0": 0.0015, "SPEED_GAIN_1": 0.0001, "VOLUME_GAIN": 0.3,
                          "PITCH_REFERENCE": 45, "PITCH_GAIN": 0.2, "DISTANCE_SCALE": 5}),
        ("BACKFIRE", {"MAXGAS": 0.4, "MINRPM": 6000, "MAXRPM": 12500, "TRIGGERGAS": 0.8,
                      "VOLUME_IN": 0.5, "VOLUME_OUT": 1.0, "VOLUME_SCALE_OUT": 4}),
        ("BODY_WORK", {"MIN": 0.1, "GAIN": 1}),
    ])

    files["colliders.ini"] = ini([
        # Body box relative to the CoG; bottom 60 mm above the ground so it never drags.
        ("COLLIDER_0", {"CENTRE": (0, 0.33 - K.CG_HEIGHT_M, 0.25), "SIZE": (0.70, 0.54, 2.60), "GROUND_ENABLE": 1}),
    ])
    files["lods.ini"] = ini([("LOD_0", {"FILE": "__KN5__", "IN": 0, "OUT": 1000})])
    files["cameras.ini"] = ini([
        ("CAMERA_0", {"POSITION": (0, 1.15, -0.30), "FORWARD": _unit((0, -0.12, 1)), "UP": _unit((0, 1, 0.12)),
                      "FOV": 60, "EXPOSURE": 30, "EXTERNAL_SOUND": 1}),
        ("CAMERA_1", {"POSITION": (0.45, 0.45, 0.10), "FORWARD": _unit((-0.05, -0.08, 1)),
                      "UP": _unit((0, 1, 0.08)), "FOV": 60, "EXPOSURE": 30, "EXTERNAL_SOUND": 1}),
        ("CAMERA_2", {"POSITION": (0, 1.20, -1.30), "FORWARD": _unit((0, -0.25, -1)), "UP": _unit((0, 1, -0.25)),
                      "FOV": 60, "EXPOSURE": 30, "EXTERNAL_SOUND": 1}),
    ])
    files["dash_cam.ini"] = ini([("DASH_CAM", {"POS": (0, 0.70, 0.30), "EXP": 30})])
    files["escmode.ini"] = ini([("SETTINGS", {"POSITION": (0, 1.2, 2.8), "FOV": 45})])
    files["ambient_shadows.ini"] = ini([("SETTINGS", {"WIDTH": 1.45, "LENGTH": 2.95})])
    return files


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(round(x / n, 5) for x in v)
