"""Placeholder KR27 3D model (boxes, lofts and cylinders) until the team exports the CAD.

Built at the real wheelbase, tracks, tire size and CoG position so the physics lines up.
Model space: +X left, +Y up, +Z forward, origin on the ground under the CoG.
Node names AC needs: WHEEL_LF/RF/LR/RR (spinning), SUSP_xx (steers, doesn't spin), STEER_HR.
"""
from __future__ import annotations

import math
import struct
import zlib

import kr27 as K
from kn5 import Material, Mesh, Node
from physics import axle_distances

COLORS = {  # material -> RGB
    "kr27_body": (24, 24, 26),
    "kr27_gold": (255, 201, 4),       # UCF gold
    "kr27_carbon": (45, 45, 48),
    "kr27_tyre": (18, 18, 18),
    "kr27_rim": (170, 172, 176),
    "kr27_metal": (110, 112, 116),
}


def png(width: int, height: int, pixel) -> bytes:
    """RGBA PNG; pixel(x, y) -> (r, g, b, a)."""
    raw = b"".join(b"\x00" + b"".join(bytes(pixel(x, y)) for x in range(width)) for y in range(height))

    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def solid_png(rgb, size=4) -> bytes:
    return png(size, size, lambda x, y: (*rgb, 255))


# --------------------------------------------------------------------------------- primitives
def box(m: Mesh, x0, x1, y0, y1, z0, z1):
    loft(m, [(z0, (x1 - x0) / 2, (x1 - x0) / 2, y0, y1), (z1, (x1 - x0) / 2, (x1 - x0) / 2, y0, y1)],
         cx=(x0 + x1) / 2)


def loft(m: Mesh, sections, cx=0.0):
    """Closed tube through rectangular-ish sections (z, half width at bottom, half width at top,
    y bottom, y top), ordered by z. Ends are capped."""
    rings = []
    for z, wb, wt, yb, yt in sections:
        rings.append([(cx + wb, yb, z), (cx - wb, yb, z), (cx - wt, yt, z), (cx + wt, yt, z)])
    for r0, r1 in zip(rings, rings[1:]):
        for i in range(4):
            j = (i + 1) % 4
            m.add_quad(r0[i], r0[j], r1[j], r1[i])
    m.add_quad(*rings[0])
    m.add_quad(*reversed(rings[-1]))


def slab(m: Mesh, half_span, y_le, z_le, y_te, z_te, thick, cx=0.0):
    """Thin wing element across X from leading edge (y_le, z_le) to trailing edge (y_te, z_te)."""
    x0, x1 = cx - half_span, cx + half_span
    le_lo, le_hi = (y_le - thick / 2, z_le), (y_le + thick / 2, z_le)
    te_lo, te_hi = (y_te - thick / 2, z_te), (y_te + thick / 2, z_te)
    profile = [le_lo, te_lo, te_hi, le_hi]
    a = [(x0, y, z) for y, z in profile]
    b = [(x1, y, z) for y, z in profile]
    for i in range(4):
        j = (i + 1) % 4
        m.add_quad(a[i], a[j], b[j], b[i])
    m.add_quad(*a)
    m.add_quad(*reversed(b))


def strut(m: Mesh, p0, p1, size=0.012):
    """Square bar between two points (suspension arms, hoops)."""
    d = [p1[i] - p0[i] for i in range(3)]
    length = math.sqrt(sum(x * x for x in d))
    d = [x / length for x in d]
    ref = (0, 1, 0) if abs(d[1]) < 0.9 else (1, 0, 0)
    u = _cross(d, ref)
    v = _cross(d, u)
    h = size / 2
    corners = [(+1, +1), (-1, +1), (-1, -1), (+1, -1)]

    def ring(p):
        return [tuple(p[k] + h * (su * u[k] + sv * v[k]) for k in range(3)) for su, sv in corners]

    r0, r1 = ring(p0), ring(p1)
    for i in range(4):
        j = (i + 1) % 4
        m.add_quad(r0[i], r0[j], r1[j], r1[i])
    m.add_quad(*r0)
    m.add_quad(*reversed(r1))


def _cross(a, b):
    c = (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
    n = math.sqrt(sum(x * x for x in c)) or 1.0
    return tuple(x / n for x in c)


def wheel_meshes(tag: str, outboard_sign: float):
    """Tire + rim centred on the WHEEL dummy, axle along X. outboard_sign: +1 left, -1 right."""
    r, rr, hw, seg = K.TIRE_RADIUS_M, K.RIM_RADIUS_M, K.TIRE_WIDTH_M / 2, 32
    tyre, rim = Mesh(f"tyre_{tag}", "kr27_tyre"), Mesh(f"rim_{tag}", "kr27_rim")
    ang = [2 * math.pi * i / seg for i in range(seg)]
    pt = lambda x, rad, a: (x, rad * math.sin(a), rad * math.cos(a))  # noqa: E731
    shoulder = r - 0.02
    for a0, a1 in zip(ang, ang[1:] + ang[:1]):
        tyre.add_quad(pt(-hw, r, a0), pt(-hw, r, a1), pt(hw, r, a1), pt(hw, r, a0))           # tread
        for s in (-1, 1):
            tyre.add_quad(pt(s * hw, r, a0), pt(s * hw, r, a1), pt(s * (hw + 0.008), shoulder, a1),
                          pt(s * (hw + 0.008), shoulder, a0))
            tyre.add_quad(pt(s * (hw + 0.008), shoulder, a0), pt(s * (hw + 0.008), shoulder, a1),
                          pt(s * hw, rr, a1), pt(s * hw, rr, a0))
        # rim barrel and the outboard face (dished in 30 mm)
        rim.add_quad(pt(-hw, rr, a0), pt(-hw, rr, a1), pt(hw, rr, a1), pt(hw, rr, a0))
        face_x = outboard_sign * (hw - 0.03)
        rim.add_triangle((face_x, 0.0, 0.0), pt(face_x, rr, a0), pt(face_x, rr, a1))
    # Spokes so wheel rotation is visible.
    for i in range(5):
        a = 2 * math.pi * i / 5
        strut(rim, (outboard_sign * (hw - 0.025), 0, 0), pt(outboard_sign * (hw - 0.025), rr - 0.005, a), 0.025)
    return [tyre, rim]


# ------------------------------------------------------------------------------------- model
def build_model() -> tuple[Node, list[Material], dict[str, bytes]]:
    a, b = axle_distances()
    r = K.TIRE_RADIUS_M
    corners = {
        "LF": (K.FRONT_TRACK_M / 2, a), "RF": (-K.FRONT_TRACK_M / 2, a),
        "LR": (K.REAR_TRACK_M / 2, -b), "RR": (-K.REAR_TRACK_M / 2, -b),
    }

    body = Mesh("kr27_body", "kr27_body")
    # Chassis/bodywork loft, nose to tail: (z, half width bottom, half width top, y bottom, y top).
    loft(body, [
        (-0.95, 0.16, 0.12, 0.10, 0.38),
        (-0.65, 0.26, 0.20, 0.07, 0.48),
        (-0.25, 0.30, 0.28, 0.05, 0.56),
        (0.05, 0.30, 0.27, 0.05, 0.47),
        (0.45, 0.26, 0.22, 0.05, 0.50),
        (0.85, 0.20, 0.16, 0.06, 0.42),
        (1.25, 0.14, 0.10, 0.07, 0.33),
        (1.55, 0.06, 0.04, 0.10, 0.20),
    ])
    box(body, -0.16, 0.16, 0.47, 0.50, -0.20, 0.35)  # seat back / cockpit floor visual

    gold = Mesh("kr27_gold", "kr27_gold")
    for s in (1, -1):  # sidepods
        box(gold, *sorted((s * 0.30, s * 0.52)), 0.08, 0.38, -0.55, 0.20)
    box(gold, -0.705, -0.695, 0.035, 0.28, 1.25, 1.75)   # front wing endplates
    box(gold, 0.695, 0.705, 0.035, 0.28, 1.25, 1.75)
    box(gold, -0.505, -0.495, 0.55, 1.15, -1.32, -0.78)  # rear wing endplates
    box(gold, 0.495, 0.505, 0.55, 1.15, -1.32, -0.78)

    wings = Mesh("kr27_wings", "kr27_carbon")
    slab(wings, 0.70, 0.06, 1.72, 0.07, 1.30, 0.015)          # front wing main plane
    slab(wings, 0.70, 0.10, 1.40, 0.19, 1.27, 0.012)          # front flap
    slab(wings, 0.50, 0.84, -0.80, 0.80, -1.10, 0.02)         # rear wing main plane
    slab(wings, 0.50, 0.92, -1.05, 1.05, -1.24, 0.012)        # rear flaps (closed / HD)
    slab(wings, 0.50, 1.08, -1.20, 1.12, -1.31, 0.010)

    frame = Mesh("kr27_frame", "kr27_metal")
    for s in (1, -1):
        strut(frame, (s * 0.24, 0.50, -0.25), (s * 0.22, 1.05, -0.28), 0.025)   # main hoop
        strut(frame, (s * 0.20, 0.48, 0.45), (s * 0.18, 0.64, 0.45), 0.02)      # front hoop
        strut(frame, (s * 0.15, 0.40, -0.95), (s * 0.15, 0.84, -0.95), 0.02)    # rear wing pillars
    strut(frame, (0.22, 1.05, -0.28), (-0.22, 1.05, -0.28), 0.025)
    strut(frame, (0.18, 0.64, 0.45), (-0.18, 0.64, 0.45), 0.02)
    # Static wishbones from the chassis towards each upright (visual only; they don't animate).
    for tag, (x, z) in corners.items():
        s = 1 if x > 0 else -1
        inner = s * 0.16
        outer = x - s * 0.06
        for y_in, y_out in ((r - 0.095, r - 0.10), (r + 0.14, r + 0.11)):
            for dz in (0.12, -0.12):
                strut(frame, (inner, y_in, z + dz), (outer, y_out, z), 0.014)
        strut(frame, (inner, r + 0.02, z - 0.05), (outer, r + 0.12, z - 0.02), 0.016)  # pushrod

    root = Node("KR27_PLACEHOLDER", children=[body, gold, wings, frame])
    for tag, (x, z) in corners.items():
        s = 1 if x > 0 else -1
        root.children.append(Node(f"WHEEL_{tag}", (x, r, z), wheel_meshes(tag, s)))
        upright = Mesh(f"upright_{tag}", "kr27_metal")
        box(upright, *sorted((-s * 0.035, -s * 0.07)), -0.11, 0.12, -0.03, 0.03)
        root.children.append(Node(f"SUSP_{tag}", (x, r, z), [upright]))

    steer = Mesh("steering_wheel", "kr27_carbon")
    for i in range(12):
        a0, a1 = 2 * math.pi * i / 12, 2 * math.pi * (i + 1) / 12
        strut(steer, (0.12 * math.cos(a0), 0.08 * math.sin(a0), 0), (0.12 * math.cos(a1), 0.08 * math.sin(a1), 0), 0.02)
    box(steer, -0.05, 0.05, -0.04, 0.04, -0.015, 0.0)
    root.children.append(Node("STEER_HR", (0, 0.58, 0.38), [steer]))

    materials = [Material(name, texture=f"{name}.png") for name in COLORS]
    textures = {f"{name}.png": solid_png(rgb) for name, rgb in COLORS.items()}
    return root, materials, textures


def build_collider() -> tuple[Node, list[Material], dict[str, bytes]]:
    """Low-poly hull for car-to-car contact; nothing below 60 mm so it never touches the ground."""
    m = Mesh("collider", "GL", cast_shadows=False)
    loft(m, [
        (-1.25, 0.50, 0.50, 0.06, 0.60),
        (-0.25, 0.55, 0.30, 0.06, 1.05),
        (0.85, 0.65, 0.20, 0.06, 0.45),
        (1.75, 0.70, 0.10, 0.06, 0.25),
    ])
    gl = Material("GL", shader="GL", texture=None, properties={})
    return Node("collider_root", children=[m]), [gl], {}
