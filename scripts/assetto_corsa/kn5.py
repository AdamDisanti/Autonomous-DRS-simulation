"""Minimal writer (and reader, for tests) for Assetto Corsa .kn5 model files.

Unencrypted kn5 version 5, as written by the community Blender exporter
(github.com/moppius/blender-assetto-corsa-tools): magic b"sc6969", uint version,
then textures, materials and a node tree. Little-endian throughout.

AC model space: +X = car left, +Y = up, +Z = forward, metres, origin on the ground.
Dummy transforms are 4x4 row-vector matrices (translation in floats 12..14).
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

MAGIC = b"sc6969"
VERSION = 5
NODE_DUMMY, NODE_MESH = 1, 2
MAX_VERTICES = 65535


@dataclass
class Material:
    name: str
    shader: str = "ksPerPixel"
    texture: str | None = None  # bound to txDiffuse
    properties: dict[str, float] = field(default_factory=lambda: {
        "ksAmbient": 0.45, "ksDiffuse": 0.55, "ksSpecular": 0.15, "ksSpecularEXP": 30.0, "ksAlphaRef": 0.0,
    })


@dataclass
class Mesh:
    name: str
    material: str
    positions: list[tuple[float, float, float]] = field(default_factory=list)
    normals: list[tuple[float, float, float]] = field(default_factory=list)
    uvs: list[tuple[float, float]] = field(default_factory=list)
    indices: list[int] = field(default_factory=list)
    cast_shadows: bool = True

    def add_triangle(self, a, b, c, double_sided: bool = True):
        """Flat-shaded triangle, counter-clockwise seen from the side the normal points to.
        Placeholder geometry is emitted double-sided so a winding mistake can't make it invisible."""
        n = _normal(a, b, c)
        for face, nn in (((a, b, c), n), ((a, c, b), tuple(-x for x in n))) if double_sided else (((a, b, c), n),):
            base = len(self.positions)
            for p in face:
                self.positions.append(tuple(p))
                self.normals.append(nn)
                self.uvs.append((p[0] + p[2], p[1]))
            self.indices += [base, base + 1, base + 2]

    def add_quad(self, a, b, c, d, double_sided: bool = True):
        self.add_triangle(a, b, c, double_sided)
        self.add_triangle(a, c, d, double_sided)


@dataclass
class Node:
    name: str
    translation: tuple[float, float, float] = (0.0, 0.0, 0.0)
    children: list["Node | Mesh"] = field(default_factory=list)


def _normal(a, b, c):
    u = [b[i] - a[i] for i in range(3)]
    v = [c[i] - a[i] for i in range(3)]
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    length = math.sqrt(sum(x * x for x in n)) or 1.0
    return tuple(x / length for x in n)


class _Writer:
    def __init__(self):
        self.parts: list[bytes] = []

    def raw(self, b: bytes): self.parts.append(b)
    def u32(self, v: int): self.parts.append(struct.pack("<I", v))
    def i32(self, v: int): self.parts.append(struct.pack("<i", v))
    def u8(self, v: int): self.parts.append(struct.pack("<B", v))
    def flag(self, v: bool): self.parts.append(struct.pack("<?", v))
    def f32(self, *v: float): self.parts.append(struct.pack(f"<{len(v)}f", *v))

    def string(self, s: str):
        b = s.encode("utf-8")
        self.u32(len(b))
        self.raw(b)


def write_kn5(path, root: Node, materials: list[Material], textures: dict[str, bytes]):
    """textures: name -> PNG/DDS bytes. Every Material.texture must be a key of textures."""
    w = _Writer()
    w.raw(MAGIC)
    w.u32(VERSION)

    w.i32(len(textures))
    for name, blob in textures.items():
        w.i32(1)  # active
        w.string(name)
        w.u32(len(blob))
        w.raw(blob)

    mat_index = {m.name: i for i, m in enumerate(materials)}
    w.i32(len(materials))
    for m in materials:
        w.string(m.name)
        w.string(m.shader)
        w.u8(0)          # alpha blend: opaque
        w.flag(False)    # alpha tested
        w.i32(0)         # depth mode: normal
        w.u32(len(m.properties))
        for pname, value in m.properties.items():
            w.string(pname)
            w.f32(value)
            w.f32(0, 0)
            w.f32(0, 0, 0)
            w.f32(0, 0, 0, 0)
        maps = {"txDiffuse": m.texture} if m.texture else {}
        w.u32(len(maps))
        for slot, (input_name, tex) in enumerate(maps.items()):
            if tex not in textures:
                raise ValueError(f"material {m.name} uses missing texture {tex}")
            w.string(input_name)
            w.u32(slot)
            w.string(tex)

    def node(n: Node | Mesh):
        if isinstance(n, Mesh):
            if len(n.positions) > MAX_VERTICES:
                raise ValueError(f"mesh {n.name} has {len(n.positions)} vertices (max {MAX_VERTICES})")
            w.u32(NODE_MESH)
            w.string(n.name)
            w.u32(0)
            w.flag(True)                 # active
            w.flag(n.cast_shadows)
            w.flag(True)                 # visible
            w.flag(False)                # transparent
            w.u32(len(n.positions))
            for p, nn, uv in zip(n.positions, n.normals, n.uvs):
                tangent = _tangent(nn)
                w.f32(*p, *nn, *uv, *tangent)
            w.u32(len(n.indices))
            w.raw(struct.pack(f"<{len(n.indices)}H", *n.indices))
            w.u32(mat_index[n.material])
            w.u32(0)                     # layer
            w.f32(0.0, 0.0)              # lod in / out (0 = always)
            center, radius = _bounds(n.positions)
            w.f32(*center, radius)
            w.flag(True)                 # renderable
            return
        w.u32(NODE_DUMMY)
        w.string(n.name)
        w.u32(len(n.children))
        w.flag(True)
        tx, ty, tz = n.translation
        w.f32(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, tx, ty, tz, 1)
        for child in n.children:
            node(child)

    node(root)
    data = b"".join(w.parts)
    with open(path, "wb") as f:
        f.write(data)
    return len(data)


def _tangent(n):
    # Any unit vector perpendicular to the normal; the placeholder has no normal maps.
    ref = (0.0, 1.0, 0.0) if abs(n[1]) < 0.9 else (1.0, 0.0, 0.0)
    t = (ref[1] * n[2] - ref[2] * n[1], ref[2] * n[0] - ref[0] * n[2], ref[0] * n[1] - ref[1] * n[0])
    length = math.sqrt(sum(x * x for x in t)) or 1.0
    return tuple(x / length for x in t)


def _bounds(points):
    lo = [min(p[i] for p in points) for i in range(3)]
    hi = [max(p[i] for p in points) for i in range(3)]
    center = tuple((lo[i] + hi[i]) / 2 for i in range(3))
    radius = max(math.dist(center, p) for p in points)
    return center, radius


def read_kn5(path) -> dict:
    """Parse a kn5 written by write_kn5 (or any unencrypted v5 file). Returns textures,
    materials and a flat node list [(depth, class, name, translation_or_vertex_count)]."""
    data = open(path, "rb").read()
    pos = 0

    def take(fmt):
        nonlocal pos
        vals = struct.unpack_from("<" + fmt, data, pos)
        pos += struct.calcsize("<" + fmt)
        return vals if len(vals) > 1 else vals[0]

    def string():
        nonlocal pos
        n = take("I")
        s = data[pos:pos + n].decode("utf-8")
        pos += n
        return s

    if data[:6] != MAGIC:
        raise ValueError("not a kn5 file")
    pos = 6
    version = take("I")
    if version > 5:
        take("I")
    textures = {}
    for _ in range(take("i")):
        take("i")
        name = string()
        n = take("I")
        textures[name] = data[pos:pos + n]
        pos += n
    materials = []
    for _ in range(take("i")):
        name, shader = string(), string()
        take("B"); take("?"); take("i")
        props = {}
        for _ in range(take("I")):
            pname = string()
            props[pname] = take("f")
            take("2f"); take("3f"); take("4f")
        maps = {}
        for _ in range(take("I")):
            k = string(); take("I"); maps[k] = string()
        materials.append({"name": name, "shader": shader, "properties": props, "maps": maps})

    nodes = []

    def node(depth):
        nonlocal pos
        cls = take("I")
        name = string()
        n_children = take("I")
        take("?")
        if cls == NODE_DUMMY:
            m = take("16f")
            nodes.append((depth, cls, name, m[12:15]))
        else:
            take("?"); take("?"); take("?")
            nv = take("I")
            pos += nv * 44
            ni = take("I")
            indices = struct.unpack_from(f"<{ni}H", data, pos)
            pos += ni * 2
            if indices and max(indices) >= nv:
                raise ValueError(f"mesh {name}: index out of range")
            mat = take("I")
            if mat >= len(materials):
                raise ValueError(f"mesh {name}: material {mat} out of range")
            take("I"); take("2f"); take("4f"); take("?")
            nodes.append((depth, cls, name, nv))
        for _ in range(n_children):
            node(depth + 1)

    node(0)
    if pos != len(data):
        raise ValueError(f"{len(data) - pos} trailing bytes")
    return {"version": version, "textures": textures, "materials": materials, "nodes": nodes}
