"""Cover each link's collision meshes with spheres for reach.py's self-collision check.

spheres(urdf, read) -> ({link: [[x, y, z, r], ...]}, {link: [[x, y, z, sphere], ...]}) in each link's frame (m).
Every mesh point lies inside a sphere of its link; the points (one per 5 mm) measure the real gap where spheres overlap.
"""

import math
import xml.etree.ElementTree as ET
from collections.abc import Callable

import numpy as np

VOXEL = 0.005  # point spacing kept for the exact gap (m)
CELL = (0.015, 0.06)  # sphere grid per link (m), an eighth of its size within these: small links (grippers) fit tighter


def _stl(b: bytes) -> np.ndarray:
    # ponytail: binary STL only (what the robot models ship); an ASCII STL raises and its link goes without spheres
    n = int.from_bytes(b[80:84], "little")
    if len(b) < 84 + n * 50:
        raise ValueError("not a binary STL")
    return np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].astype(float)


def _surface(tri: np.ndarray, rng, per_m2=40000) -> np.ndarray:
    """Mesh vertices plus area-weighted samples, so large flat faces are covered too."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    if not area.sum():
        return tri.reshape(-1, 3)
    k = rng.choice(len(tri), size=max(1, int(area.sum() * per_m2)), p=area / area.sum())
    u, v = rng.random((2, len(k)))
    flip = u + v > 1
    u[flip], v[flip] = 1 - u[flip], 1 - v[flip]
    return np.vstack([tri.reshape(-1, 3), a[k] + u[:, None] * (b[k] - a[k]) + v[:, None] * (c[k] - a[k])])


def _shape(geom, rng, per_m2=40000) -> np.ndarray:
    """Points on the surface of a URDF shape that is not a mesh: sphere, cylinder, box, and capsule (radius, length along z)."""
    kind, a = geom.tag, geom.attrib
    count = lambda area: max(60, int(area * per_m2))  # noqa: E731
    ball = lambda n, r: (lambda v: v / np.linalg.norm(v, axis=1)[:, None] * r)(rng.normal(size=(n, 3)))  # noqa: E731
    if kind == "sphere":
        r = float(a["radius"])
        return ball(count(4 * math.pi * r * r), r)
    if kind in ("cylinder", "capsule"):
        r, L = float(a["radius"]), float(a["length"])
        n = count(2 * math.pi * r * L)
        th = rng.uniform(0, 2 * math.pi, n)
        side = np.column_stack([r * np.cos(th), r * np.sin(th), rng.uniform(-L / 2, L / 2, n)])
        if kind == "capsule":  # ponytail: length taken as the straight part between the round ends (the larger reading)
            ends = ball(count(4 * math.pi * r * r), r)
            ends[:, 2] += np.where(ends[:, 2] >= 0, L / 2, -L / 2)
        else:
            m = count(2 * math.pi * r * r)
            rr, th = r * np.sqrt(rng.random(m)), rng.uniform(0, 2 * math.pi, m)
            ends = np.column_stack([rr * np.cos(th), rr * np.sin(th), rng.choice([-L / 2, L / 2], m)])
        return np.vstack([side, ends])
    if kind == "box":
        size = np.array([float(v) for v in a["size"].split()])
        pts = rng.uniform(-0.5, 0.5, (count(2 * (size[0] * size[1] + size[1] * size[2] + size[0] * size[2])), 3))
        areas = np.array([size[1] * size[2], size[0] * size[2], size[0] * size[1]])
        axis = rng.choice(3, len(pts), p=areas / areas.sum())  # the face a point lies on, by its share of the surface
        pts[np.arange(len(pts)), axis] = rng.choice([-0.5, 0.5], len(pts))
        corners = np.array([[x, y, z] for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)])
        return np.vstack([pts, corners]) * size
    raise ValueError(f"a {kind} is not a shape this covers")


def _cover(pts: np.ndarray) -> tuple[list, list]:
    """Spheres over a grid of the link's points, and the points thinned to one per VOXEL with the sphere each lies in
    ([x, y, z, sphere]): the spheres find the near parts fast, the points then measure the real gap there."""
    out, near = [], []
    cell = min(max(float((pts.max(0) - pts.min(0)).max()) / 8, CELL[0]), CELL[1])
    _, inv = np.unique(np.floor(pts / cell).astype(int), axis=0, return_inverse=True)
    inv = inv.ravel()
    for i in range(int(inv.max()) + 1):
        p = pts[inv == i]
        c = (p.min(0) + p.max(0)) / 2
        out.append([*np.round(c, 4), round(float(np.linalg.norm(p - c, axis=1).max()) + 1e-3, 4)])
        _, first = np.unique(np.floor(p / VOXEL).astype(int), axis=0, return_index=True)
        near += [[*np.round(v, 4), i] for v in p[first].tolist()]
    return out, near


def _rpy(r, p, y) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def spheres(urdf: str, read: Callable[[str], bytes], log: Callable[[str], None] = lambda _m: None) -> tuple[dict, dict]:
    """read(path as the URDF names it, e.g. "./meshes/collision/link0.stl") -> the mesh file's bytes; shapes that are not
    meshes (sphere, cylinder, capsule, box) are sampled as they are. A link whose shape cannot be had is left out, and
    said so through log."""
    rng, out, near, skipped = np.random.default_rng(0), {}, {}, []
    for link in ET.fromstring(urdf).iter("link"):
        pts = []
        for col in link.findall("collision"):
            geom = col.find("geometry")
            mesh = col.find("geometry/mesh")
            o = col.find("origin")
            xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()])
            R = _rpy(*[float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()])
            try:
                if mesh is not None and mesh.get("filename"):
                    scale = np.array([float(v) for v in mesh.get("scale", "1 1 1").split()])
                    local = _surface(_stl(read(str(mesh.get("filename")))) * scale, rng)
                else:
                    local = _shape(geom[0], rng)
                pts.append(local @ R.T + xyz)
            except Exception as e:  # noqa: BLE001
                skipped.append(f"{link.get('name')} ({e})")
        if pts:
            out[link.get("name")], near[link.get("name")] = _cover(np.vstack(pts))
    if skipped:
        log("no collision shape for " + ", ".join(skipped))
    return out, near


def _demo() -> None:
    """A 100 mm cube: every corner lies inside a sphere, and the sampled points sit on its surface."""
    import struct
    v = [(x, y, z) for x in (0, .1) for y in (0, .1) for z in (0, .1)]
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = [(q[0], q[1], q[2]) for q in quads] + [(q[0], q[2], q[3]) for q in quads]
    stl = b"\0" * 80 + struct.pack("<I", len(tris)) + b"".join(struct.pack("<12fH", 0, 0, 0, *v[a], *v[b], *v[c], 0) for a, b, c in tris)
    urdf = '<robot><link name="box"><collision><origin xyz="1 0 0" rpy="0 0 1.5707963"/><geometry><mesh filename="box.stl"/></geometry></collision></link><link name="bare"/></robot>'
    s, p = spheres(urdf, lambda _path: stl)
    sp, pt = np.array(s["box"]), np.array(p["box"])
    for c in v:  # the cube turned 90 deg about z, then moved 1 m along x
        w = np.array([1 - c[1], c[0], c[2]])
        assert (np.linalg.norm(sp[:, :3] - w, axis=1) <= sp[:, 3] + 1e-9).any(), w
    assert "bare" not in s and pt[:, 0].min() > 0.89 and pt[:, 0].max() < 1.01
    assert spheres(urdf, lambda _path: b"solid ascii")[0] == {}
    shapes = ('<robot><link name="pill"><collision><origin xyz="0 0 0.5" rpy="0 1.5707963 0"/><geometry><capsule radius="0.1" length="0.2"/></geometry></collision></link>'
              '<link name="can"><collision><geometry><cylinder radius="0.05" length="0.3"/></geometry></collision></link>'
              '<link name="ball"><collision><geometry><sphere radius="0.07"/></geometry></collision></link>'
              '<link name="crate"><collision><geometry><box size="0.2 0.1 0.4"/></geometry></collision></link>'
              '<link name="odd"><collision><geometry><plane/></geometry></collision></link></robot>')
    said = []
    s, p = spheres(shapes, lambda _path: b"", said.append)
    pill = np.array(p["pill"])[:, :3]  # the capsule lies along x after the turn: 0.4 long, 0.2 thick, lifted 0.5
    assert abs(np.ptp(pill[:, 0]) - 0.4) < 0.01 and abs(np.ptp(pill[:, 1]) - 0.2) < 0.01 and abs(pill[:, 2].mean() - 0.5) < 0.01
    assert abs(np.ptp(np.array(p["can"])[:, 2]) - 0.3) < 1e-3 and abs(np.linalg.norm(np.array(p["ball"])[:, :3], axis=1).max() - 0.07) < 1e-3
    assert np.allclose(np.ptp(np.array(p["crate"])[:, :3], axis=0), [0.2, 0.1, 0.4], atol=1e-3)
    assert "odd" not in s and "plane" in said[0]
    print("collision ok")


if __name__ == "__main__":
    _demo()
