"""Lock the seven OPEN UC2 blades by their pin and slot coordinates.
Units mm. The bending map represents the assembled leaf stack, not a flexible-body solve.
"""

from pathlib import Path
import json
import numpy as np
import trimesh as tr
from shapely.affinity import affine_transform
from shapely.geometry import Point, Polygon
from scipy.optimize import brentq

BASE = Path(__file__).resolve().parent / "S05/iris"


def rotation(a):
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


def refine(v, faces):
    # Split a marked edge on every incident triangle. No cracks at a T-junction.
    for _ in range(14):
        edges = faces[:, [[0, 1], [1, 2], [2, 0]]]
        edges, inv = np.unique(np.sort(edges.reshape(-1, 2), axis=1), axis=0, return_inverse=True)
        endpoints = v[edges]
        middle = endpoints.mean(1)
        dz = np.linalg.norm(endpoints[:, 0, :2] - endpoints[:, 1, :2], axis=-1)
        radius = np.linalg.norm(middle[:, :2], axis=1)
        todo = dz > np.minimum(2.9, 0.245 * radius)
        if not np.any(todo):
            return v, faces
        index = np.full(len(edges), -1, int)
        index[todo] = np.arange(len(v), len(v) + todo.sum())
        v = np.r_[v, middle[todo]]
        idx = index[inv].reshape(-1, 3)
        count = (idx >= 0).sum(1)
        chunks = [faces[count == 0]]
        for k in range(3):
            f = np.roll(faces, -k, axis=1)
            m = np.roll(idx, -k, axis=1)
            for n, iskey in ((1, m[:, 0] >= 0), (2, m[:, 2] < 0)):
                use = (count == n) & iskey
                a, b, c = f[use].T
                i, j, h = m[use].T
                if n == 1:
                    sub = [(a, i, c), (i, b, c)]
                else:
                    sub = [(a, i, c), (i, b, j), (i, j, c)]
                chunks.extend(np.array(tri).T for tri in sub)
        a, b, c = faces[count == 3].T
        i, j, h = idx[count == 3].T
        chunks.extend(np.array(tri).T for tri in ((a, i, h), (b, j, i), (c, h, j), (i, j, h)))
        faces = np.vstack(chunks)
        if len(faces) > 500000:
            raise ValueError(len(faces))
    raise RuntimeError("refinement did not converge")


def fit():
    parts = {}
    for path in sorted(BASE.glob("20*CirAp*.stl")):
        mesh = tr.load(path)
        label = path.stem.split("_")[-2]
        mesh.apply_translation(np.r_[-mesh.bounds.mean(0)[:2], -mesh.bounds[0, 2]])
        parts[label] = mesh

    def sections(part, z):
        sec = parts[part].section([0, 0, 1], [0, 0, z])
        return sorted([Polygon(v[:, :2]) for v in sec.discrete], key=lambda q: -q.area)

    leaf, eye = sections("Leaf", 0.15)
    a = np.array(eye.centroid.coords[0])
    b = np.array(sections("Leaf", 1.0)[0].centroid.coords[0])
    length = np.linalg.norm(b - a)

    def mount(phi):
        pin = 22.75 * rotation(phi)[:, 1]
        stud = np.array([0.0, pin[1] + np.sqrt(length**2 - pin[0] ** 2)])
        angle = np.arctan2(*(stud - pin)[::-1]) - np.arctan2(*(b - a)[::-1])
        R = rotation(angle)
        offset = pin - R @ a
        outline = affine_transform(leaf, [*R.ravel(), *offset])
        return outline, R, offset, pin, stud

    phi = brentq(lambda t: mount(t)[0].distance(Point(0, 0)) - 1.5, 2.65, 2.95)
    profile, R, t, pin, stud = mount(phi)
    guide_slots = sections("Guide", 1.0)[2:]
    pin_circles = sections("Wheel", 1.94)
    gaps = []
    for k in range(7):
        Q = rotation(2 * np.pi * k / 7)
        exact = Point(Q @ stud)
        slot = next(q for q in guide_slots if q.contains(exact))
        gap = slot.exterior.distance(exact) - 1.4
        assert gap > 0.55
        gaps.append(gap)
        axis = Point(rotation(-phi) @ Q @ pin)
        assert min(axis.distance(q.centroid) for q in pin_circles) < 0.02
    wheel = parts["Wheel"]
    q = np.eye(4)
    q[:2, :2] = rotation(phi)
    wheel.apply_transform(q)
    mesh = parts["Leaf"]
    v = mesh.vertices.copy()
    v[:, :2] = v[:, :2] @ R.T + t
    v, tri = refine(v, mesh.faces.copy())
    # A 2.1 mm stack between wheel top and slotted guide. A polar ramp
    # lets adjacent leaves overlap in plan view but clears each 0.30 mm sheet.
    polar = np.arctan2(v[:, 1], v[:, 0])
    pitch = 0.356
    rises = (polar - polar.min()) / (2 * np.pi / 7) * pitch
    z0 = 0.10
    tmin, tmax = float(polar.min()), float(polar.max())
    assert tmax - tmin < 4.1
    v[:, 2] += z0 + rises
    shape = tr.Trimesh(v, tri, process=False)
    assert shape.is_watertight and shape.is_winding_consistent
    # Check interpolation error of the bending field vs the pin-slot solution.
    max_error = 0.0
    for w in ([1 / 3] * 3, [0.5, 0.5, 0], [0.5, 0, 0.5], [0, 0.5, 0.5]):
        center = (v[tri] * np.array(w)[None, :, None]).sum(1)
        err = np.abs(np.arctan2(center[:, 1], center[:, 0]) - polar[tri] @ w)
        max_error = max(max_error, float(err.max() * pitch * 7 / (2 * np.pi)))
    body = v[(v[:, 2] - z0 - rises) < 0.31]
    assert pitch - 0.301 - 2 * max_error > 0.02
    assert v[:, 2].max() < 4.09 and body[:, 2].max() < 2.08
    # Z datum is approximately the middle of the clear bore through the leaves.
    arrangement = {
        "Leaf": (shape, -1.0),
        "Lid": (parts["Lid"], -5.4),
        "Guide": (parts["Guide"], 1.1),
        "Wheel": (wheel, -2.9),
    }
    for key, (m, z) in arrangement.items():
        m.apply_translation([0, 0, z])
        m.export(BASE / (key + ".stl"))
    report = dict(
        open_diameter_mm=2 * profile.distance(Point(0, 0)),
        pin_radius_mm=22.75,
        angle_deg=np.degrees(phi),
        hole_stud_mm=length,
        guide_radius_mm=stud[1],
        guide_lateral_clearances_mm=gaps,
        triangles=len(tri),
        pitch_mm=pitch,
        interpolation_residual_mm=max_error,
        stack_gap_mm=pitch - 0.301 - 2 * max_error,
        max_sheet_height_mm=float(body[:, 2].max()),
        stud_top_mm=float(v[:, 2].max()),
        polar_rad=[tmin, tmax],
    )
    (BASE / "fit.json").write_text(json.dumps(report, indent=2) + "\n")
    print(report)


if __name__ == "__main__":
    fit()
