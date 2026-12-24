"""Continuous S25 visual centreline interpolated between measured end frames.

Two compliant rigid bodies carry the 112 contact capsules. The line shares
their nodes except for the displayed distribution of the axial deflection.
Loads and the controller use only the solver. All lengths are mm.
"""

import numpy as np

R = 0.90
START, END = "wire/000", "wire/111"
U = np.arange(113) / 112
A = 2 * np.pi * 7 * U
P = np.stack((7.43 * np.cos(A), 7.43 * np.sin(A), 1.3 + 37.4 * U), 1)


def local(j):
    z = P[j + 1] - P[j]
    z /= np.linalg.norm(z)
    x = np.cross((0, 0, 1), z)
    x /= np.linalg.norm(x)
    q = np.column_stack((x, np.cross(z, x), z))
    return (P - (P[j + 1] + P[j]) * 0.5) @ q


ENDS = local(0), local(111)


def centreline(series, details=False):
    # series is (n,2,12) from the actual first and last capsule poses.
    def side(i):
        a = series[:, i, :]
        return a[:, None, :3] + ENDS[i] @ a[:, 3:].reshape(-1, 3, 3).transpose(0, 2, 1)

    lower = side(0)
    diff = side(1) - lower
    # While handling, confine the tiny gravity/sway offset to the seam.
    # Under axial load blend toward a uniform reduction in helix pitch.
    d = np.linalg.norm(diff[:, 64], axis=1)
    a = np.clip((d - 0.030) / 0.150, 0, 1)[:, None]
    a = a * a * (3 - 2 * a)
    w = a * U + (1 - a) * np.clip((112 * U - 63) / 2, 0, 1)
    line = lower + w[:, :, None] * diff
    if not details:
        return line
    residual = np.linalg.norm(diff, axis=2)
    dev = np.maximum((residual * w)[:, :65].max(1), (residual * (1 - w))[:, 64:].max(1))
    return line, dev


def project(rig, finish):
    if getattr(rig, "geometry_audit", False):
        return
    import bpy as b
    from .atelier import s
    from .equipment import WORLD
    from .machining import hideone

    for i in range(112):
        hideone(rig, f"wire/{i:03d}")
    idx = [rig.nodes[k][0] for k in (START, END)]
    xyz = centreline(rig.poses[:, idx]) @ np.asarray(WORLD).T * 0.1
    cu = b.data.curves.new("Continuous coil / S25", "CURVE")
    cu.dimensions = "3D"
    cu.twist_mode = "MINIMUM"
    cu.bevel_depth = 0.1 * R
    cu.bevel_resolution = 6
    cu.use_fill_caps = True
    line = cu.splines.new("POLY")
    line.points.add(112)
    line.use_smooth = True
    col = np.ones((len(xyz), 113, 4))
    col[:, :, :3] = xyz
    for i, pt in enumerate(line.points):
        pt.co = col[0, i]
        rig.cords.append((pt, col[:, i]))
    cu.materials.append(finish)
    obj = b.data.objects.new("Winding / measured ends", cu)
    obj["assembly"] = "compliant"
    obj["display_rest_radius_mm"] = 7.43
    s.collection.objects.link(obj)


def plan(scene, ids, geometry, poses):
    obj = scene.objects["Winding / measured ends"]
    assert obj["assembly"] == "compliant" and not obj.hide_render
    assert np.allclose(np.array(obj.matrix_world), np.eye(4))
    assert abs(10 * obj.data.bevel_depth - R) < 0.00001
    (line,) = obj.data.splines
    assert len(line.points) == 113 and line.type == "POLY"
    indices = {geometry[str(g)]["name"]: j for j, g in enumerate(ids)}
    return line.points, centreline(poses[:, [indices[START], indices[END]]])
