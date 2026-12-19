"""Independent spot-footprint audit. Trace individual rays through both actual UC2 irises.

The analytic 2 kHz bound remains in force, including between adjacent sampled azimuths.
This separate check tests the bound with ray/triangle intersections on the installed meshes.
"""

import argparse
import numpy as np
from pathlib import Path
import mujoco as mj
from .skin import reopen
from .verification import ensure
from .benchtest import dump
from .grading import load
from .mirrors import PORTS


def audit(path, n=24):
    b, ep = reopen(path)
    ensure(ep["key"] == "S05" and ep["evaluation"]["pass_task"], "accepted S05 required")
    m, d = b.m, b.d
    scene = b.scene
    mask = np.array([1, 1, 1, 0, 0, 0], np.uint8)
    for name in ("near", "far"):
        for j in range(7):
            g = m.geom(name + "/Leaf" + str(j)).id
            ensure(
                mask[m.geom_group[g]] and m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH, "missing blade"
            )
    az = np.arange(n) * 2 * np.pi / n
    shifts = np.vstack(([0.0, 0.0, 0.0], 0.0005 * np.c_[np.zeros(n), np.sin(az), np.cos(az)]))
    tr = load(path / "measure.npz")
    xy = [tr.index[k] for k in ("near_y", "near_z", "far_y", "far_z")]
    with np.load(path / "dense.npz") as f:
        records = f["q"][-1001:]
    reading = np.vstack([tr.samples[-1000:, xy], tr.endpoint[xy]])
    expected = scene.reflector + [scene.target]
    hit = np.zeros(1, np.int32)
    normal = np.zeros(3)
    mx = np.zeros(2)
    discrepancy = worst = 0.0
    for tick, vector in enumerate(records):
        d.qpos[:] = vector
        mj.mj_fwdPosition(m, d)
        for i, p in enumerate(shifts):
            origin = scene.source + p
            direction = scene.direction.copy()
            for j, goal in enumerate(expected):
                length = mj.mj_ray(m, d, origin, direction, mask, 1, -1, hit, normal)
                if length <= 0 or hit[0] != goal:
                    raise ValueError(
                        (path, tick, i, j, m.geom(int(hit[0])).name if hit[0] >= 0 else "none")
                    )
                point = origin + length * direction
                if j == 2:
                    worst = max(
                        worst, float(1000 * np.linalg.norm(point[1:] - d.geom_xpos[goal, 1:]))
                    )
                    break
                direction -= 2 * normal.dot(direction) * normal
                origin = point + 1.0e-7 * direction
                if j == 1:
                    t = (scene.centers[1, 0] + PORTS[:2] - 1000 * point[0]) / direction[0]
                    yz = 1000 * point[1:] - scene.centers[1, 1:] + t[:, None] * direction[1:]
                    mx = np.maximum(mx, np.hypot(yz[:, 0], yz[:, 1]))
                    if i == 0:
                        discrepancy = max(discrepancy, float(abs(yz.ravel() - reading[tick]).max()))
    ensure(
        np.max(mx) < 1.5 and worst < 8.5 and discrepancy < 1.0e-6,
        f"inconsistent envelope {discrepancy}, {mx}",
    )
    result = dict(
        verified=True,
        physics=ep["identity"]["compiled"],
        state=ep["state_hash"],
        frames=len(records),
        interval_ms=500,
        hz=2000,
        rim_samples=n,
        rays=len(shifts) * len(records),
        max_radius_mm=mx,
        receiver_radius_mm=worst,
        axis_discrepancy_mm=discrepancy,
    )
    dump(path / "bundle.json", result)
    print(path.name, "bundle", result["rays"], mx, worst, discrepancy, flush=True)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("rows", nargs="+", type=Path)
    a = p.parse_args()
    for path in a.rows:
        audit(path)
