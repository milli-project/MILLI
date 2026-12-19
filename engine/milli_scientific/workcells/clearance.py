"""Closest approach of the active finger shapes to protected hardware.

Use a separate MjData and the recorded states. No solver contacts or group masks
are required for distance queries. For the S26 pan use the exterior convex hull,
which deliberately fills the central recess and underestimates the gap there.
"""

import argparse
import numpy as np
import mujoco as mj
from pathlib import Path
from .benchtest import dump
from .skin import reopen, label
from .verification import ensure

TARGETS = {
    "S01": {
        "glass": [f"s01_glass{i}" for i in range(1, 7)],
        "coated_insert": [f"s01_coating{i}" for i in range(1, 7)],
    },
    "S05": {"both_mirrors": [a + "/" + b for a in "AB" for b in ("substrate", "reflector")]},
    "S11": {"dial": ["s11_glass"], "gauge_block": ["s11_block"]},
    "S26": {"pan_hull": ["bed/visual"]},
}


def check(path, hz=2000):
    b, e = reopen(path)
    if hz < 1 or 2000 % hz:
        raise ValueError("clock")
    m, d = b.m, b.d
    targets = TARGETS[e["key"]]
    fingers = np.flatnonzero(
        (b.scene.pads > 0) & ((m.geom_contype != 0) | (m.geom_conaffinity != 0))
    )
    ensure(len(fingers) >= len(b.arms) * 2, "fingers")
    hardware = np.array([m.geom(n).id for types in targets.values() for n in types], int)
    groups = [group for group, items in targets.items() for name in items]
    lookup = np.array([list(targets).index(x) for x in groups])
    nodes = np.r_[fingers, hardware]
    lo = m.geom_aabb[nodes, :3]
    half = m.geom_aabb[nodes, 3:]
    n = len(fingers)
    # Start with a finite 1 m separation. Subsequent boxes can be culled only
    # if a rigorous lower bound is already larger than the measured minimum.
    smallest = np.ones(len(targets))
    best = {}
    direction = np.zeros(6)
    calls = 0
    with np.load(path / "dense.npz") as f:
        q = f["q"][:: 2000 // hz]
    for k, row in enumerate(q):
        d.qpos[:] = row
        mj.mj_fwdPosition(m, d)
        R = d.geom_xmat[nodes].reshape(-1, 3, 3)
        xyz = d.geom_xpos[nodes] + (R @ lo[:, :, None]).reshape(-1, 3)
        box = (np.abs(R) @ half[:, :, None]).reshape(-1, 3)
        delta = np.abs(xyz[:n, None] - xyz[None, n:]) - box[:n, None] - box[None, n:]
        # Closest points of two disjoint boxes. If the boxes touch, query
        # the exact pair regardless of previously recorded negative distances.
        gap2 = np.sum(np.maximum(delta, 0.0) ** 2, axis=2)
        rows, cols = np.where(gap2 <= (np.maximum(smallest[lookup], 0.0) + 1.0e-8) ** 2)
        for i, j in zip(rows, cols):
            g = lookup[j]
            left, right = int(fingers[i]), int(hardware[j])
            direction.fill(0.0)
            distance = mj.mj_geomDistance(m, d, left, right, 0.999, direction)
            calls += 1
            ensure(np.isfinite(distance), "distance")
            if distance >= 0.999 or distance >= smallest[g]:
                continue
            norm = np.linalg.norm(direction[:3] - direction[3:])
            ensure(abs(norm - abs(distance)) < 1.0e-6, "closest point certificate")
            smallest[g] = distance
            best[groups[j]] = dict(
                distance_mm=distance * 1000,
                pair=[label(m, left), label(m, right)],
                names=[m.body(m.geom_bodyid[left]).name, m.body(m.geom_bodyid[right]).name],
                step=k * (2000 // hz),
                time_s=k / hz,
                points_mm=direction.copy().reshape(2, 3) * 1000,
            )
    ensure(len(best) == len(targets), "missing closest pair")
    out = dict(
        state=e["state_hash"],
        physics=e["identity"]["compiled"],
        hz=hz,
        frames=len(q),
        finger_shapes=len(fingers),
        probes=len(hardware),
        queries=calls,
        nearest=best,
        all_positive=bool(np.all(smallest > 0)),
    )
    dump(path / f"clearance-{hz}.json", out)
    print(
        path.name,
        hz,
        len(q),
        calls,
        {k: round(r["distance_mm"], 7) for k, r in best.items()},
        flush=True,
    )
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("trial", type=Path)
    p.add_argument("--hz", type=int, default=2000)
    a = p.parse_args()
    if not check(a.trial, a.hz)["all_positive"]:
        raise SystemExit(1)
