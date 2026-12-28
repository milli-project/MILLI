"""Cross-check S09 radial roller contact against the compiled rim, without stepping."""

import argparse
import json

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull

from engine.milli_scientific.workcells.benchtest import Trial, setup
from engine.milli_scientific.workcells.expanded.centering import SECTORS


def outer_edges(m, d, body):
    """Keep each sector's external chords, without bridging adjacent seams."""
    edges = []
    for name in SECTORS:
        j = m.geom(name).id
        mesh = m.geom_dataid[j]
        first = m.mesh_vertadr[mesh]
        v = m.mesh_vert[first : first + m.mesh_vertnum[mesh]].astype(float)
        xyz = v @ d.geom_xmat[j].reshape(3, 3).T + d.geom_xpos[j]
        local = (xyz - d.xpos[body]) @ d.xmat[body].reshape(3, 3)
        xy = np.unique(local[:, :2].round(11), axis=0)
        hull = xy[ConvexHull(xy).vertices]
        radial = np.linalg.norm(hull, axis=1) > 0.06
        for i in np.flatnonzero(radial & np.roll(radial, 1)):
            edges.append([hull[i - 1], hull[i]])
    return np.asarray(edges)


def projected_depth(centers, edges, radius):
    """Closest point on every outer edge. All three rollers have the same radius."""
    a = edges[:, 0]
    axis = edges[:, 1] - a
    lengths = np.sum(axis**2, axis=-1)
    result = []
    for start in range(0, len(centers), 32):
        delta = centers[start : start + 32, :, None] - a
        t = np.clip(np.sum(delta * axis, axis=-1) / lengths, 0, 1)
        d2 = np.sum((delta - t[..., None] * axis) ** 2, axis=-1)
        result.append(np.maximum(radius - np.sqrt(d2.min(axis=-1)), 0))
    return np.concatenate(result)


def scan(n, seed):
    if n < 1:
        raise ValueError("At least one pose is required")
    trial = Trial(setup("S09")[1])
    m, d = trial.m, trial.d
    body = m.body("stage/race").id
    ids = [m.geom(f"guide/{j}/tread").id for j in range(3)]
    rim = {m.geom(k).id for k in SECTORS}
    edges = outer_edges(m, d, body)
    readings = np.zeros((n, 3))
    centers = np.zeros((n, 3, 2))
    # Translations in micrometres, orientation and all three wheel angles
    # in degrees. Prescribed poses are geometric probes, never policy actions.
    poses = np.random.default_rng(seed).uniform(
        [-30, -30, 0, -80, -80, -80, 0, 0, 0],
        [30, 30, 360, 5, 5, 5, 360, 360, 360],
        size=(n, 9),
    )
    q = ["runout/u", "runout/v", "stage/turn"]
    q += [f"guide/{j}/{field}" for field in ("slide", "spin") for j in range(3)]
    cols = [m.jnt_qposadr[m.joint(k).id] for k in q]
    max_axial = 0.0
    for k, row in enumerate(
        poses * [1e-6, 1e-6, np.pi / 180, 1e-6, 1e-6, 1e-6, *([np.pi / 180] * 3)]
    ):
        d.qpos[cols] = row
        mj.mj_fwdPosition(m, d)
        centers[k] = ((d.geom_xpos[ids] - d.xpos[body]) @ d.xmat[body].reshape(3, 3))[:, :2]
        for c in d.contact:
            i, j = c.geom
            if i in rim:
                i, j = j, i
            if j in rim and i in ids:
                roller = ids.index(i)
                readings[k, roller] = max(readings[k, roller], -c.dist)
                max_axial = max(max_axial, abs(float(c.frame[2])))
    expected = projected_depth(centers, edges, m.geom_size[ids[0], 0])
    error = abs(readings - expected) * 1e6
    peak, wheel = np.unravel_index(error.argmax(), error.shape)
    return {
        "seed": seed,
        "poses": n,
        "roller_pairs": n * 3,
        "edges": len(edges),
        "nonzero_depth": int(np.count_nonzero(readings)),
        "excess_0_1um": int(np.count_nonzero(error > 0.1)),
        "max_abs_normal_z": max_axial,
        "max_error_um": float(error.max()),
        "max_depth_um": float(readings.max() * 1e6),
        "max_error_pose": poses[peak].tolist(),
        "wheel": int(wheel),
        "expected_um": float(expected[peak, wheel] * 1e6),
        "contact_um": float(readings[peak, wheel] * 1e6),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--poses", type=int, default=10000)
    parser.add_argument("--seed", type=int, default=271825)
    args = parser.parse_args()
    report = scan(args.poses, args.seed)
    print(json.dumps(report, indent=2, allow_nan=False))
    raise SystemExit(int(report["excess_0_1um"] > 0))
