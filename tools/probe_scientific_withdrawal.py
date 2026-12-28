"""Measure empty-hand transfers from recorded S14/S29 2 kHz simulation states."""

import argparse
import json
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.core import ease
from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.skin import visible
from engine.milli_scientific.workcells.verification import verify_pack


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def moves(key, actions):
    """Identify only the horizontal withdrawal commands by their programmed gap ramps."""
    spec = {
        "S14": [(0, "probe", 26, 48, 34)],
        "S29": [
            (0, "north-key", 25, 29, 37),
            (1, "south-rod", 25, 29, 37),
            (1, "south-key", 25, 29, 37),
            (0, "north-rod", 25, 29, 37),
            (0, "coast", 47, 31, 46),
        ],
    }[key]
    hands = np.split(actions, 1 if key == "S14" else 2, axis=1)
    spans = []
    for i, chain in enumerate(hands):
        for lo, hi, n in sorted({item[2:] for item in spec if item[0] == i}):
            gap = 1000 * chain[:, -1]
            ramp = lo + (hi - lo) * ease(np.arange(n + 1) / n)
            windows = np.lib.stride_tricks.sliding_window_view(gap, n + 1)
            for start in np.flatnonzero(np.max(abs(windows - ramp), axis=1) < 1e-8):
                spans.append((int(start + 1), i, lo, hi, n))
    spans.sort()
    require(len(spans) == len(spec), "missing or ambiguous withdrawal ramp")
    result = []
    for (start, i, lo, hi, n), (hand, name, a, b, length) in zip(spans, spec, strict=True):
        require((i, lo, hi, n) == (hand, a, b, length), "unexpected withdrawal sequence")
        result.append((name, hand, start, start + n))
    return result


def attached(m, roots):
    """All geoms on a set of bodies and their descendants in MuJoCo's tree order."""
    bodies = set(roots)
    for i, parent in enumerate(m.body_parentid):
        if parent in bodies:
            bodies.add(i)
    return np.flatnonzero(np.isin(m.geom_bodyid, list(bodies)))


def claws(m, arm):
    """Both pad bodies, their guard children, and the visible finger meshes."""
    ids = attached(m, arm.pads)
    collision = [i for i in ids if m.geom_contype[i] or m.geom_conaffinity[i]]
    cad = [i for i in ids if visible(m, i)]
    require(collision and cad and not set(collision).intersection(cad), "unexpected claw geometry")
    return collision, cad


def bottom(m, ids, centers, up):
    """World z support of the actual oriented boxes and compiled mesh vertices."""
    lower = np.full(len(centers), np.inf)
    for k, g in enumerate(ids):
        kind = m.geom_type[g]
        if kind == mj.mjtGeom.mjGEOM_BOX:
            z = centers[:, k] - np.abs(up[:, k]) @ m.geom_size[g]
        elif kind == mj.mjtGeom.mjGEOM_MESH:
            mesh = m.geom_dataid[g]
            start = m.mesh_vertadr[mesh]
            vertices = m.mesh_vert[start : start + m.mesh_vertnum[mesh]].astype(float)
            z = centers[:, k] + (up[:, k] @ vertices.T).min(axis=1)
        else:
            raise ValueError(f"unsupported finger primitive {kind}")
        lower = np.minimum(lower, z)
    return lower


def height(m, d, ids):
    """Upper support of the tilted probe cap or rotating rectangular keys."""
    z = d.geom_xpos[ids, 2]
    up = d.geom_xmat[ids, 6:]
    size = m.geom_size[ids]
    if len(ids) == 1:
        require(m.geom_type[ids[0]] == mj.mjtGeom.mjGEOM_CYLINDER, "probe cap")
        return z + np.linalg.norm(up[:, :2], axis=1) * size[:, 0] + abs(up[:, 2]) * size[:, 1]
    require(np.all(m.geom_type[ids] == mj.mjtGeom.mjGEOM_BOX), "rotor key")
    return z + np.sum(abs(up) * size, axis=1)


def transfer(trial, key, q, span):
    name, index, start, end = span
    arm = trial.arms[index]
    m, d = trial.m, trial.d
    colliders, cad = claws(m, arm)
    fingers = colliders + cad
    if key == "S14":
        tops = [m.geom("probe/top").id]
        assembly = attached(m, [m.body("gauge").id])
        push = []
    else:
        tops = [m.geom(f"{side}/key").id for side in ("north", "south")]
        assembly = attached(m, [m.body("rotor").id])
        push = [m.joint(f"{side}/push").qposadr[0] for side in ("north", "south")]
    hands, obstacles = set(colliders), set(assembly)
    others = np.setdiff1d(assembly, tops)
    other_active = others[(m.geom_contype[others] | m.geom_conaffinity[others]) != 0]
    bounds = m.geom_aabb[other_active]
    states = q[40 * start : 40 * end + 1]
    tcp = np.empty((len(states), 3))
    up = np.empty((len(states), len(fingers), 3))
    center = np.empty(up.shape[:2])
    z = np.empty(len(states))
    closest = (np.inf, 0, 0, 0, 0.0)
    endpoints = np.empty(6)
    touched = 0
    for k, pose in enumerate(states):
        d.qpos[:] = pose
        mj.mj_fwdPosition(m, d)
        tcp[k] = d.site_xpos[arm.tcp]
        up[k] = d.geom_xmat[fingers, 6:]
        center[k] = d.geom_xpos[fingers, 2]
        z[k] = height(m, d, tops).max()
        # Independently bound the piston, preload shoe and all other moving
        # solids. Never assume the screw's key is the highest point.
        axes = d.geom_xmat[other_active, 6:]
        upper = d.geom_xpos[other_active, 2] + np.sum(
            axes * bounds[:, :3] + abs(axes) * bounds[:, 3:], axis=1
        )
        require(np.max(upper) <= z[k], "another moving part may be above the cap or keys")
        for g in colliders:
            for h in tops:
                dist = mj.mj_geomDistance(m, d, g, h, 1.0, endpoints)
                if dist < closest[0]:
                    xy = np.linalg.norm(endpoints[:2] - endpoints[3:5])
                    closest = (dist, k, g, h, xy)
        if any(
            (a in hands and b in obstacles) or (b in hands and a in obstacles)
            for a, b in d.contact.geom
        ):
            touched += 1
    n = len(colliders)
    physical = bottom(m, colliders, center[:, :n], up[:, :n])
    visual = bottom(m, cad, center[:, n:], up[:, n:])
    require(np.linalg.norm(tcp[-1, :2] - tcp[0, :2]) > 0.005, "missing horizontal motion")

    def minimum(values):
        k = int(np.argmin(values))
        return {"mm": float(values[k] * 1000), "step": start * 40 + k}

    distance, when, finger, obj, horizontal = closest
    require(distance < 1.0, "no valid claw-to-top distance within 1 m")
    result = {
        "name": name,
        "arm": arm.side,
        "control_interval": [start, end],
        "samples": len(states),
        "top_range_mm": [float(z.min() * 1000), float(z.max() * 1000)],
        "tcp_min_z_gap": minimum(tcp[:, 2] - z),
        "finger_min_z_gap": minimum(physical - z),
        "mesh_min_z_gap": minimum(visual - z),
        "min_3d_to_top": {
            "mm": 1000 * distance,
            "xy_mm": 1000 * horizontal,
            "step": start * 40 + when,
            "pair": [m.geom(finger).name, m.geom(obj).name],
        },
        "contact_samples": touched,
    }
    if push:
        result["thread_advance_range_um"] = (
            1e6 * np.array([states[:, push].min(axis=0), states[:, push].max(axis=0)]).T
        ).tolist()
    return result


def audit(path):
    ep = verify_pack(path, strict=False)
    key = ep["key"]
    require(key in ("S14", "S29"), "expected S14 or S29")
    with np.load(path / "dense.npz") as f:
        q = f["q"]
    require(np.isfinite(q).all(), "invalid dense pose")
    with np.load(path / "episode.npz") as f:
        spans = moves(key, f["actions"])
    _, trial = build(key, ep["seed"], ep["variant"], full=False, **ep["setup_options"])
    require(trial.identity["compiled"] == ep["identity"]["compiled"], "different compiled assembly")
    return {
        "key": key,
        "seed": ep["seed"],
        "compiled": trial.identity["compiled"],
        "state_hash": ep["state_hash"],
        "action_hash": ep["action_hash"],
        "dense_hash": sha256(q.tobytes()).hexdigest(),
        "segments": [transfer(trial, key, q, span) for span in spans],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episodes", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    rows = [audit(folder) for folder in args.episodes]
    rows.sort(key=lambda row: (row["key"], row["seed"]))
    with args.out.open("x", encoding="utf-8") as f:
        print(
            json.dumps(
                {"solver": mj.__version__, "physics_hz": 2000, "control_hz": 50, "rows": rows},
                indent=2,
                allow_nan=False,
            ),
            file=f,
        )


if __name__ == "__main__":
    main()
