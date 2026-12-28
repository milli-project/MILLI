"""Project actual ICSP offsets at recorded AC-One viewpoints."""
import argparse
from collections import Counter
import copy
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim
from .check_icsp_gauge import PATTERNS, cases, digest


SHOTS = {
    "approach": (0, "align"), "seated": (0, "clear"), "before": (0, "rest"),
    "short": (4, "rest"), "row": (7, "enter"), "withdrawal": (3, "closest"),
}
CAMERAS = ("head", "left_wrist", "right_wrist")
WIDTH = 800


def projection(s, cam, offsets):
    """Pinhole displacements only. No claims about visibility or feature localization."""
    from throughhole.model import PADS, LAND
    from precisioncell.vision import K, project, ft
    from throughhole.capture import cams

    k = np.array(cams[cam]["K"], dtype=float)
    k[2:] += .5
    k *= WIDTH/640
    k[2:] -= .5
    np.testing.assert_allclose(k, K(cam, WIDTH), rtol=0, atol=1.e-6)
    base = np.c_[PADS, np.full(6, LAND)]
    q = (s.c.at + base @ s.c.R.T)*.001
    origin, camera = ft(s.d, cam)
    uv = project(s.d, cam, q, WIDTH)
    inside = (((q-origin) @ camera)[:, 2] > 0) & (uv >= 0).all(axis=1)
    inside &= (uv < [WIDTH, WIDTH*3//4]).all(axis=1)
    movement = offsets @ s.c.R[:, :2].T
    xy = project(s.d, cam, q+movement*.001, WIDTH)
    z = project(s.d, cam, q+[0., 0., .00045], WIDTH)
    if not inside.all():
        return dict(centres_in_frame=int(inside.sum()))
    return dict(centres_in_frame=6, pixel_centres=uv.tolist(),
                max_shift_px=float(np.linalg.norm(xy-uv, axis=2).max()),
                max_vertical_px=float(np.linalg.norm(z-uv, axis=1).max()))


def rim_access(s, cam):
    """Count hole rim sight lines blocked by the header, jaw tips and packages.

    The target is a geometric point at a top opening. Skip the board itself and
    all auxiliary robot primitives. This is an upper bound on unblocked lines.
    """
    from throughhole.model import PADS, LAND
    from precisioncell.vision import ft, project

    m = copy.copy(s.m)
    bodies = ("header", "blade0", "blade1")
    exclude = {}
    for k, name in enumerate(s.names):
        body = m.body(int(m.geom_bodyid[k])).name
        if body in bodies:
            exclude[k] = body
        elif name.startswith("pkg_"):
            exclude[k] = name
    m.geom_group[:] = 0
    m.geom_group[list(exclude)] = 1
    m.geom_rgba[:, 3] = 1.
    m.mat_rgba[:, 3] = 1.
    group = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    hit = np.empty(1, dtype=np.int32)
    angles = 2*np.pi*np.arange(s.c.sides)/s.c.sides
    circle = np.column_stack((np.cos(angles), np.sin(angles)))*(.5*s.c.diameter)
    pts = np.empty((6, s.c.sides, 3))
    pts[:, :, :2] = (PADS+s.offsets)[:, None, :] + circle
    pts[:, :, 2] = LAND
    points = (s.c.at + pts.reshape(-1, 3) @ s.c.R.T)*.001
    origin, direction = ft(s.d, cam)
    uv = project(s.d, cam, points, WIDTH)
    inside = (((points-origin) @ direction)[:, 2] > 0) & (uv >= 0).all(axis=1)
    inside &= (uv < [WIDTH, WIDTH*3//4]).all(axis=1)
    blocked = Counter()
    clear = np.zeros(len(points), dtype=bool)
    for j in np.flatnonzero(inside):
        v = points[j]-origin
        limit = np.linalg.norm(v)
        distance = mj.mj_ray(m, s.d, origin, v/limit, group, True, -1, hit)
        if 0. <= distance < limit:
            blocked[exclude[int(hit[0])]] += 1
        else:
            clear[j] = True
    if clear.sum()+sum(blocked.values()) != inside.sum():
        raise ValueError("Incomplete ray partition")
    return dict(in_frame=int(inside.sum()), first_hit=dict(blocked),
                clear_per_hole=clear.reshape(6, -1).sum(axis=1).tolist())


def inspect_views(root, output):
    from throughhole.gauge import Coupon, REFERENCE, registration

    output.mkdir(parents=True, exist_ok=False)
    # These unshifted coupons match the optical model. No shifted board is rendered.
    s = Coupon(REFERENCE, np.zeros((6, 2)))
    errors = np.stack([registration(seed, mode) for seed in range(16) for mode in PATTERNS])
    observations = {}
    rays = {"reset": {cam: rim_access(s, cam) for cam in CAMERAS}}
    for name, (index, phase) in SHOTS.items():
        file = root / f"{index:03d}.npz"
        item = json.loads(file.with_suffix(".json").read_text())
        r = item["result"]
        if item["case"] != list(cases())[index] or digest(file) != r["snapshot_sha256"]:
            raise ValueError("Snapshot differs")
        if sha256(s.xml.encode()).hexdigest() != r["model_sha256"]:
            raise ValueError("Different station")
        with np.load(file) as snapshots:
            s.d.qpos[:] = snapshots[phase]
        mj.mj_forward(s.m, s.d)
        observation = dict(action=item["case"]["action"], phase=phase,
                           pose_sha256=sha256(s.d.qpos.tobytes()).hexdigest(),
                           trace_sha256=r["trace_sha256"])
        for cam in CAMERAS:
            observation[cam] = projection(s, cam, errors)
        observations[name] = observation
        rays[name] = {cam: rim_access(s, cam) for cam in CAMERAS}
    with (output / "views.json").open("x", encoding="utf-8") as out:
        print(json.dumps(dict(width=WIDTH, observed=observations), allow_nan=False, indent=2),
              file=out)
    with (output / "rays.json").open("x", encoding="utf-8") as out:
        result = dict(source=digest(__file__), views=digest(output / "views.json"),
                      samples_per_hole=s.c.sides, measured=rays)
        print(json.dumps(result, allow_nan=False, indent=2), file=out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    with milli_sim.session():
        inspect_views(root, output)


if __name__ == "__main__":
    main()
