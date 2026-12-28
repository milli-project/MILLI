"""Offline frustum check of the same bodies used in the response audit.

Only the point's location relative to the sensor boundary is tested. A body
inside the field of view can be occluded, and its centre may be outside the
frame even when one of its extremities is included. No ray or segmentation
is fed to a policy.
"""
import argparse
from contextlib import closing
import json

import numpy as np
import milli_sim
from tools.check_living_response import BODIES


def project(point, camera):
    """Express centre projection in the native 640 by 480 pixel frame."""
    x, y, z = (point - camera["xyz"]) @ np.asarray(camera["R"])
    if z >= 0:
        return dict(in_frame=False, pixel=None)
    fx, fy, cx, cy = camera["K"]
    u, v = cx - fx*x/z, cy + fy*y/z
    return dict(in_frame=bool(-.5 <= u < 639.5 and -.5 <= v < 479.5),
                pixel=[round(float(u), 2), round(float(v), 2)])


def samples(task, seed):
    from milli_living import task as living
    with closing(living('life/' + task).open("proprio", "joint", hz=40, horizon=3)) as env:
        env.reset(seed=seed)
        bodies = [BODIES[task]]
        if task in ("chest-stocked", "cabinet-stocked"):
            bodies.append("key")
        for body in bodies:
            point = env.d.xipos[env.m.body(body).id]
            yield dict(task=task, body=body, seed=seed,
                       cameras={c["name"]: project(point, c) for c in env.rig.poses(env.d)})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=4)
    parser.add_argument("--cells", choices=BODIES, nargs="+", default=list(BODIES))
    args = parser.parse_args()
    with milli_sim.session():
        for task in args.cells:
            for record in samples(task, args.seed):
                print(json.dumps(record, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
