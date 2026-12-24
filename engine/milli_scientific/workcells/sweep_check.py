"""Screen swept space near the camera mast without stepping the episode.

These are workspace envelopes. A pass does not replace the live contact
checks or the independent visual and collision mesh audits.
"""

from copy import copy
from functools import lru_cache
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import mujoco as mj
from engine.milli_robots.motion import Arm, ReachError


@lru_cache(4)
def _knots(key):
    with np.load(Path(__file__).with_name("clearance.npz"), allow_pickle=False) as data:
        return data[key]


def _screw_poses(trial):
    from .mirrors import Tuner

    arm = trial.arms[0]
    home = arm.read(trial.d)[:-1]
    tuner = Tuner(
        SimpleNamespace(q=[home], targets=[arm.at(home)]), trial.scene.centers
    )
    for i in range(4):
        p, r = tuner.pose(i)
        center = arm.solve(0.001 * p, r, home)
        p, r = tuner.pose(i, 0.0, tuner.stand)
        approach = arm.solve(0.001 * p, r, center)
        for f in np.linspace(0.05, 1.0, 20):
            yield home + f * (approach - home)
        yield center
        for angle in (-11.5, 11.5):
            p, r = tuner.pose(i, angle)
            yield arm.solve(0.001 * p, r, center)


def _meter_poses(trial):
    # Unused hand stays at the actual park joints. It is not a point on the
    # instrument, so the SE(2) used for the docks must not be applied to it.
    from .core import mix

    drawing = trial.scene.layout["public"]
    docks = np.asarray(drawing["docks"])
    pads = np.asarray(drawing["pads"])
    joints = [arm.read(trial.d)[:-1] for arm in trial.arms]
    for i, enter in ((0, True), (1, True), (1, False), (0, False)):
        arm = trial.arms[i]
        d, p = docks[i], pads[i]
        z = np.array([0.0, 0.0, 1.0])
        route = (
            [d + 121 * z, d + 55 * z, d + 106 * z, p + 103 * z, p + 54.5 * z]
            if enter
            else [
                p + 103 * z,
                d + 106 * z,
                d + 55 * z,
                d + 106 * z,
                np.array([368.0, (1 - 2 * i) * 193.0, 140.0]),
            ]
        )
        for xyz in route:
            a, Q = arm.at(joints[i])
            b = xyz * 0.001
            for f in np.linspace(1 / 8, 1.0, 8):
                joints[i] = arm.solve(a + f * (b - a), mix(Q, np.eye(3), f), joints[i])
                yield joints


def _path(trial):
    from .placement import bare

    if trial.scene.key == "S05":
        yield from _screw_poses(trial)
        return
    if trial.scene.key == "S16":
        yield from _meter_poses(trial)
        return
    model, chains, _ = bare("", trial.scene.robot, False)
    arms = trial.arms
    reference = [Arm(model, chain) for chain in chains]
    correction = [0.0] * len(arms)
    for frame in _knots(trial.scene.key):
        poses = []
        for i, block in enumerate(np.split(frame, len(arms))):
            q = block[:-1]
            p, r = reference[i].at(q)
            solution = arms[i].solve(p, r, q + correction[i], tolerance=2e-5)
            correction[i] = solution - q
            poses.append(solution)
        yield poses


def _readable(trial):
    """LCD bars and galvanometer sector, in the native 640 x 480 image."""
    from .camera import project

    key = trial.scene.key
    spec = trial.scene.layout["public"]
    if key == "S04":
        points = np.array(spec["meter"]) + [
            [x, y, 0.0] for x in (-12.0, 12.0) for y in (-62.0, 62.0)
        ]
    else:
        points = np.array(spec["dial"]) + [
            [x, y, 0.0] for x in (10.0, 47.0) for y in (-29.0, 29.0)
        ]
    lens = trial.rig.cameras["head"].sample(trial.d)
    try:
        uv = project(lens, points)
    except ValueError:
        return False
    return bool(np.all((uv >= [5, 5]) & (uv < [635, 475])))


def clear(trial):
    from .registry import ROBOTS

    key = trial.scene.key
    if key == "S11" and trial.scene.robot == ROBOTS[key]:
        from .indicator import reachable

        return reachable(trial)
    if trial.scene.robot != ROBOTS[key]:
        return True
    if key in {"S04", "S19"}:
        return _readable(trial)
    if key not in {"S02", "S05", "S07", "S08", "S16", "S18", "S21", "S30"}:
        return True
    m, d = trial.m, copy(trial.d)
    hands = trial.scene.hands
    try:
        for poses in _path(trial):
            for arm, q in zip(
                trial.arms, [poses] if key == "S05" else poses, strict=True
            ):
                d.qpos[arm.qpos[:-2]] = q
            mj.mj_fwdPosition(m, d)
            if np.any(np.all(hands[d.contact.geom], axis=1)):
                return False
    except ReachError:
        return False
    return True
