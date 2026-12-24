"""Transport demonstrated TCP paths between two calibrated rig installations."""

import numpy as np
from scipy.interpolate import PchipInterpolator
from engine.milli_robots import rig
from engine.milli_robots.motion import Arm, ReachError
from .placement import bare, installations
from .core import ease


def remount(commands, goal, home):
    key, robot = goal["key"], goal["robot"]
    install = goal["installation"]
    tf = install["transform"]
    paired = install["paired"]
    model, chains, _ = bare(key if paired else "", robot, paired)
    ref = installations()[key + "/" + robot]
    origin = np.asarray(ref["mount"].get("offset_mm", [0.0, 0.0, 0.0])) * 0.001
    offset = np.asarray(tf["translation_mm"]) * 0.001
    R = rig.yaw(-tf["yaw_rad"])
    out = commands.copy()
    for c, block, parked in zip(
        chains,
        np.split(out, len(chains), axis=1),
        np.split(home, len(chains)),
        strict=True,
    ):
        arm = Arm(model, c)
        original = block[:, :-1].copy()
        # An independent standby IK is possible for paired installations.
        # Carry that correction at the ends, fade it before approach.
        travel = np.max(abs(original - original[0]), axis=1)
        if travel.max() < 1.0e-6:
            block[:, :-1] = parked
            continue
        # Enter the work frame once. Passing near the initial configuration
        # while carrying a load must never undo the mount correction.
        weights = ease(
            np.minimum(
                1.0, np.maximum.accumulate(travel) / min(0.34, travel.max() * 0.65)
            )
        )
        if travel[-1] < 0.015 and block[-1, -1] >= 0.045:
            departing = ease(
                np.minimum(1.0, np.maximum.accumulate(travel[::-1])[::-1] / 0.25)
            )
            weights = np.minimum(weights, departing)
        entry = parked - original[0]
        hand = block[:, -1]
        look_only = hand.min() >= 0.050
        # A straight TCP correction may cross a wrist singularity in free
        # motion. Use a shape-preserving interpolant between feasible knots.
        anchors = [0]
        delta = [entry]
        correction = np.zeros_like(entry)
        for i in range(1, len(original)):
            if weights[i] < 1.0e-5:
                anchors.append(i)
                delta.append(entry)
                continue
            if (
                np.array_equal(original[i - 1], original[i])
                and anchors[-1] == i - 1
                and weights[i] == weights[i - 1]
            ):
                anchors.append(i)
                delta.append(delta[-1])
                continue
            q = original[i]
            p, Q = arm.at(q)
            try:
                x = arm.solve(
                    R @ (p + origin - offset), R @ Q, q + correction, tolerance=2.0e-5
                )
            except ReachError:
                if not look_only and weights[i] > 0.99 and hand[i] < 0.020:
                    raise ReachError(
                        f"{key}/{robot}/{c.side} cannot transfer tick {i}"
                    ) from None
                continue
            change = x - q
            if (
                np.max(abs(change - correction)) > 0.14
                and i > 4
                and (look_only or weights[i] < 0.99)
            ):
                continue
            correction = change
            anchors.append(i)
            delta.append(entry + (correction - entry) * weights[i])
        if len(anchors) == 1:
            raise ReachError(f"{key}/{robot}/{c.side} no feasible IK knots")
        shifts = PchipInterpolator(anchors, delta, axis=0)(
            np.minimum(np.arange(len(original)), anchors[-1])
        )
        if np.max(np.abs(np.diff(shifts, axis=0))) > 0.14:
            raise ReachError(f"{key}/{robot}/{c.side} discontinuous joint correction")
        block[:, :-1] = original + shifts
        if np.any(block[:, :-1] < arm.low - 1e-7) or np.any(
            block[:, :-1] > arm.high + 1e-7
        ):
            violation = float(
                max(np.max(arm.low - block[:, :-1]), np.max(block[:, :-1] - arm.high))
            )
            # Only a non-grasping observer may project a sub-milliradian
            # interpolation residual onto the physical joint stop.
            if not look_only or violation > 0.001:
                raise ReachError(
                    f"{key}/{robot}/{c.side} correction crosses joint limit by {violation:.6g} rad"
                )
        block[:, :-1] = np.clip(block[:, :-1], arm.low, arm.high)
    return out
