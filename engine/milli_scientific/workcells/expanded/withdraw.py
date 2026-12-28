"""Plan an empty-gripper withdrawal above a known keep-out plane."""

import numpy as np

from engine.milli_robots.motion import ReachError

from ..core import ease, mix


def reachable(s, hand, waypoints):
    """Test the exact 50 Hz interpolation on the policy's arm-only IK model."""
    arm = s.chains[hand]
    q = s.q[hand].copy()
    p, R = s.targets[hand]
    try:
        for xyz, T, duration in waypoints:
            n = max(1, round(s.hz * duration))
            for k in range(1, n + 1):
                t = ease(k / n)
                q = arm.solve((p + (xyz - p) * t) * 0.001, R if T is None else mix(R, T, t), q)
                # Allow room for the integral correction at rest and servo lag.
                if np.min(np.minimum(q - arm.low, arm.high - q)) < 0.004:
                    return False
            p, R = xyz, R if T is None else T
    except ReachError:
        return False
    return True


def withdraw(s, hand, park, duration, gap, floor, *, lift=None):
    """Prefer the drawing's park pose. Shorten lift and park together if necessary."""
    goal = np.asarray(park, dtype=float)
    top = goal[2]
    if lift is not None:
        lift_mm, lift_time = lift
        up = s.targets[hand][0] + [0.0, 0.0, lift_mm]
        top = min(top, up[2])
    if top < floor:
        raise ReachError("Retraction would cross the instrument keep-out plane")
    for drop in np.linspace(0.0, top - floor, int(np.ceil((top - floor) / 5.0)) + 1):
        offset = np.array([0.0, 0.0, drop])
        route = [(goal - offset, np.eye(3), duration)]
        if lift is not None:
            route.insert(0, (up - offset, None, lift_time))
        if reachable(s, hand, route):
            if drop:
                s.note("withdrawal", hand=hand, drop_mm=float(drop))
            if lift is not None:
                s.move(up - offset, lift_time, i=hand)
            s.move(goal - offset, duration, np.eye(3), gap, i=hand)
            return
    raise ReachError("No continuous withdrawal above the instrument")
