"""Privileged joint-only positive and negative controls for the two PiPER rigs."""
import numpy as np

from . import workshop

FAULTS = dict(select="wrong_key", hold="short_hold", double="single_press",
              sequence="reverse", slide="undershoot", confirm="early_confirm",
              interlock="one_hand", **workshop.FAULTS)


def plan(env, negative=False, *, stroke_mm=4.5, dwell_s=None, undershoot_mm=0., lag_s=0.,
         insert_seconds=3.70, offset_mm=0.):
    from milli_living.reference import Path, yaw
    from .scene import KEY_X, SLIDE_X, TOP
    if env.protocol.command != "joint":
        raise ValueError("reference requires joint commands")
    s, hz = env.scene, env.protocol.hz
    if s.task in workshop.TASKS:
        from .workshop.motion import trajectory
        return trajectory(env, negative, insert_seconds=insert_seconds, offset_mm=offset_mm)
    fault = FAULTS[s.task] if negative else ""
    U = yaw(s.angle)
    # PiPER's fingertip extends 6.07 mm below the TCP.
    jaw = .001
    z = TOP+6.07

    def press(path, arm, key, approach=True):
        def point(h):
            return s.point(KEY_X, s.keys[key], z+h)
        if approach:
            path.move(arm, "approach", 1.5 if not path.commands else .92, point(29), U, jaw)
            path.move(arm, "lower", .34, point(3))
        path.move(arm, "press", .24, point(-stroke_mm))
        dwell = s.judge.hold_s+.08 if dwell_s is None else dwell_s
        path.move(arm, "hold", .1 if fault == "short_hold" else dwell)
        path.move(arm, "release", .24, point(3))
        path.move(arm, "wait", .1)

    if s.task == "interlock":
        commands = []
        for i, arm in enumerate(env.arms):
            path = Path(env.d, env.arms, hz)
            key = max(s.keys, key=s.keys.get) if arm.side == "left" else min(s.keys, key=s.keys.get)
            press(path, arm, key)
            block = np.asarray(path.commands).reshape(len(path.commands), 2, -1)[:, i]
            if i and negative:
                block[:] = arm.read(env.d)
            lag = round(lag_s*hz)
            if lag:
                block = np.pad(block, ((lag, 0) if i else (0, lag), (0, 0)), mode="edge")
            commands.append(block)
        return np.column_stack(commands)

    path = Path(env.d, env.arms, hz)
    arm, = env.arms
    if s.task in ("slide", "confirm") and fault != "early_confirm":
        direction = np.sign(s.target)
        target = s.target*.4 if fault == "undershoot" else s.target-direction*undershoot_mm
        def at(y, h):
            return s.point(SLIDE_X, y-direction*13.05, z+h)
        path.move(arm, "approach", 1.5, at(-direction*12, 25), U, jaw)
        path.move(arm, "lower", .42, at(-direction*12, -6))
        path.move(arm, "push", .84, at(target, -6))
        path.move(arm, "stop", .10)
        path.move(arm, "withdraw", .32, at(target-direction*12, -6))
        path.move(arm, "lift", .42, at(target-direction*12, 29))
    order = s.order
    if fault == "wrong_key":
        order = [next(k for k in s.keys if k != order[0])]
    if fault == "reverse":
        order = order[::-1]
    if fault == "single_press":
        order = order[:1]
    for i, key in enumerate(order):
        if i and key != order[i-1]:
            path.move(arm, "lift", .32, s.point(KEY_X, s.keys[order[i-1]], z+29))
        press(path, arm, key, not i or key != order[i-1])
    path.move(arm, "settle", 1.)
    return np.asarray(path.commands)
