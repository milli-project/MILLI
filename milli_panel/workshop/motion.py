"""Privileged paths. The robot is driven exclusively through joint actions."""
import numpy as np
from milli_living.reference import Path, blend, yaw


def trajectory(env, negative, *, insert_seconds=3.70, offset_mm=0.):
    s, hz = env.scene, env.protocol.hz
    if s.task == "index":
        from .indexing import trajectory as index_path
        return index_path(env, negative)
    if s.task == "sleeve":
        from .sleeve import trajectory as sleeve_path
        return sleeve_path(env, negative, offset_mm=offset_mm)
    arm, = env.arms
    path = Path(env.d, env.arms, hz)

    def move(label, duration, xyz=None, gap=None, angle=0.):
        p = None if xyz is None else s.point(xyz)
        path.move(arm, label, duration, p, None if p is None else yaw(angle), gap)

    def grasp(start, close=.020, angle=0.):
        move("approach", 1.35, start+[0, 0, 50], .043, angle)
        move("descend", .5, start, angle=angle)
        move("grasp", .32, gap=close)
        move("hold", .1)

    def release():
        move("release", .36, gap=.043)
        move("wait", .36)

    if s.task == "dial":
        center = np.array([0, 0, 39])
        grasp(center, .012)
        angle = np.deg2rad(s.goal)*(.45 if negative else 1)
        move("rotate", 1.2, center, angle=angle)
        move("stop", .2)
        release()
    elif s.task == "recover":
        grasp(s.source)
        end = s.source if negative else s.dest
        heading = 0. if negative else s.angle
        move("extract", .48, [0, s.source[1], 82])
        move("align", .86, [end[0], end[1], 82], angle=heading)
        move("preinsert", .58, [end[0], end[1], 66], angle=heading)
        move("settle", .12)
        move("insert", insert_seconds, end+[0, 0, .35], angle=heading)
        release()
    elif s.task == "pull":
        grasp(s.source)
        move("clear_saddle", .38, [34, s.source[1], 39])
        move("draw", 1.48, [54 if negative else 101, 0, 38])
        move("hold", .5)
    elif s.task == "thread":
        grasp(s.source)
        move("lift", .52, [-78, s.source[1], 34])
        move("align", .46, [-78, 0, 34])
        move("thread", .84, [-72 if negative else -32, 0, 34])
        move("hold", .46)
    else:
        if s.task == "inspect":
            j = (s.defect+int(negative))%3
            start = s.source[j]
            grasp(start, angle=s.yaws[j])
            move("pick", .54, start+[0, 0, 56], angle=s.yaws[j])
        else:
            # Track the moving pallet during closure and the first part of lift.
            def track(t, dz=0.):
                return s.source+[40 if negative else 0, t*s.speed, dz]
            move("approach", 1.4, track(1.4, 45), .044)
            for phase, duration, z0, z1, g0, g1 in (
                    ("descend", .5, 45, 0, .044, .044),
                    ("grasp", .30, 0, 0, .044, .019),
                    ("pick", .56, 0, 42, .019, .019)):
                ticks = round(duration*hz)
                for i in range(ticks):
                    u = blend((i+1)/ticks)
                    move(phase, 1/hz, track((len(path.commands)+1)/hz, z0+(z1-z0)*u), g0+(g1-g0)*u)
        move("transfer", 1., [*s.destination, 78])
        move("place", .68, [*s.destination, 17])
        release()
    return np.asarray(path.commands)
