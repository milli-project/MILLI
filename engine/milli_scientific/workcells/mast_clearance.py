"""Keep the Panda forearm clear of its own camera on a remounted bench.

Only the policy's bare arm model and the public fixture dimensions are used.
A geometric preview cannot certify a servo trajectory. The normal dense
contact monitor and mesh audit still run on every executed command.
"""

import mujoco as mj
import numpy as np

from engine.milli_robots.motion import ReachError

from .core import ease, mix, rot


def envelopes(key, layout):
    """Sample the transfer lanes before the first approach, in millimetres."""
    if key == "S02":
        # Both possible rack assignments, without reading the hidden exchange.
        for racks in (layout.feed, layout.feed[::-1]):
            lane = []
            for feed, seat in zip(racks, layout.seats, strict=True):
                for xyz, levels in ((feed, (120, 49.8, 122)), (seat, (122, 58.8, 130))):
                    lane.extend(([*xyz[:2], z], 0.0) for z in levels)
            yield lane + [([280, -165, 170], 0.0)]
    elif key == "S09":
        # Six 90° stage turns require three different square-grip orientations.
        # Preview all of them, including the rewind above the dial. The two
        # fine corrections per axis are known only from the live eyepiece.
        lane = []
        azimuth = 0.0
        for name in (
            ("azimuth",) * 2 + ("optic-u", "optic-v", "slide-u", "slide-v") + ("azimuth",) * 4
        ):
            x, y, z = layout.knobs[name]
            top = [x, y, 174]
            grip = [x, y, z - 7.2]
            if x > 350:
                lane.append(([334, y, 174], 0.0))
            if name == "azimuth":
                yaw = (azimuth + 45.0) % 90.0 - 45.0
                turn = 90.0 / layout.ratio
                azimuth += turn
                lane.extend(
                    ((top, yaw), (grip, yaw), (grip, yaw + turn), (top, yaw + turn), (top, 0.0))
                )
            else:
                lane.extend(((top, 0.0), (grip, 0.0), (top, 0.0)))
            if x > 350:
                lane.append(([334, y, 174], 0.0))
        yield lane + [([275, -201, 186], 0.0)]
    else:
        raise ValueError(key)


class Mast:
    """Distances from the real camera collision shapes to the moving forearm."""

    def __init__(self, arm):
        self.arm = arm
        m = arm.m
        shapes = np.flatnonzero(m.geom_contype | m.geom_conaffinity)
        heads = [j for j in shapes if m.geom(j).name.startswith("head_")]
        links = [j for j in shapes if m.body(m.geom_bodyid[j]).name in ("link4", "link5", "link6")]
        if not heads or not links or len(arm.joints) != 7:
            raise ValueError("Panda head and forearm geometry required")
        self.pairs = [(a, b) for a in heads for b in links]

    def gap(self, q):
        a = self.arm
        a.work.qpos[a.qpos[:-2]] = q
        mj.mj_fwdPosition(a.m, a.work)
        return min(mj.mj_geomDistance(a.m, a.work, i, j, 0.05, None) for i, j in self.pairs)

    def clear(self, home, lanes, margin):
        a = self.arm
        for lane in lanes:
            q = home
            p, R = a.at(home)
            previous = 0.0
            for xyz, angle in lane:
                target = np.asarray(xyz) * 0.001
                end = rot("z", angle)
                n = max(
                    1,
                    int(np.ceil(np.linalg.norm(target - p) / 0.012)),
                    int(np.ceil(abs(angle - previous) / 5.0)),
                )
                for k in range(1, n + 1):
                    t = k / n
                    q = a.solve(p + t * (target - p), mix(R, end, t), q)
                    if self.gap(q) < margin:
                        return False
                p, R, previous = target, end, angle
        return True

    def swivel(self, home, arc, hz):
        """Follow the one free joint-space direction while holding the TCP fixed."""
        a = self.arm
        p, R = a.at(home)
        direction = np.eye(7)[2]
        q = home
        n = round(abs(arc) * hz / 0.9)
        for k in range(1, n + 1):
            null = np.linalg.svd(a.jac(q, p, R))[2][-1]
            if np.dot(null, direction) < 0:
                null = -null
            direction = null
            delta = arc * (ease(k / n) - ease((k - 1) / n))
            step = a.solve(p, R, q + delta * null)
            if np.max(np.abs(step - q)) * hz > 1.8 or self.gap(step) < 0.006:
                raise ReachError("Unsafe elbow motion")
            yield step
            q = step

    def choose(self, home, lanes, hz):
        lanes = tuple(lanes)
        try:
            if self.clear(home, lanes, 0.006):
                return []
        except ReachError:
            pass
        # Try rolls of increasing length in each direction. Keep a larger
        # reserve for the new branch because loaded tracking can lag the IK.
        for amount in (0.55, 1.1, 1.65, 2.2, 2.75, 3.3, 3.85):
            for sign in (-1, 1):
                try:
                    path = list(self.swivel(home, amount * sign, hz))
                    if self.clear(path[-1], lanes, 0.012):
                        return path
                except ReachError:
                    continue
        raise ReachError("No clear forearm path around the mounted head camera")


def prepare(s, key, layout):
    path = Mast(s.chains[0]).choose(s.q[0], list(envelopes(key, layout)), s.hz)
    if path:
        for q in path:
            s.q[0] = s.joints[0] = q
            s.tick()
        s.wait(0.20)
        s.note("elbow-clear", commands=len(path))
