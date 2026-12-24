"""Instrument contacts and moving work surfaces on the same clock as the robot."""

from dataclasses import dataclass
from math import isfinite

import mujoco as mj
import numpy as np
from engine.milli_living.collision import CollisionMonitor, _vertices
from .evidence import Trace


@dataclass(frozen=True)
class Contact:
    a: str
    b: str
    depth_mm: float
    max_N: float
    forbidden: bool = False

    def __post_init__(self):
        if (
            not self.a
            or not self.b
            or self.a == self.b
            or not all(isfinite(x) and x >= 0 for x in (self.depth_mm, self.max_N))
        ):
            raise ValueError("invalid instrument pair")


@dataclass(frozen=True)
class Surface:
    visible: str
    support: str
    limit_mm: float


def _ids(m, a, b):
    return tuple(sorted((m.geom(a).id, m.geom(b).id)))


def _depth_mm(m, d, i, j):
    # Query geometry independently of collision masks and solver contacts.
    distance = float(mj.mj_geomDistance(m, d, i, j, 0.01, None))
    if not isfinite(distance):
        raise FloatingPointError("invalid instrument distance")
    return max(0.0, -distance * 1000.0)


class Monitor(CollisionMonitor):
    """Pair-specific limits supplement the robot's general geometry gate.

    Supports are finite boxes expressed in their *current* local frame. Independent
    distance queries protect designated forbidden pairs even if filtered by masks.
    """

    def __init__(self, m, d, arms, *, contacts, surfaces, units, read, callback=None):
        super().__init__(m, d, arms, callback)
        self.rules = {_ids(m, p.a, p.b): p for p in contacts}
        if len(self.rules) != len(contacts):
            raise ValueError("duplicate contact limits")
        self.work = []
        for p in surfaces:
            i, j = m.geom(p.visible).id, m.geom(p.support).id
            if (
                m.geom_type[j] != mj.mjtGeom.mjGEOM_BOX
                or not isfinite(p.limit_mm)
                or p.limit_mm < 0
                or i == j
            ):
                raise ValueError("finite box and nonnegative tolerance required")
            # Box distance catches edge/face crossings with no enclosed vertex.
            # For a concave visual mesh the convex hull would create phantom
            # contacts. Use its actual vertices and specify convex Contact
            # guards at narrow features requiring full pair coverage.
            vertices = (
                None if m.geom_type[i] == mj.mjtGeom.mjGEOM_BOX else _vertices(m, i)
            )
            self.work.append((i, j, vertices, p.limit_mm))
        self.units = dict(units)
        self.read = read
        self.stats = {}
        self.rows = []
        self.times = []
        self.endpoint = None
        self.run_id = ""
        for pair, rule in self.rules.items():
            key = rule.a + "|" + rule.b
            self.stats[pair] = dict(
                pair=key, peak_N=0.0, peak_mm=0.0, impulse_Ns=0.0, steps=0
            )
            for suffix, unit in ((".normal", "N"), (".depth", "mm")):
                if key + suffix in self.units:
                    raise ValueError("duplicate evidence channel")
                self.units[key + suffix] = unit

    def _reject(self, i, j, step, reason, **data):
        if self.violation is None:
            self.violation = self._event(i, j, step, reason=reason, **data)

    def _sample(self, m, d, step, *, integrated):
        super()._sample(m, d, step, integrated=integrated)
        for i, j, vertices, limit in self.work:
            if vertices is None:
                depth = _depth_mm(m, d, i, j)
            else:
                rv = d.geom_xmat[i].reshape(3, 3)
                rs = d.geom_xmat[j].reshape(3, 3)
                local = (vertices @ rv.T + (d.geom_xpos[i] - d.geom_xpos[j])) @ rs
                depth = (
                    float(np.max(np.min(m.geom_size[j] - np.abs(local), axis=1))) * 1000
                )
                if not isfinite(depth):
                    raise FloatingPointError("invalid support geometry")
            if depth > limit:
                self._reject(i, j, step, "visual_inside_support", depth_mm=depth)
        seen = {}
        for n, c in enumerate(d.contact):
            pair = tuple(sorted(map(int, c.geom)))
            if pair in self.rules:
                mj.mj_contactForce(m, d, n, self.force)
                load = float(self.force[0])
                if not isfinite(load) or not isfinite(c.dist):
                    raise FloatingPointError("invalid instrument contact")
                seen[pair] = seen.get(pair, 0.0) + load
        values = dict(self.read(m, d))
        for (i, j), rule in self.rules.items():
            force = seen.get((i, j), 0.0)
            depth = _depth_mm(m, d, i, j)
            rec = self.stats[(i, j)]
            rec["peak_mm"] = max(rec["peak_mm"], depth)
            rec["peak_N"] = max(rec["peak_N"], force)
            if rule.forbidden and (depth > 0 or force > 1e-6):
                self._reject(
                    i, j, step, "forbidden_pair", depth_mm=depth, normal_N=force
                )
            elif depth > rule.depth_mm or force > rule.max_N:
                self._reject(i, j, step, "pair_limit", depth_mm=depth, normal_N=force)
            if integrated:
                rec["steps"] += int(force > 1e-6)
                rec["impulse_Ns"] += force * self.dt
            values[rec["pair"] + ".normal"] = force
            values[rec["pair"] + ".depth"] = depth
        if values.keys() != self.units.keys() or not all(
            map(isfinite, values.values())
        ):
            raise ValueError("incomplete instrument observations")
        row = tuple(values[k] for k in self.units)
        if integrated:
            dt_ns = round(self.dt * 1e9)
            if dt_ns <= 0 or abs(dt_ns - self.dt * 1e9) > 1e-8:
                raise ValueError("expected integer nanosecond timestep")
            self.times.append(dt_ns)
            self.rows.append(row)
            self.endpoint = None
        else:
            # A fresh forward pass provides the terminal guard, never duration.
            self.endpoint = row

    def trace(self):
        return Trace(
            self.units,
            self.times,
            self.rows,
            endpoint=self.endpoint,
            run_id=self.run_id,
        )

    def report(self):
        return dict(super().report(), instrument=[dict(s) for s in self.stats.values()])
