"""Reusable hardware for the Scientific benches. Geometry helpers use millimetres.

Every moving item below is a passive MuJoCo joint or a free body. Gripper motion
is always driven through the MILLI arm actuators. Fixed props need no duplicate
proxy when their manufacturing primitive is already convex.
"""

import math
import numpy as np
import mujoco as mj
from ..core import Fixture, rot, mm, group, fmt, quat, add, table, IDENTITY, HANDS, FIXED, PART
from ..grading import Evidence, blocks
from . import DESIGN, hardware

I = IDENTITY
EX, EY, EZ = I
X = rot("y", 90.0)
Y = rot("x", -90.0)
Z = I
# Controlled palette. The studio loads roughness, anisotropy and clear coats from these names.
colors = {
    "anodic": (0.058, 0.068, 0.075),
    "rubber": (0.032, 0.037, 0.035),
    "ink": (0.046, 0.066, 0.081),
    "coal": (0.132, 0.152, 0.16),
    "grey": (0.32, 0.35, 0.37),
    "satin": (0.51, 0.55, 0.59),
    "steel": (0.63, 0.67, 0.70),
    "bright": (0.79, 0.81, 0.83),
    "ivory": (0.79, 0.795, 0.756),
    "ceramic": (0.89, 0.875, 0.844),
    "paper": (0.929, 0.914, 0.856),
    "pine": (0.039, 0.257, 0.239),
    "sea": (0.027, 0.394, 0.389),
    "blue": (0.046, 0.21, 0.44),
    "red": (0.61, 0.048, 0.029),
    "orange": (0.97, 0.362, 0.052),
    "amber": (1, 0.65, 0.16),
    "gold": (0.78, 0.519, 0.188),
    "copper": (0.665, 0.302, 0.177),
    "green": (0.32, 0.68, 0.31),
    "indigo": (0.15, 0.167, 0.34),
    "optic": (0.095, 0.312, 0.394, 0.72),
    "film": (0.498, 0.715, 0.724, 0.57),
    "acrylic": (0.652, 0.82, 0.827, 0.24),
    "glass": (0.437, 0.704, 0.811, 0.20),
    "lcd": (0.47, 0.637, 0.559),
    "phosphor": (0.04, 0.89, 0.788),
    "oxide": (0.257, 0.188, 0.126),
    "wire": (0.111, 0.13, 0.128),
    "brass": (0.588, 0.377, 0.161),
    "brushed": (0.408, 0.46, 0.471),
    "abs": (0.29, 0.348, 0.375),
    "aluminum": (0.696, 0.741, 0.762),
    "board": (0.043, 0.294, 0.196),
}


def materials(root):
    asset = group(root, "asset")
    for k, c in colors.items():
        rgba = tuple(c) + (1.0,) if len(c) == 3 else c
        add(
            asset,
            "material",
            name="lab-" + k,
            rgba=fmt(rgba),
            specular=0.18 if k in ("ink", "pine", "paper", "coal") else 0.38,
            shininess=0.38,
        )


def body(base, name, p=(0, 0, 0), Q=I, *, mass=None, com=(0, 0, 0), dims=(22, 22, 22), **kw):
    b = add(base, "body", name=name, pos=mm(p), quat=quat(Q), **kw)
    if mass is not None:
        sq = (np.asarray(dims) * 0.001) ** 2
        add(b, "inertial", mass=mass, pos=mm(com), diaginertia=fmt((sum(sq) - sq) * (mass / 12)))
    return b


def free(base, name, p, mass, dims, com=(0, 0, 0), Q=I):
    b = body(base, name, p, Q, mass=mass, dims=dims, com=com)
    add(b, "freejoint", name=name + "/free")
    return b


def joint(
    b,
    name,
    axis,
    limits=None,
    *,
    linear=False,
    p=(0, 0, 0),
    c=0.0,
    drag=0.0,
    k=0.0,
    rest=0.0,
    inertia=0.0,
    **kw,
):
    """Stops in mm or degrees. Friction, stiffness, damping and inertia are SI."""
    scale = 0.001 if linear else math.pi / 180.0
    if limits is not None:
        kw.update(limited="true", range=fmt(np.array(limits) * scale))
    return add(
        b,
        "joint",
        type="slide" if linear else "hinge",
        axis=fmt(axis),
        name=name,
        pos=mm(p),
        damping=c,
        frictionloss=drag,
        stiffness=k,
        springref=rest * scale,
        armature=inertia,
        solreflimit=".001 1.2",
        solimplimit=".985 .999 .000035",
        solreffriction=".0012 1",
        solimpfriction=".99 .999 .00004",
        **kw,
    )


def slide(b, name, axis=EZ, limits=None, **kw):
    return joint(b, name, axis, limits, linear=True, **kw)


def shaft(b, name, axis=EZ, limits=None, **kw):
    return joint(b, name, axis, limits, **kw)


def ratio(root, out, driver, slope, offset=0.0, *, tau=0.001, imp=".992 .9999 .00003"):
    """Passive transmission. Slope maps driver SI position to driven SI position."""
    return add(
        group(root, "equality"),
        "joint",
        joint1=out,
        joint2=driver,
        polycoef=fmt([offset, slope, 0, 0, 0]),
        solref=fmt([tau, 1]),
        solimp=imp,
    )


def shape(b, name, kind, p, d, c, Q=I, *, mask=FIXED, aff=None, mu=0.62, show=True, **kw):
    if not mask:
        aff = 0
    elif aff is None:
        aff = HANDS | PART | (FIXED if mask != FIXED else 0)
    attr = dict(
        name=name,
        type=kind,
        pos=mm(p),
        size=mm(d),
        quat=quat(Q),
        material="lab-" + c,
        density="0",
        group=(1 if mask else 2) if show else 3,
        contype=mask,
        conaffinity=aff,
    )
    if mask:
        attr.update(
            friction=fmt([mu, 0.00008, 0.000008]), solref=".001 1.25", solimp=".978 .998 .000035"
        )
    attr.update(kw)
    return add(b, "geom", **attr)


def box(b, name, p, d, c="coal", Q=I, **kw):
    return shape(b, name, "box", p, np.asarray(d) * 0.5, c, Q, **kw)


def cyl(b, name, p, r, h, c="steel", Q=I, **kw):
    return shape(b, name, "cylinder", p, (r, h * 0.5), c, Q, **kw)


def ball(b, name, p, r, c="steel", **kw):
    return shape(b, name, "sphere", p, (r,), c, **kw)


def ring(b, name, p, ri, ro, h, c="anodic", Q=I, n=32, **kw):
    for j in range(n):
        T = Q @ rot("z", j * 360 / n)
        box(
            b,
            name + f"/{j:02}",
            p + T[:, 0] * ((ri + ro) * 0.5),
            [ro - ri, 2 * ro * np.tan(np.pi / n), h],
            c,
            T,
            **kw,
        )


def pairs(s, *names):
    return [s.geom(n).id for n in names]


def angle(u):
    return math.degrees(math.acos(max(-1.0, min(1.0, u))))


class Apparatus(Fixture):
    """Common passive bench, immutable public drawing and contact-trace recorder."""

    revision = "scientific-30.1"
    ports = ()
    handles = ()
    fields = {}
    monitor_pairs = {}
    tool_limit = 0.10
    internal_limit = 0.10

    def configure(self, seed, public, **hidden):
        self.robot = hardware(self.key)
        self.seed = int(seed)
        self.layout = dict(public=public, seed=int(seed), assembly=hidden)
        self.instruction = public

    def assemble(self, root):
        materials(root)
        w = table(root, self.key)
        self.build(w, root)

    def bind(self, m, d, arms):
        super().bind(m, d, arms)
        self.grips = {k: m.geom(k).id for k in self.handles}
        self.handle_ids = {g: name for name, g in self.grips.items()}
        self.watched = {}
        for n, (a, b) in self.monitor_pairs.items():
            aa, bb = ([g] if isinstance(g, str) else g for g in (a, b))
            for i in aa:
                for j in bb:
                    key = tuple(sorted(pairs(m, i, j)))
                    if key in self.watched:
                        raise ValueError(("repeated pair", i, j))
                    self.watched[key] = n
        self.units = dict(wrong="bit", pads="bit", depth="mm", internal="mm", load="N")
        for n in self.grips:
            self.units["held/" + n] = "bit"
            self.units["force/" + n] = "N"
        for n in self.monitor_pairs:
            self.units[n] = "N"
        for n, unit in self.fields.items():
            if n in self.units:
                raise ValueError("duplicate channel " + n)
            self.units[n] = unit
        self.empty = {n: 0.0 for n in self.units}
        self.addr = {m.joint(i).name: int(m.jnt_qposadr[i]) for i in range(m.njnt)}
        self.dof = {m.joint(i).name: int(m.jnt_dofadr[i]) for i in range(m.njnt)}
        self.geom = {m.geom(i).name: i for i in range(m.ngeom) if m.geom(i).name}
        self.bodies = {m.body(i).name: i for i in range(m.nbody) if m.body(i).name}
        self.ready(m, d)

    def ready(self, m, d):
        pass

    def q(self, d, name):
        return float(d.qpos[self.addr[name]])

    def mm(self, d, name):
        return d.qpos[self.addr[name]] * 1000.0

    def deg(self, d, name):
        return math.degrees(d.qpos[self.addr[name]])

    def xyz(self, d, n):
        return d.geom_xpos[self.geom[n]] * 1000.0

    def pos(self, d, n):
        return d.xpos[self.bodies[n]] * 1000.0

    def R(self, d, n):
        return d.xmat[self.bodies[n]].reshape(3, 3)

    def U(self, d, n):
        return d.geom_xmat[self.geom[n]].reshape(3, 3)

    def read(self, m, d):
        # Elliptical friction cone. First scalar at each constraint address is its normal force.
        data = self.empty.copy()
        contact = d.contact
        pads = 0
        for idx in range(d.ncon):
            pair = contact[idx]
            if pair.efc_address < 0:
                continue
            a, b = int(pair.geom[0]), int(pair.geom[1])
            pressure = float(d.efc_force[pair.efc_address])
            if self.hands[a] or self.hands[b]:
                if not self.hands[a]:
                    a, b = b, a
                data["depth"] = max(data["depth"], -1000 * pair.dist)
                if pressure < 1e-6:
                    continue
                mask = int(self.pads[a])
                pads |= mask
                data["load"] += pressure
                hit = self.handle_ids.get(b)
                if not mask or hit is None:
                    data["wrong"] = 1
                else:
                    data["force/" + hit] += pressure
                    data["held/" + hit] = int(data["held/" + hit]) | mask
            else:
                data["internal"] = max(data["internal"], -1000 * pair.dist)
                if self.watched:
                    tag = self.watched.get((a, b) if a < b else (b, a))
                    if tag:
                        data[tag] += pressure
        data["pads"] = pads
        values = self.measure(m, d, data)
        if values.keys() != self.fields.keys():
            raise ValueError(("missing measurement", values.keys() ^ self.fields.keys()))
        data.update(values)
        return data

    def status(self, m, d):
        r = self.read(m, d)
        return {
            k: round(v, 5)
            for k, v in r.items()
            if v != 0 and (not k.startswith("force/") or v > 0.01)
        }


def evaluation(trace, scene):
    v = Evidence(trace, scene.units)
    v.require(not v["wrong"].any(), "off_handle")
    v.require(v["depth"].max() <= scene.tool_limit, "pad_penetration")
    v.require(v["internal"].max() <= scene.internal_limit, "assembly_penetration")
    return v


def gripped(v, name, arm=0, threshold=0.05):
    bits = 3 << (2 * arm)
    return ((v["held/" + name].astype(int) & bits) == bits) & (v["force/" + name] > threshold)


def certify(v, **metrics):
    return v.finish(
        robot_penetration_mm=v["depth"].max(),
        mechanism_penetration_mm=v["internal"].max(),
        peak_grip_N=v["load"].max(),
        **metrics,
    )


def terminal(v, mask, ms, reason="hold"):
    ok, duration = v.terminal(mask & (v["pads"] == 0), ms)
    v.require(ok, reason)
    return duration


def transfer(s, i, p, R, gap, seconds=1.7, bow=0.0, name="access"):
    """Smoothly take up a side approach after solving endpoint IK on the private arm model."""
    from ..core import ease

    a = s.chains[i]
    p = np.asarray(p, dtype=float)
    q0 = s.q[i].copy()
    q1 = a.solve(0.001 * p, R, q0)
    g = s.gap[i]
    steps = round(s.hz * seconds)
    for tick in range(1, steps + 1):
        t = ease(tick / steps)
        mid = q0 + t * (q1 - q0)
        mid[1:3] += bow * 4 * t * (1.0 - t)
        s.joints[i] = s.q[i] = mid
        s.gap[i] = g + t * (gap - g)
        s.tick()
    s.targets[i] = (p, R)
    s.bias[i][:] = 0.0
    s.wait(0.2, name)
