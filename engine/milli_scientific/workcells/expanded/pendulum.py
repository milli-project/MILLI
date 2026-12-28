"""S28. PASCO 012-07569C shows cylindrical bobs suspended from V-shaped bifilar cord.
Cord length and radii are benchmark dimensions. A central infrared ray tests each occluder.
"""

import math
import numpy as np
import mujoco as mj
from .platform import (
    body,
    box,
    cyl,
    shaft,
    shape,
    ball,
    slide,
    ratio,
    PART,
    HANDS,
    FIXED,
    I,
    EX,
    EY,
    EZ,
    X,
    Y,
    rot,
    Apparatus,
    evaluation,
    gripped,
    certify,
    blocks,
    transfer,
)
from .dials import thread
from .scope import xy

O = np.array([417.0, 48.0, 416.0])
LEVER = 325.0
ARC = 52.0
R = 12.5
H = 28.0
KEY = np.array([338.0, -114.0, 91.0])
SPAN = 61.0
SIGHT = 6.0


def frame(w):
    box(w, "floor", [410.0, -6.0, 9.0], [306.0, 325.0, 12.0], "grey")
    for i in (-1, 1):
        for j in (-1, 1):
            cyl(w, f"foot{i}{j}", [410.0 + 133.0 * i, -6.0 + 142.0 * j, 1.5], 7.0, 3.0, "rubber")
    for i in (-1, 1):
        box(
            w,
            "base/" + str(i),
            [516.0, 48.0 + i * 57.0, 22.0],
            [67.0, 98.0, 14.0],
            "coal",
            rot("z", -i * 9.0),
        )
    cyl(w, "mount", [536.0, 48.0, 32.5], 19.0, 35.0, "coal")
    cyl(w, "upright", [536.0, 48.0, 255.0], 6.25, 410.0, "bright")
    box(w, "mount/jaw", [515.0, 48.0, 423.0], [28.0, 29.0, 26.0], "coal")
    cyl(w, "clamp", [O[0] + 6.0, O[1], 423.0], 6.0, 156.0, "brushed", X)
    for s in (-1, 1):
        box(w, f"clip{s}", O + [ARC * s, 0.0, 0.8], [10.0, 13.0, 6.4], "anodic")
    cyl(w, "support", [308.0, -114.0, 56.0], 6.25, 82.0, "bright")
    box(w, "spline", [315.0, -114.0, 56.0], [3.0, 14.0, 80.0], "satin", mu=0.88)
    cyl(w, "pedestal", [308.0, -114.0, 24.0], 16.0, 18.0, "coal")


def gate(w, root, z):
    b = body(
        w, "fork", KEY + EZ * z, mass=0.089, dims=(179.0, 163.0, 59.0), com=(65.0, 115.0, -25.0)
    )
    # A counterbalanced travelling slide holds its height during clamping.
    slide(b, "lift", EZ, [-30.0, 30.0], c=3.6, drag=1.32)
    box(b, "toe", [0.0, 0.0, -26.0], [28.0, 23.0, 9.0], "coal", mask=PART)
    box(b, "gib", [-12.0, 0.0, -31.0], [14.0, 23.0, 15.0], "ink", mask=PART)
    box(b, "carrier", [8.0, 77.0, -31.0], [17.0, 143.0, 10.0], "brushed", mask=PART)
    box(b, "gate/cross", [79.0, 156.0, -31.0], [164.0, 18.0, 12.0], "coal", mask=PART)
    for i in (-1, 1):
        x = 79.0 + i * SPAN
        box(b, "gate/" + str(i), [x, 162.0, -8.5], [17.0, 19.0, 33.0], "ink", mask=PART)
        cyl(b, "lens/" + str(i), [x - i * 9.5, 162.0, 0.0], 3.75, 2.0, "coal", X, mask=PART)
    # Axial screw, transverse thrust pad and compliant friction face.
    a = body(b, "key", mass=0.026, dims=(16.0, 16.0, 25.0))
    shaft(a, "turn", EZ, [-2.0, 30.0], c=0.00049, drag=0.0047, inertia=2.8e-6)
    box(a, "handle", [0.0, 0.0, 0.0], [16.0, 16.0, 24.0], "pine", mask=PART, mu=1.12)
    cyl(a, "flange", [0.0, 0.0, -14.0], 12.0, 4.0, "brushed", mask=PART)
    cyl(a, "thread", [0.0, 0.0, -18.75], 3.8, 5.5, "steel", mask=PART)
    f = body(b, "wedge", [-17.24, 0.0, -15.0], mass=0.006, dims=(7.0, 8.0, 8.0))
    slide(f, "push", -EX, [-0.13, 0.6], c=0.7)
    thread(root, "turn", "push", 18.0)
    cyl(f, "pad/spigot", [3.0, 0.0, 0.0], 3.0, 4.0, "brass", X, mask=PART)
    h = body(f, "pad", mass=0.003, dims=(2.0, 11.0, 11.0))
    slide(h, "spring", EX, [-0.21, 0.39], k=10800.0, c=2.75)
    box(
        h,
        "pad/lining",
        [-2.0, 0.0, 0.0],
        [4.0, 11.0, 11.0],
        "rubber",
        mask=PART,
        mu=0.98,
        priority=3,
        solref=".0014 1.09",
        solimp=".986 .999 .000045",
    )


def pendulum(w, root, length, mass, finish):
    # The V cord and eye remain massless. Infer the full tensor and centre of
    # mass from the same chamfered solid used for contact and beam occlusion.
    b = body(w, "oscillator", O)
    shaft(b, "swing", EX, [-23.0, 23.0], c=0.000091)
    for i in (-1, 1):
        a = np.array([ARC * i, 0.0, 0.0])
        v = np.array([0.0, 0.0, -length + H * 0.5 + 6.0]) - a
        Q = rot("y", math.degrees(math.atan2(v[0], v[2])))
        shape(
            b,
            "thread" + str(i),
            "capsule",
            a + v * 0.5,
            [0.42, np.linalg.norm(v) * 0.5 - 3.8],
            "paper",
            Q,
            mask=PART,
            aff=HANDS,
        )
    cyl(b, "eye", [0.0, 0.0, -length + H * 0.5 + 3.0], 2.0, 6.0, finish, mask=PART)
    # One convex shell with a turned .32 mm chamfer. Max chord error 6.7 micrometres.
    from .micrometer import sector, part

    sector(
        root,
        "bob/profile",
        [
            rot("z", 360.0 * (i + 0.5) / 96.0) @ [r, 0.0, s * h]
            for i in range(96)
            for s in (-1, 1)
            for r, h in ((R - 0.32, H * 0.5), (R, H * 0.5 - 0.32))
        ],
    )
    part(b, "bob", [0.0, 0.0, -length], I, "bob/profile", finish, mask=PART, mu=1.23, mass=mass)


class Instrument(Apparatus):
    key = "S28"
    ports = ("alignment",)
    handles = ("handle", "bob")
    fields = dict(
        z="mm",
        delta="mm",
        lock="deg",
        theta="deg",
        omega="deg/s",
        gap="mm",
        centre="mm",
        beam="flag",
        spurious="flag",
        residual="mm",
        passage="mm",
    )
    monitor_pairs = {
        "brake": ("pad/lining", "spline"),
        "foul": (
            ("bob", "thread1", "thread-1", "eye"),
            ("lens/1", "lens/-1", "gate/1", "gate/-1", "gate/cross", "carrier"),
        ),
    }

    def __init__(self, seed=0, *, length=None, grams=None, offset=None):
        rng = np.random.default_rng(seed)
        self.length = (
            (LEVER if not seed else rng.uniform(317.0, 332.0)) if length is None else length
        )
        self.m = (
            (0.108 if not seed else rng.choice([0.108, 0.036, 0.018, 0.014]))
            if grams is None
            else grams * 0.001
        )
        self.z = (
            (
                LEVER
                - self.length
                + (-7.5 if not seed else rng.choice([-1.0, 1.0]) * rng.uniform(4.0, 12.0))
            )
            if offset is None
            else offset
        )
        self.finish = "brass" if self.m > 0.06 else "bright" if self.m > 0.02 else "ivory"
        self.configure(
            seed,
            dict(
                key=(KEY + EZ * self.z).tolist(),
                pivot=O.tolist(),
                width=R * 2.0,
                angle=10.0,
                length=LEVER,
            ),
            length_mm=self.length,
            mass_g=self.m * 1000.0,
            gate=self.z,
        )

    def build(self, w, root):
        frame(w)
        gate(w, root, self.z)
        pendulum(w, root, self.length, self.m, self.finish)

    def ready(self, m, d):
        self.hit = np.zeros(1, np.int32)

    def sense(self, m, d):
        start = self.xyz(d, "lens/-1") + 0.0
        start[0] += 1.02
        end = self.xyz(d, "lens/1")
        dist = mj.mj_ray(m, d, 0.001 * start, EX, None, 1, -1, self.hit)
        valid = 0 <= 1.0e3 * dist < end[0] - 1.0 - start[0]
        return bool(valid and self.hit[0] == self.geom["bob"]), bool(
            valid and self.hit[0] != self.geom["bob"]
        )

    def measure(self, m, d, obs):
        a = self.xyz(d, "bob")
        b = self.xyz(d, "lens/-1")
        u = a[1:] - b[1:]
        beam, bad = self.sense(m, d)
        return dict(
            z=b[2],
            delta=self.mm(d, "lift"),
            lock=self.deg(d, "turn"),
            theta=self.deg(d, "swing"),
            omega=math.degrees(d.qvel[self.dof["swing"]]),
            gap=u[1],
            centre=math.hypot(*u),
            beam=beam,
            spurious=bad,
            residual=a[2] - O[2] + self.length * math.cos(self.q(d, "swing")),
            passage=u[0],
        )

    def expose(self, m, d, cam):
        r = self.measure(m, d, {})
        x, y = xy()
        # Split field on the sighting camera. Pendulum witness band on the left, emitter on the right.
        a = np.where(
            x < 0.0, np.where(abs(y - SIGHT * r["gap"]) < H * 0.5 * SIGHT, 123.0, 194.0), 66.0
        )
        a = np.where((x < 0) & (abs(y - SIGHT * r["gap"]) < 2.5), 32.0, a)
        a = np.where((x > 0) & (abs(y) < 2.5), 232.0, a)
        return np.uint8(a), dict(name=cam, px_mm=SIGHT)

    def indicate(self, m, d):
        yes, bad = self.sense(m, d)
        return dict(interrupted=yes or bad)


def aim(s):
    im, lens = s.photo("alignment", "band")
    j = np.flatnonzero(im[:, 30] < 60.0)
    k = np.flatnonzero(im[:, 190] > 180.0)
    return (k.mean() - j.mean()) / lens["px_mm"]


def drive(
    s,
    g,
    *,
    gain=1.0,
    shift=0.0,
    lock=23.0,
    tilt=51.0,
    az=90.0,
    d=4.0,
    f=-6.0,
    angle=-10.0,
    speed=1.5,
    hold=0.40,
    gap=23.4,
    grip=14.5,
    withdraw=0.46,
    stage=10,
    move=0.0,
    linger=1.77,
):
    s.photo("head", "bench")
    p = np.array(g.key) - EZ * 5.0
    psi = aim(s)
    centre = p[2] + 5.0 + psi
    s.move(p + EZ * 96.0, 1.16, I, 27.0)
    s.move(p, 0.62)
    s.settle(0.23)
    s.pinch(16.4, 0.29)
    s.pinch(grip, 0.41, name="clutch")
    s.require_grip(15.80, 16.2)
    for t in range(4):
        e = (aim(s) + shift) * gain
        if abs(e) < 0.09:
            break
        p += e * EZ
        s.move(p, 0.34 + abs(e) * 0.026)
        s.settle(0.22, name="centre")
    if lock:
        s.move(p, 0.84, rot("z", lock))
    s.wait(0.21)
    s.pinch(29.0, 0.32, name="locked")
    s.move(p + EZ * 54.0, 0.54, I)
    s.wait(0.19, "off")
    if stage == 1:
        return
    P = np.array(g.pivot)
    r = rot("x", tilt) @ rot("z", az)
    local = EZ * (centre - P[2] + f) + EY * d

    def spot(a):
        q = rot("x", a)
        return P + q @ local, q @ r

    b, R = spot(0)
    a = b + R[:, 2] * 48.0
    s.move(np.array([355.0, -76.0, 160.0]), 0.62, rot("x", tilt * 0.56) @ rot("z", az * 0.63), 39.0)
    s.move(a, 1.10, R, 39.0)
    s.wait(0.21, "approach")
    s.move(b, 0.85)
    s.settle(0.26)
    s.pinch(25.65, 0.30)
    s.pinch(gap, 0.46, name="grasp")
    s.require_grip(23.0, 25.3)
    if stage == 2:
        return
    s.path(speed, lambda t: spot(t * angle))
    s.settle(hold, name="rest")
    s.photo("head", "initial-angle")
    if stage == 3:
        return
    e, T = spot(angle)
    if move:
        s.move(*[spot(angle + move)[0], 0.09, spot(angle + move)[1]])
    s.pinch(52.0, 0.09, name="release")
    s.move(e + T[:, 2] * 61.0, withdraw, T)
    s.wait(linger, "crossings")
    s.photo("head", "end")


def score(trace, scene):
    v = evaluation(trace, scene)
    grasp = gripped(v, "bob")
    c = np.flatnonzero(grasp)
    take = c[0] if len(c) else v.N
    v.require(len(c) > 0, "bob")
    v.require(
        gripped(v, "handle")[:take].any() and np.ptp(v["delta"][: max(1, take)]) > 0.25, "move"
    )
    v.require(v["brake"][take:].min() > 0.4, "lock")
    v.require(v["foul"].max() < 0.0001, "foul")
    u = blocks((v["force/bob"] > 1.0e-6) & (abs(v["theta"]) > 3.0))
    i = u[0][1] - 1 if u else v.N
    v.require(bool(u) and i < v.N, "released")
    v.require(abs(abs(v["theta"][i]) - 10.0) <= 0.50, "angle")
    v.require(abs(v["omega"][i]) <= 1.0, "speed")
    drift = np.ptp(v["z"][take:])
    v.require(drift <= 0.20, "drift")
    # The last contact on the pulled side starts a new timing sequence. A hand
    # or string cannot start it, nor can a partial strike span two events.
    v.require((v["force/bob"][i + 1 :] <= 1.0e-6).all(), "touch")
    v.require((v["spurious"][i:] == 0).all(), "false_gate")
    hits = blocks((np.arange(v.N + 1) > i) & (v["beam"] > 0.5))
    complete = [(a, b) for a, b in hits if b <= v.N and not v["beam"][a - 1] and not v["beam"][b]]
    v.require(len(complete) >= 4, "passes")
    centers = []
    dirs = []
    ticks = []
    for a, b in complete[:4]:
        k = a + np.argmin(v["centre"][a:b])
        centers.append(v["centre"][k])
        dirs.append(int(np.sign(v["omega"][k])))
        ticks.append(k)
        v.require(v["passage"][a] * v["passage"][b] < 0, "partial")
    v.require(len(dirs) >= 4 and all(a * b < 0 for a, b in zip(dirs, dirs[1:])), "alternate")
    v.require(bool(centers) and max(centers) <= 1.0, "height")
    clear = (
        (min([a for a, b in hits if a >= complete[3][1]] + [v.N]) - complete[3][1]) * v.ms
        if len(complete) >= 4
        else 0.0
    )
    v.require(clear >= 100, "clear")
    T = ((ticks[2] - ticks[0]) + (ticks[3] - ticks[1])) * 0.5 * v.ms if len(ticks) > 3 else 0.0
    return certify(
        v,
        primary=max(centers, default=abs(v["gap"][-1])),
        degrees=v["theta"][i],
        release_dps=v["omega"][i],
        passes=len(complete),
        clear_ms=clear,
        period_ms=T,
        lock_N=v["brake"][-1],
        drift_mm=drift,
        pitch=v["lock"][-1],
        first=take * v.ms,
        decouple_ms=i * v.ms,
    )
