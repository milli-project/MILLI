"""S29. A pair of 75 g movable weights on the 380 x 8 mm (28 g) rod.
Lab weight rebuild includes a removable drive key and a real sliding thrust pad.
"""

import math
import numpy as np
from .platform import (
    body,
    box,
    cyl,
    shaft,
    slide,
    PART,
    I,
    EY,
    EZ,
    Y,
    rot,
    Apparatus,
    evaluation,
    gripped,
    certify,
)
from .micrometer import sector, part
from .dials import thread
from .withdraw import withdraw
from ..core import add, group

P = np.array([328.0, 0.0, 65.0])
END = 179.0
STEM = 35.0
LEAD = 7.8
KEY = 16.0
SIDES = ("north", "south")
BORE_FACETS = 100
BORE_RADIUS = 4.30
KEYWAY_HALF_DEG = 27.0
M = (0.054, 0.0105, 0.0045, 0.006)


def fixture(w):
    box(w, "plate", P - EZ * 56.0, [235.0, 430.0, 12.0], "grey")
    for x in (-1, 1):
        for y in (-1, 1):
            cyl(w, f"stud{x}{y}", P + [x * 92.0, y * 189.0, -63.5], 8.0, 3.0, "rubber")
    box(w, "encoder", P - EZ * 35.5, [76.0, 71.0, 29.0], "coal")
    cyl(w, "ring", P - EZ * 18.5, 25.5, 5.0, "steel")
    cyl(w, "bearing", P - EZ * 14.0, 15.0, 4.0, "coal")
    box(w, "rule", P + [95.0, 0.0, -47.0], [18.0, 404.0, 6.0], "ivory")


def weight(root, b, j, r0, mu):
    tag = SIDES[j]
    n = tag + "/"
    g = body(
        b,
        tag,
        [0.0, (-1) ** j * r0, 0.0],
        mass=M[0],
        dims=(26.0, 16.0, 26.0),
        com=(0.0, 0.0, -0.83),
    )
    slide(g, n + "stroke", EY * (-1) ** j, [37.0 - r0, 169.0 - r0], c=0.09, drag=0.0028)
    # Bore radius 4.30. Separate prismatic faces leave the radial keyway open.
    for i in range(BORE_FACETS):
        angle = 360.0 * i / BORE_FACETS
        if abs(angle - 270.0) < KEYWAY_HALF_DEG:
            continue
        Q = Y @ rot("z", angle)
        part(g, n + f"collar{i:02}", [0.0, 0.0, 0.0], Q, "sector", "brass")
    box(g, n + "bridge", [0, 0, 14.95], [15.0, 15.5, 2.0], "brass", mask=PART)
    # A square overcap on a knurled barrel gives the stock gripper two parallel flats.
    h = body(
        g,
        n + "drive",
        [0.0, 0.0, STEM],
        mass=M[1],
        dims=(16.0, 16.0, 25.0),
        com=(0.0, 0.0, -3.0),
    )
    shaft(h, n + "turn", EZ, [-3.0, 33.0], c=0.0003, drag=0.0036, inertia=0.0000028)
    box(h, n + "key", [0.0, 0.0, 0.0], [KEY, KEY, 23.0], "pine", mask=PART, mu=1.22)
    cyl(h, n + "crown", [0.0, 0.0, -13.5], 11.5, 4.0, "coal", mask=PART)
    cyl(h, n + "screw", [0.0, 0.0, -17.2], 3.3, 3.4, "steel", mask=PART)
    a = body(g, n + "ram", [0, 0, 7.58], mass=M[2], dims=(5.0, 5.0, 6.0))
    slide(a, n + "push", -EZ, [-0.13, 0.39], c=0.92)
    thread(root, n + "turn", n + "push", LEAD)
    cyl(a, n + "piston", [0, 0, 3.52], 2.0, 5.5, "steel", mask=PART)
    w = body(a, n + "shoe", mass=M[3], dims=(4.0, 6.0, 3.5))
    slide(w, n + "preload", EZ, [-0.18, 0.31], k=8600.0, c=10.8)
    box(
        w,
        n + "shoe",
        [0.0, 0.0, -1.5],
        [3.4, 7.0, 4.0],
        "brass",
        mask=PART,
        mu=mu,
        priority=4,
        solref=".0013 1.16",
        solimp=".992 .9995 .000032",
        friction=f"{mu} .000003 .000001",
    )
    # Bearing and sliding bushing give no radial holding force. Only the shoe provides the clamp.
    add(
        group(root, "contact"),
        "pair",
        geom1=n + "shoe",
        geom2="rod",
        condim=3,
        friction=f"{mu} {mu} .000024 .000003 .000003",
        solimp=".966 .993 .000085",
        solref=".0025 1.08",
        solreffriction=".0016 1.10",
    )


def rotor(w, root, r0, mu, drag):
    b = body(w, "rotor", P, mass=0.028, dims=(7.0, 380.0, 7.0))
    shaft(b, "angle", EZ, c=drag, inertia=0.000014)
    sector(
        root,
        "sector",
        [
            [r, s * r * math.tan(math.pi / BORE_FACETS), y]
            for r in (BORE_RADIUS, 14.0)
            for s in (-1.0, 1.0)
            for y in (-7.75, 7.75)
        ],
    )
    sector(
        root,
        "carbon",
        [
            rot("y", 360.0 * (k + 0.5) / 64.0) @ [4.0, y, 0.0]
            for y in (-190.0, 190.0)
            for k in range(64)
        ],
    )
    part(b, "rod", [0.0, 0.0, 0.0], I, "carbon", "coal", mu=1.12)
    cyl(b, "shaft", [0.0, 0.0, -9.0], 10.0, 6.0, "steel", mask=PART)
    box(b, "boss", [0.0, 0.0, -4.97], [26.0, 25.0, 2.0], "brushed", mask=PART)
    for j in (0, 1):
        weight(root, b, j, r0[j], mu)


class Instrument(Apparatus):
    key = "S29"
    handles = ("rod", "north/key", "south/key")
    fields = dict(
        theta="deg",
        omega="deg/s",
        touch="mm",
        diff="mm",
        target="mm",
        error="mm",
        moment="kg m2",
    )
    monitor_pairs = {}
    for n in SIDES:
        monitor_pairs[n + "/pressure"] = (n + "/shoe", "rod")
        fields.update(
            {
                n + "/r": "mm",
                n + "/speed": "mm/s",
                n + "/turn": "deg",
                n + "/advance": "um",
                n + "/gap": "um",
            }
        )

    def __init__(self, seed=0, *, start=None, target=None, friction=0.61, drag=0.00014):
        rng = np.random.default_rng(seed)
        self.home_r = np.array(
            start
            if start is not None
            else (
                [78.0, 137.0] if not seed else [rng.uniform(63.0, 81.0), rng.uniform(127.0, 141.0)]
            )
        )
        self.target = (
            target if target is not None else (107.0 if not seed else rng.integers(95, 116).item())
        )
        self.mu = friction
        self.drag = drag
        self.configure(
            seed,
            dict(
                centre=P.tolist(),
                target=self.target,
                end=END,
                stem=STEM,
                length=380.0,
                width=8.0,
                mass=75.0,
            ),
            r=self.home_r.tolist(),
            friction=friction,
            rotary_viscous=drag,
            rod_grams=28.0,
            weights=list(M),
        )

    def build(self, w, root):
        fixture(w)
        rotor(w, root, self.home_r, self.mu, self.drag)

    def ready(self, m, d):
        self.com = np.array(
            [[self.bodies[tag + n] for n in ("", "/drive", "/ram", "/shoe")] for tag in SIDES]
        )
        self.weights = np.array(M) / sum(M)

    def radii(self, d):
        com = (self.weights @ d.xipos[self.com]) * 1000.0
        return np.linalg.norm((com - P)[:, :2], axis=1)

    def measure(self, m, d, obs):
        r = self.radii(d)
        hit = 0.0
        if obs["held/rod"]:
            f = [
                abs((d.contact[j].pos * 1000.0 - P) @ self.R(d, "rotor")[:, 1])
                for j in range(d.ncon)
                if self.geom["rod"] in d.contact[j].geom and self.hands[d.contact[j].geom].any()
            ]
            hit = min(f, default=0.0)
        out = dict(
            theta=self.deg(d, "angle"),
            omega=math.degrees(d.qvel[self.dof["angle"]]),
            touch=hit,
            diff=r[0] - r[1],
            target=self.target,
            error=max(abs(r - self.target)),
            moment=0.028 * 0.38**2 / 12.0 + 0.000014 + sum(M) * 1e-6 * (r @ r),
        )
        for j, n in enumerate(SIDES):
            out.update(
                {
                    n + "/r": r[j],
                    n + "/speed": d.qvel[self.dof[n + "/stroke"]] * 1000.0,
                    n + "/turn": self.deg(d, n + "/turn"),
                    n + "/advance": self.mm(d, n + "/push") * 1000.0,
                    n + "/gap": self.mm(d, n + "/preload") * 1000.0,
                }
            )
        return out

    def indicate(self, m, d):
        return dict(
            mark=[round(x * 20.0) / 20.0 for x in self.radii(d)],
            encoder=round(self.deg(d, "angle"), 3),
            screw=[round(self.deg(d, n + "/turn"), 2) for n in SIDES],
        )


def drive(
    s,
    g,
    *,
    errors=(0.0, 0.0),
    lock=(25.0, 25.0),
    hold=6.0,
    press=13.65,
    yaw=-90.0,
    flick=76.0,
    finish=3.5,
    stage=10,
    torque=0.43,
    height=0.0,
    az=0.0,
    coil=0.20,
):
    s.photo("head", "entry")

    def read():
        return s.obs["display"]

    def point(j, r, z, phi):
        Q = rot("z", phi)
        return np.array(g.centre) + Q[:, 1] * ((-1) ** j * r) + EZ * z

    def catch(j):
        q = read()["encoder"]
        r = rot("z", q + yaw)
        p = point(j, g.end, -3.0 + height, q)
        s.move(p + EZ * 68.0, 0.94, r, 28.0, i=j)
        s.move(p, 0.63, i=j)
        s.settle(0.23, j)
        s.pinch(8.63, 0.34, j)
        s.pinch(hold, 0.46, j, "brace")
        s.require_grip(7.8, 8.13, j)
        return q

    def back(j, z=70.0):
        s.pinch(25.0, 0.33, j, "free")
        withdraw(
            s, j, [298.0, (-1) ** j * 213.0, 148.0], 0.74, 29.0,
            g.centre[2] + g.stem + 20.0, lift=(z, 0.57),
        )

    def slide_to(j, err, turn):
        a = read()
        u = a["mark"][j]
        q = a["encoder"]
        b = g.stem - 3.6
        p = point(j, u, b, q)
        Q = rot("z", q + az)
        s.move(p + EZ * 39.0, 0.92, Q, 26.0, i=j)
        s.move(p, 0.59, i=j)
        s.settle(0.23, j)
        s.pinch(16.53, 0.34, j)
        s.pinch(press, 0.44, j, "weight")
        s.require_grip(15.8, 16.22, j)
        for _ in range(4):
            a = read()
            d = g.target + err - a["mark"][j]
            if abs(d) < 0.05:
                break
            u += d
            q = a["encoder"]
            p = point(j, u, b, q)
            s.move(p, 0.34 + abs(d) * 0.017, rot("z", q + az), i=j)
            s.settle(0.22, j, "align")
        if turn:
            s.move(p, 0.39 + 0.028 * abs(turn), rot("z", q + az + turn), i=j)
            s.settle(0.22, j, "secure")
        s.note("lock", weight=j, mm=read()["mark"][j], angle=read()["screw"][j])
        back(j, 41.0)

    # Restrain opposite ends of the rod itself, one gripper at a time.
    catch(1)
    slide_to(0, errors[0], lock[0])
    if stage == 1:
        return
    catch(0)
    back(1)
    slide_to(1, errors[1], lock[1])
    if stage == 2:
        return
    back(0)
    s.wait(0.37, "locked")
    s.photo("head", "symmetry")
    if flick:
        q = catch(0)
        n = round(torque * s.hz)
        t0 = n / s.hz
        for i in range(1, n + 1):
            t = i / s.hz
            a = q + (0.5 * flick * t * t / t0)
            s.cart(0, point(0, g.end, -3.0 + height, a), rot("z", yaw + a))
            s.tick()
        s.note("launch")
        n = round(coil * s.hz)
        for i in range(1, n + 1):
            t = i / s.hz
            a = q + (0.5 * t0 + t) * flick
            v = height + max(0.0, t - 0.035) * 225.0
            s.cart(
                0,
                point(0, g.end, -3.0 + v, a),
                rot("z", yaw + a),
                min(47.0, hold + 284.0 * t),
            )
            s.tick()
        s.note("coast")
        withdraw(
            s, 0, [298.0, 213.0, 148.0], 0.91, 31.0,
            g.centre[2] + g.stem + 20.0, lift=(41.0, 0.40),
        )
    s.wait(finish, "free-run")
    s.photo("head", "end")


def score(trace, scene):
    v = evaluation(trace, scene)
    both = np.minimum(v["north/pressure"], v["south/pressure"]) > 0.35
    for j, n in enumerate(SIDES):
        held = gripped(v, n + "/key", j)
        fixed = gripped(v, "rod", 1 - j)
        v.require((held & fixed).any() and ((~held) | fixed).all(), "brace/" + n)
        v.require(
            np.ptp(v[n + "/r"]) > 5.0 and (held & (abs(v[n + "/speed"]) > 2.0)).any(),
            "move/" + n,
        )
        v.require(v[n + "/pressure"][-1] > 0.35 and v[n + "/turn"][-1] > 12.0, "screw/" + n)
    hit = v["held/rod"] > 0
    v.require(not hit.any() or (v["touch"][hit] > 151.0).all(), "end")
    hands = np.flatnonzero((v["pads"] > 0) | (v["wrong"] > 0))
    a = min(v.N, hands[-1] + 1) if len(hands) else v.N
    v.require(both[a:].all(), "preload")
    v.require((abs(v["diff"][a:]) <= 0.30).all(), "matching")
    v.require((v["error"][a:] <= 0.5).all(), "target")
    slip = max(np.ptp(v[n + "/r"][a:]) for n in SIDES)
    v.require(slip <= 0.20, "slip")
    t = v["theta"][a:]
    direction = 1.0 if t[-1] >= t[0] else -1.0
    sweep = (t[-1] - t[0]) * direction
    v.require(sweep >= 180.0 and (v["omega"][a:] * direction > 0.0).all(), "turn")
    v.require(
        (
            both
            & hit
            & (abs(v["omega"]) > 7.0)
            & (v["force/north/key"] < 0.001)
            & (v["force/south/key"] < 0.001)
        ).any(),
        "flick",
    )
    return certify(
        v,
        primary=v["error"][a:].max(),
        mismatch_mm=abs(v["diff"][a:]).max(),
        slip_mm=slip,
        free_degrees=sweep,
        north_mm=v["north/r"][-1],
        south_mm=v["south/r"][-1],
        speed=v["omega"][a],
        least_N=min(v[n + "/pressure"][a:].min() for n in SIDES),
        moment=v["moment"][-1],
    )
