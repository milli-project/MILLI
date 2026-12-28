"""S04: manually turn the analyzer, sample both sides of extinction and reverse."""

import math
import numpy as np
from .platform import (
    body,
    box,
    cyl,
    slide,
    shaft,
    ratio,
    PART,
    HANDS,
    EX,
    EY,
    EZ,
    X,
    I,
    rot,
    Apparatus,
    gripped,
    terminal,
    certify,
    evaluation,
)
from . import display
from ..core import add, group, mm

CENTER = np.array([425.0, -24.0, 82.0])
PANEL = np.array([310.0, 157.0, 21.5])
BASELINE = 0.00042
RADIUS = 45.0
BEARINGS = (88, 180, 272)


def roller_name(i):
    return f"roller/{i}"


RIMS = tuple(f"rim/{k:02}" for k in range(36))


def annulus(w, root):
    # A single wedge asset instanced for a nonconvex annulus, sharing radial faces.
    # A 0.5-degree outer step keeps the nominal chord sag below 0.33 um.
    pts = []
    for side in (-4.0, 4.0):
        for r, n in ((25.0, 1), (34.0, 20)):
            for a in np.linspace(-5.0, 5.0, n + 1):
                pts.append(rot("x", a) @ [side, 0, r])
    add(group(root, "asset"), "mesh", name="analyzer-sector", vertex=mm(np.asarray(pts).ravel()))
    from ..core import quat

    b = body(w, "analyzer", CENTER, mass=0.115, dims=(10.0, 59.0, 59.0))
    # A planar guide constrains axial travel and tilt only. All radial support
    # must come from the three preloaded rollers, including during a grasp.
    slide(b, "analyzer/y", EY)
    slide(b, "analyzer/z", EZ)
    shaft(b, "analyzer", EX, [-9, 43], c=0.0005, drag=0.0016)
    for i, k in enumerate(RIMS):
        add(
            b,
            "geom",
            name=k,
            type="mesh",
            mesh="analyzer-sector",
            quat=quat(rot("x", i * 10)),
            material="lab-coal",
            group=1,
            contype=PART,
            conaffinity=HANDS | 1,
            density="0",
            solref=".002 1",
            solimp=".96 .998 .0001",
            friction=".21 .000001 .000001",
        )
    cyl(b, "analyzer/film", [0, 0, 0], 25, 1.7, "optic", X, mask=PART)
    box(b, "analyzer/key", [0, 0, 45.0], [18.0, 16.0, 22.0], "pine", mask=PART, mu=1.1)
    box(b, "analyzer/index", [0, 0, 56.1], [14.0, 1.1, 0.20], "paper", mask=0)


def line(w):
    x, y, h = CENTER
    box(w, "polarimeter/bench", [395.0, y, 5.0], [371, 49, 10], "anodic")
    for j, (u, r, z, length, c) in enumerate(
        (
            (255.0, 14, 63, 55.0, "ink"),
            (332.0, 29, 53, 6, "optic"),
            (425.0, 15, 34, 6, "grey"),
            (541.0, 17, 65, 39, "abs"),
        )
    ):
        box(w, f"foot{j}", [u, y, 15], [32, 47, 10], "coal")
        cyl(w, f"holder{j}", [u, y, (z + 20.0) * 0.5], 8.0, z - 20, "satin")
        if j != 2:
            cyl(w, f"optic{j}", [u, y, h], r, length, c, X)
            if j == 1:
                from .platform import ring

                ring(
                    w, "fixed/bezel", [u + length / 2 + 1.0, y, h], 25.0, 30.0, 2.0, "coal", X, n=28
                )
            else:
                cyl(w, f"cap{j}", [u + length / 2 + 1.0, y, h], r + 1.4, 2.0, "coal", X)
                cyl(
                    w,
                    f"port{j}",
                    [u + (1 if j == 0 else -1) * (length / 2 + (2.25 if j == 0 else 0.25)), y, h],
                    7,
                    0.5,
                    "optic",
                    X,
                )
    for i, a in enumerate(BEARINGS):
        R = rot("x", a)
        p = CENTER + R @ [0.0, 0.0, 39.95]
        k = roller_name(i)
        carriage = body(w, k + "/mount", p, mass=0.006, dims=(10, 12, 12))
        # Identical radial springs. With 0.17 mm working compression the
        # lower roller must carry the ring, its own carriage and the
        # downward components of both 88 degree side preloads.
        slide(carriage, k + "/travel", R[:, 2], [-0.08, 0.38], k=7900, rest=-0.12, c=30.0)
        race = body(carriage, k, mass=0.006, dims=(11, 9, 9))
        shaft(race, k + "/spin", EX, c=0.00000033)
        cyl(race, k, [0, 0, 0], 6.0, 10.0, "satin", X, mu=0.21)
        cyl(carriage, k + "/head", [6.0, 0, 0], 2.0, 1.8, "gold", X)
        # Steel backing ears attach to the yoke behind the analyzer.
        box(w, k + "/lug", p + [-10, 0, 0], [6.0, 12.0, 13.0], "coal", R)
    display.hardware(w, PANEL, 7, 1)


class Instrument(Apparatus):
    key = "S04"
    handles = ("analyzer/key",)
    monitor_pairs = {"bearing" + str(i): (roller_name(i), RIMS) for i in range(3)}
    fields = dict(
        deg="deg", encoder="deg", error="deg", normalized="1", power="1", light="bit", omega="deg/s"
    )

    def __init__(self, seed=0, *, offset=None, source=1.0, slip=0.0):
        rng = np.random.default_rng(seed)
        self.offset = (
            (float(rng.uniform(58.0, 73.0)) if seed else 62.7) if offset is None else float(offset)
        )
        self.source = float(source)
        self.slip = float(slip)
        self.configure(
            seed,
            dict(center=CENTER.tolist(), meter=PANEL.tolist(), base=BASELINE),
            azimuth=self.offset,
            supply=self.source,
            pulley_slip=self.slip,
        )

    def build(self, w, root):
        # Adjacent facets can both touch a roller at micrometre depths.
        # Resolve the secondary contact before accepting its normal.
        group(root, "option").set("ccd_tolerance", "1e-10")
        line(w)
        annulus(w, root)
        b = body(w, "encoder", CENTER + [-8.0, -60.0, -24.0], mass=0.018, dims=(11.0, 30.0, 30.0))
        shaft(b, "encoder", EX, c=0.000012)
        cyl(b, "encoder/pulley", [0, 0, 0], 17.0, 6.0, "anodic", X, mask=PART)
        ratio(root, "encoder", "analyzer", 2.0 * (1.0 - self.slip), tau=0.004, imp=".94 .98 .001")
        box(w, "encoder/journal", CENTER + [-16.0, -60.0, -29.0], [8.0, 17.0, 30.0], "coal")
        cyl(w, "encoder/stub", CENTER + [-11.5, -60.0, -24.0], 3.0, 1.0, "steel", X)
        box(w, "encoder/bridge", CENTER + [-8.0, -60.0, -49.0], [29.0, 26.0, 10.0], "coal")
        box(w, "encoder/base", CENTER + [-8.0, -60.0, -68.0], [30.0, 33.0, 28.0], "ink")

    def initial(self, m, d):
        # Start tangent (34 + 6 mm). Let the preloaded carriages settle
        # against the analyzer under gravity without any initial overlap.
        for i in range(len(BEARINGS)):
            d.joint(roller_name(i) + "/travel").qpos[0] = 0.00005

    def ready(self, m, d):
        self.sel = np.array([0, 0, 0, 1, 0, 0], np.uint8)
        self.gid = np.zeros(1, np.int32)
        self.rays = (
            np.array(
                [
                    [283.0, CENTER[1] + dy, CENTER[2] + dh]
                    for dy, dh in [(0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)]
                ]
            )
            * 0.001
        )

    def irradiance(self, m, d):
        import mujoco as mj

        axis = self.deg(d, "analyzer") + self.offset
        dark = abs((axis % 180.0) - 90.0)
        response = math.sin(math.radians(dark)) ** 2
        for start in self.rays:
            dist = mj.mj_ray(m, d, start, EX, self.sel, 1, -1, self.gid)
            if 0.0 <= dist < 0.238:
                return dark, response, 0.0, 0
        return dark, response, BASELINE + self.source * response, int(self.source > 0.99)

    def measure(self, m, d, obs):
        e, r, p, b = self.irradiance(m, d)
        return dict(
            deg=self.deg(d, "analyzer"),
            encoder=self.deg(d, "encoder") * 0.5,
            error=e,
            normalized=r,
            power=p,
            light=b,
            omega=math.degrees(d.qvel[self.dof["analyzer"]]),
        )

    def indicate(self, m, d):
        return dict(belt_deg=round(self.deg(d, "encoder") * 0.5, 2))

    def active(self, m, d):
        p = self.irradiance(m, d)[2]
        return display.names(f"{round(1e6 * p):07d}")


def drive(s, g, *, bias=0.0, reverse=True):
    c = np.asarray(g.center)

    def point(a):
        R = rot("x", a)
        return c + R[:, 2] * (RADIUS - 7.0), R

    def meter():
        code, stats = display.decode(*s.photo("head", "power"), np.array(g.meter), 7, 1)
        volts = float(code) * 1e-6
        s.note("power", input=volts, belt=s.obs["display"]["belt_deg"], **stats)
        return volts

    def seek(target):
        angle = s.obs["display"]["belt_deg"]
        delta = target - angle
        s.path(0.53 + 0.062 * abs(delta), lambda t: point(angle + t * delta))
        s.settle(0.17, name="indexed")
        return meter()

    start = meter()
    guess = math.degrees(math.asin(math.sqrt(np.clip(start - g.base, 0.0, 1.0))))
    p, R = point(0)
    s.move(c + [0, 0, 101], 0.92, I, 30.0)
    s.move(p, 0.62)
    s.settle(0.23)
    s.pinch(16.45, 0.26)
    s.pinch(14.98, 0.42, name="clamp")
    s.require_grip(15.8, 16.12)
    a = seek(guess - 0.65)
    b = seek(guess + 2.45)
    if reverse:
        # Infer which side of the trough was reached by tracking the change after the forward step.
        step = math.degrees(math.asin(math.sqrt(max(0.0, b - g.base))))
        seek(s.obs["display"]["belt_deg"] + (-step if b > a else step) + bias)
    s.pinch(27.0, 0.23, name="released")
    R = s.targets[0][1]
    s.move(c + R[:, 2] * 105.0, 0.61)
    s.move([282.0, -160.0, 175.0], 1.0, I, 46.0)
    s.wait(0.46, name="clear")
    meter()


def score(trace, scene):
    v = evaluation(trace, scene)
    h = gripped(v, "analyzer/key")
    v.require(h.sum() >= v.steps(250), "no_grip")
    v.require(v["normalized"][0] > 0.05 and v["light"][0], "not_bright")
    v.require(all(v[f"bearing{j}"][-1] > 0.02 for j in range(3)), "bearing_unseated")
    v.require(abs(v["encoder"] - v["deg"]).max() < 0.45, "belt_slip")
    if h.any():
        cut = v["deg"][h]
        p = v["power"][h]
        peak = np.argmax(cut)
        v.require(cut[peak] - cut[-1] > 0.45 and cut[peak] - cut[0] > 6, "no_reverse")
        v.require(p[peak] > min(p[: peak + 1]) + 0.00016, "no_bracket")
    active = (
        (v["light"] == 1.0)
        & (v["error"] <= 1.0)
        & (v["normalized"] <= 0.0004)
        & (abs(v["omega"]) < 0.25)
    )
    ms = terminal(v, active, 300)
    return certify(
        v,
        primary=v["error"][-1],
        fraction=v["normalized"][-1],
        hold_ms=ms,
        belt_deg=v["encoder"][-1],
        indication=v["power"][-1],
        support_N=[v[f"bearing{j}"][-1] for j in range(3)],
    )
