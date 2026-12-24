"""S30. CPA224S envelope on three loaded contacts. The liquid level is a damped
small-angle float analogue. The optical witness is opposite the proof mass."""

import math
import numpy as np
from .platform import (
    free,
    body,
    box,
    cyl,
    ball,
    ring,
    shaft,
    slide,
    ratio,
    PART,
    I,
    EX,
    EY,
    EZ,
    rot,
    Apparatus,
    evaluation,
    gripped,
    certify,
    terminal,
)
from .dials import thread
from .micrometer import part, sector
from .scope import xy

ORIGIN = np.array([319.0, 0.0, 28.0])
B = 86.0
D = 282.0
RADIUS = 622.0
PITCH = 1.50
BEARING_SECTORS = 64
STEM_RADIUS = 5.0
BORE_RADIUS = STEM_RADIUS + 0.02  # Radial relief of this fixture, independent of axial play.
Z = 51.0
CELL = np.array([40.0, 40.0, 59.0])
NAMES = ("left", "right")
SIZE = 18.0
PIX = 17.0


def base(w):
    box(
        w,
        "stone",
        ORIGIN + [137.0, 0.0, -11.0],
        [437.0, 331.0, 22.0],
        "abs",
        mu=0.95,
        solref=".0012 1.18",
        solimp=".993 .999 .000021",
    )
    for x in (-1, 1):
        for y in (-1, 1):
            cyl(
                w,
                f"isolator{x}{y}",
                ORIGIN + [137.0 + 193 * x, 142.0 * y, -25.0],
                14.0,
                6.0,
                "rubber",
            )


def enclosure(c):
    # W213, D342, H340, d80 pan with a 232 mm chamber above it. CPA manual.
    box(c, "balance", [168.0, 0.0, 47.0], [264.0, 213.0, 55.0], "ivory", mask=PART)
    box(c, "bench", [168.0, 0.0, 78.5], [263.0, 206.0, 8.0], "aluminum", mask=PART)
    box(c, "console", [4.0, 0.0, 35.0], [64.0, 104.0, 37.0], "ivory", mask=PART)
    box(c, "display", [2.0, 0.0, 54.7], [48.0, 92.0, 2.4], "ink", mask=PART)
    box(c, "spine", [307.0, 0.0, 175.0], [14.0, 199.0, 310.0], "ivory", mask=PART)
    box(c, "back", [279.0, 0.0, 206.25], [42.0, 199.0, 247.5], "grey", mask=PART)
    box(c, "top", [217.0, 0.0, 335.0], [194.0, 203.0, 10.0], "ivory", mask=PART)
    box(c, "guard/face", [121.0, 0.0, 206.25], [2.0, 196.0, 247.5], "glass", mask=PART)
    for s in (-1, 1):
        box(
            c,
            f"guard/{s}",
            [190.0, s * 99.0, 206.25],
            [136.0, 2.0, 247.5],
            "glass",
            mask=PART,
        )
        box(
            c,
            f"pull/{s}",
            [162.0, s * 103.0, 183.0],
            [50.0, 6.0, 9.0],
            "anodic",
            mask=PART,
        )
        box(
            c,
            f"corner/{s}",
            [123.0, s * 100.0, 206.25],
            [6.0, 5.0, 247.5],
            "brushed",
            mask=PART,
        )
    cyl(c, "seat", [190.0, 0.0, 85.5], 52.0, 6.0, "coal", mask=PART)
    cyl(c, "mount", [190.0, 0.0, 91.0], 13.0, 5.0, "steel", mask=PART)
    cyl(c, "pan", [190.0, 0.0, 95.75], 40.0, 4.5, "bright", mask=PART)
    # Fixed rear support bears on the stone, without a weld or virtual guide.
    cyl(c, "back/land", [D, 0.0, 14.5], 11.0, 10.0, "coal", mask=PART)
    ball(
        c,
        "back/toe",
        [D, 0.0, 6.0],
        6.0,
        "rubber",
        mask=PART,
        mu=0.91,
        priority=4,
        solref=".0014 1.1",
        solimp=".993 .999 .00004",
    )


def foot(c, root, j, initial, mu, wear):
    n = NAMES[j]
    y = B * (-1) ** j
    # The boss has a through bore for the translating stem. The arm meets its outside flat.
    box(c, n + "/nose", [24.0, y, 24.0], [24.0, 34.0, 12.0], "ivory", mask=PART)
    for i in range(BEARING_SECTORS):
        part(
            c,
            f"{n}/bearing/{i:02}",
            [0, y, 24.0],
            rot("z", 360 * i / BEARING_SECTORS),
            "foot/bearing",
            "brushed",
            mu=0.62,
        )
    a = body(
        c,
        n + "/knob",
        [0.0, y, Z],
        mass=0.042,
        com=[0.0, 0.0, -6.0],
        dims=(26.0, 26.0, 31.0),
    )
    shaft(a, n + "/angle", EZ, [-212.0, 212.0], c=0.0014, drag=0.0124, inertia=0.000017)
    box(
        a,
        n + "/handle",
        [0.0, 0.0, 0.0],
        [SIZE, SIZE, 25.0],
        "pine",
        mask=PART,
        mu=1.24,
    )
    cyl(a, n + "/rim", [0.0, 0.0, -15.0], 15.0, 5.0, "coal", mask=PART)
    cyl(a, n + "/stub", [0.0, 0.0, -18.5], 5.0, 2.0, "steel", mask=PART)
    b = body(c, n + "/nut", [0.0, y, -initial], mass=0.011, dims=(10.0, 10.0, 9.0))
    slide(b, n + "/screw", -EZ, [-1.1, 1.1], c=3.9)
    thread(root, n + "/angle", n + "/screw", 1.0e3 * PITCH / 360.0)
    cyl(b, n + "/threads", [0.0, 0.0, 19.45], STEM_RADIUS, 18.1, "steel", mask=PART)
    h = body(b, n + "/gimbal", mass=0.021, dims=(14.0, 14.0, 10.0), com=[0, 0, 6.0])
    slide(h, n + "/clearance", EZ, [-wear * 0.5, wear * 0.5], c=8.0, k=1900.0)
    ball(
        h,
        n + "/toe",
        [0.0, 0.0, 6.0],
        6.0,
        "rubber",
        mask=PART,
        mu=mu,
        priority=4,
        solref=".0014 1.1",
        solimp=".993 .999 .00004",
    )


def bubble(c, root, drag):
    cyl(c, "vial", CELL - EZ * 2.0, 12.5, 5.0, "brass", mask=PART)
    cyl(c, "window", CELL + [0.0, 0.0, 1.2], 11.5, 1.4, "acrylic", mask=PART)
    m = 0.0024
    v = 0.00002
    b = body(c, "liquid", CELL, mass=m, dims=(5.0, 5.0, 5.0))
    a = body(c, "air", CELL, mass=v, dims=(5.0, 5.0, 5.0))
    for n, u in zip(("x", "y"), (EX, EY)):
        slide(b, n + "/liquid", u, [-6.7, 6.7], k=(m - v) * 9810.0 / RADIUS, c=drag)
        slide(a, n + "/bubble", u, [-6.8, 6.8], c=0.00001)
        ratio(root, n + "/bubble", n + "/liquid", -1.0)
    cyl(a, "meniscus", [0.0, 0.0, 0.28], 2.20, 0.45, "ceramic", mask=0)
    ring(c, "bullseye", CELL + [0.0, 0.0, 2.0], 3.4, 3.6, 0.10, "ink", n=32, mask=0)


def build(w, root, gap, mu, wear, drag):
    base(w)
    # Set only the pre-settle assembly pose. Every foot is independently free to separate.
    h = np.mean(gap) - wear * 0.5
    angle = math.degrees(math.atan(h / D))
    roll = math.degrees(math.atan((gap[0] - gap[1]) / (2.0 * B)))
    c = free(
        w,
        "chassis",
        ORIGIN + EZ * (h + 0.027),
        6.34958,
        (320.0, 206.0, 257.0),
        com=(155.0, 0.0, 111.0),
        Q=rot("y", angle) @ rot("x", roll),
    )
    enclosure(c)
    sector(
        root,
        "foot/bearing",
        [
            [r, sign * r * math.tan(math.pi / BEARING_SECTORS), z]
            for r in (BORE_RADIUS, 12.0)
            for sign in (-1, 1)
            for z in (-7.5, 7.5)
        ],
    )
    for j in range(2):
        foot(c, root, j, gap[j], mu, wear)
    bubble(c, root, drag)


class Instrument(Apparatus):
    key = "S30"
    handles = ("left/handle", "right/handle")
    ports = ("vial",)
    fields = dict(
        ax="deg",
        ay="deg",
        yaw="deg",
        x="mm",
        y="mm",
        radial="mm",
        vx="mm/s",
        vy="mm/s",
        drift="mm",
        dx="mm",
        dy="mm",
        left="mm",
        right="mm",
        turn0="deg",
        turn1="deg",
        lag="mm",
    )
    monitor_pairs = {n + "/load": (n + "/toe", "stone") for n in NAMES + ("back",)}

    def __init__(self, seed=0, *, legs=None, mu=None, wear=None, drag=None):
        rng = np.random.default_rng(seed)
        if legs is None:
            if not seed:
                legs = (0.28, -0.19)
            else:
                signs = np.array([[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]])[
                    (seed - 1) % 4
                ]
                legs = signs * rng.uniform(0.135, 0.330, 2)
        self.legs = np.array(legs, dtype=float)
        self.mu = (0.91 if not seed else rng.uniform(0.71, 1.04)) if mu is None else mu
        self.wear = (0.018 if not seed else rng.uniform(0.010, 0.046)) if wear is None else wear
        self.drag = (0.014 if not seed else rng.uniform(0.012, 0.016)) if drag is None else drag
        self.configure(
            seed,
            dict(
                left=(ORIGIN + [0, B, Z]).tolist(),
                right=(ORIGIN + [0, -B, Z]).tolist(),
                spacing=2 * B,
                base=D,
                lead=PITCH,
                curvature=RADIUS,
                radius=2.20,
            ),
            lengths_mm=self.legs.tolist(),
            friction=self.mu,
            play_mm=self.wear,
            viscous=self.drag,
        )

    def build(self, w, root):
        build(w, root, self.legs, self.mu, self.wear, self.drag)

    def measure(self, m, d, obs):
        t = self.R(d, "chassis")
        p = self.pos(d, "chassis") - ORIGIN
        x, y = (self.mm(d, n + "/bubble") for n in ("x", "y"))
        ax = math.degrees(math.asin(float(np.clip(t[2, 0], -1.0, 1.0))))
        ay = math.degrees(math.asin(float(np.clip(t[2, 1], -1.0, 1.0))))
        legs = [
            self.legs[j] + self.mm(d, n + "/screw") - self.mm(d, n + "/clearance")
            for j, n in enumerate(NAMES)
        ]
        return dict(
            ax=ax,
            ay=ay,
            yaw=math.degrees(math.atan2(t[1, 0], t[0, 0])),
            x=x,
            y=y,
            radial=math.hypot(x, y),
            vx=d.qvel[self.dof["x/bubble"]] * 1000.0,
            vy=d.qvel[self.dof["y/bubble"]] * 1000.0,
            drift=math.hypot(p[0], p[1]),
            dx=p[0],
            dy=p[1],
            left=legs[0],
            right=legs[1],
            turn0=self.deg(d, "left/angle"),
            turn1=self.deg(d, "right/angle"),
            lag=math.hypot(x - t[2, 0] * RADIUS, y - t[2, 1] * RADIUS),
        )

    def expose(self, m, d, cam):
        x, y = xy()
        dx, dy = (self.mm(d, n + "/bubble") * PIX for n in ("x", "y"))
        z = np.hypot(x - dx, y - dy) / PIX
        r = np.hypot(x, y) / PIX
        a = np.where(r < 6.8, 151.0 + 0.13 * y, 17.0)
        a = np.where(z < 2.20, 223.0 + 13.0 * np.cos(z), a)
        a = np.where(abs(z - 2.2) < 0.12, 79.0, a)
        a = np.where(abs(r - 3.5) < 0.068, 48.0, a)
        return np.uint8(np.clip(a, 0.0, 255.0)), dict(name=cam, pixels_mm=PIX)


def observe(s):
    im, lens = s.photo("vial", "spirit-level")
    x, y = xy()
    air = im > 207
    if air.sum() < 120.0:
        raise RuntimeError("no bubble edge")
    return np.array([x[air].mean(), y[air].mean()]) / lens["pixels_mm"]


def drive(
    s,
    g,
    *,
    limit=28.0,
    turns=9,
    goals=(0.0, 0.0),
    scale=1.0,
    tilt=0.0,
    grip=15.75,
    wait=1.13,
    final=1.7,
    mount=0.0,
    stage=9,
    only=-1,
):
    s.photo("head", "start")
    s.wait(0.92)
    setting = [0.0, 0.0]
    last = -1
    for j in range(turns):
        m = observe(s)
        err = np.array(
            [(-m[0] * g.base + i * m[1] * g.spacing * 0.5) / g.curvature for i in (1.0, -1.0)]
        )
        delta = err - np.asarray(goals)
        i = only if only >= 0 else (0 if abs(delta[0]) >= abs(delta[1]) else 1)
        if last == i and abs(delta[1 - i]) > 0.065 and only < 0:
            i = 1 - i
        if abs(delta[i]) < 0.023:
            break
        a = (setting[i] + 45.0) % 90.0 - 45.0
        step = float(np.clip(-360.0 * delta[i] / g.lead * scale, -limit, limit))
        p = np.array(g.left if i == 0 else g.right) - EZ * (4.0 - mount) + [0, 0, err[i]]
        r = rot("z", a + tilt)
        if not j:
            s.move([283.0, -155.0, 134.0], 0.95, I, 31.0)
        top = p + EZ * (124.0 - p[2])
        s.move(top, 1.10 if last != i else 0.79, r, 29.0)
        s.move(p, 0.62)
        s.settle(0.25)
        s.pinch(18.60, 0.33)
        s.pinch(grip, 0.43, name="engage")
        s.require_grip(17.79, 18.27)
        if stage == 1:
            return
        u = p + EZ * (g.lead * step / 360.0)
        s.move(u, 0.45 + 0.025 * abs(step), rot("z", a + tilt + step))
        s.settle(0.24, name="level")
        setting[i] += step
        s.pinch(30.0, 0.39, name="withdraw")
        s.move(top, 0.57)
        s.wait(wait, "read")
        s.note("foot", sample=m.tolist(), step=step, side=i)
        last = i
    s.move([281.0, -183.0, 132.0], 1.28, I, 32.0)
    s.wait(final, "clear")
    observe(s)
    s.photo("head", "centred")


def score(trace, scene):
    v = evaluation(trace, scene)
    for j, n in enumerate(NAMES):
        use = gripped(v, n + "/handle")
        turning = np.abs(np.gradient(v["turn" + str(j)]) * 2000.0) > 0.5
        v.require((use & turning).any() and np.ptp(v["turn" + str(j)]) > 5.0, "turned/" + n)
    minimum = np.minimum.reduce([v[n + "/load"] for n in NAMES + ("back",)])
    v.require(abs(v["yaw"]).max() <= 0.20 and v["drift"].max() <= 0.50, "base")
    v.require(minimum.min() > 0.10, "load")
    ok = (abs(v["ax"]) <= 0.05) & (abs(v["ay"]) <= 0.05)
    center = v["radial"] <= 0.30
    v.require(ok[-1], "attitude")
    v.require(center[-1], "bubble")
    ms = terminal(
        v,
        (v["pads"] == 0) & (minimum > 0.1) & ok & center & (np.hypot(v["vx"], v["vy"]) <= 0.25),
        500,
        "hold",
    )
    return certify(
        v,
        primary=v["radial"][-1],
        ax_deg=v["ax"][-1],
        ay_deg=v["ay"][-1],
        min_load=minimum.min(),
        drift=v["drift"].max(),
        lag=v["lag"][-1],
        hold_ms=ms,
        initial_mm=v["radial"][0],
        left_deg=v["turn0"][-1],
        right_deg=v["turn1"][-1],
    )
