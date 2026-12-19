"""S27. Three gravity riders on a suspended balance, not a subtraction-based pointer."""

import math
import numpy as np
from ..core import group, add
from .platform import (
    body,
    free,
    box,
    cyl,
    ball,
    slide,
    shaft,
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
    certify,
    gripped,
    terminal,
    blocks,
)
from .scope import xy

O = np.array([388.0, 94.0, 88.0])
L = 67.0
POINTER = 277.0
NAMES = ("hundred", "ten", "fine")
POS = (0.0, 72.0, -72.0)
PITCH = (36.0, 18.0, 18.0)
DIV = (100.0, 10.0, 1.0)
FULL = (5, 10, 10)
MASS = np.array(DIV) * 0.001 * L / np.array(PITCH)
M_PAN = 0.106
M_BEAM = 0.390
GAP = 10.044
START = 65.0
PAD = 18.0
TOP = 10.0
BAY = 13.0
ARMATURE = 0.00004
SCALE = 12.0
HEIGHT = 8.0


def boss(j, u):
    return np.array([POS[j], -START - PITCH[j] * u, BAY])


def stand(w, pad_k, pad_c):
    box(w, "base", [388.0, 83.0, 13.0], [190.0, 284.0, 14.0], "sea")
    for dx in (-1, 1):
        for dy in (-1, 1):
            cyl(w, f"foot{dx}{dy}", [388.0 + dx * 84.0, 83.0 + dy * 130.0, 3.0], 7.0, 6.0, "rubber")
    box(w, "column", O - [0.0, 0.0, 42.0], [50.0, 45.0, 52.0], "ivory")
    box(w, "arm", O - [0.0, 155.0, 72.0], [30.0, 225.0, 8.0], "sea")
    box(w, "tail", O - [0.0, 287.0, 43.0], [67.0, 40.0, 10.0], "sea")
    box(w, "post", O - [0.0, 281.0, 55.0], [33.0, 27.0, 29.0], "sea")
    box(w, "post/top", O - [0.0, 290.0, 9.0], [24.0, 11.0, 58.0], "ivory")
    for j in (-1, 1):
        t = body(w, f"stop{j}", O + [0.0, -POINTER, 8.37 * j], mass=0.0057, dims=(12.0, 15.0, 2.7))
        slide(t, f"give{j}", EZ, [-2.4, 2.4], k=pad_k, c=pad_c, rest=0.0057 * 9810.0 / pad_k)
        box(t, f"buffer{j}", [0.0, 0.0, 0.0], [12.0, 15.0, 2.7], "rubber", mu=0.03, mask=PART)
    cyl(w, "zero", O + [34.0, 16.0, -34.0], 9.0, 20.0, "coal", X)
    box(w, "scale", O + [8.0, -POINTER, 0.0], [2.0, 15.0, 16.0], "ivory")


def contact(root, a, b, mu=0.32):
    add(
        group(root, "contact"),
        "pair",
        geom1=a,
        geom2=b,
        condim=3,
        friction=f"{mu} {mu} .0001 .00001 .00001",
        solref=".00135 1.10",
        solimp=".984 .9993 .00004",
        solreffriction=".004 1.05",
    )


def rack(b, root, j, shim):
    name = NAMES[j]
    x = POS[j]
    box(b, "rail/" + name, [x, -155.0, -5.0], [12.0, 208.0, 10.0], "aluminum", mask=PART)
    shoe = "shoe/" + name
    r = body(
        b,
        name,
        [x, -START, 0.0],
        mass=float(MASS[j]),
        com=[0.0, 0.0, HEIGHT],
        dims=(23.0, 18.0, 32.0),
    )
    slide(
        r,
        "pos/" + name,
        -EY,
        [-1.0, PITCH[j] * FULL[j] + 1.0],
        c=0.049 if j < 2 else 0.011,
        drag=0.0 if j < 2 else 0.029,
    )
    if j < 2:
        slide(r, "lift/" + name, EZ, [-0.9, 23.0], c=16.0 if j == 0 else 5.0)
        # One continuous floor with separate lands. No overlapping tooth proxy.
        for k in range(FULL[j] + 2):
            pitch = PITCH[j]
            length = pitch - GAP if 0 < k <= FULL[j] else 12.0
            u = (
                (k - 0.5) * pitch
                if 0 < k <= FULL[j]
                else (
                    0.0 - GAP * 0.5 - length * 0.5
                    if k == 0
                    else FULL[j] * pitch + GAP * 0.5 + length * 0.5
                )
            )
            mark = "tooth/" + name + str(k)
            box(b, mark, [x, -START - u, 1.65], [12.0, length, 3.3], "brushed", mask=PART)
            contact(root, shoe, mark, 0.30)
        from .micrometer import sector, part

        sector(
            root,
            shoe + "/profile",
            [
                (i * 7.5, s * a, h)
                for i in (-1.0, 1.0)
                for s in (-1.0, 1.0)
                for a, h in ((3.45, 0.0), (5.0, 2.27), (5.0, 5.70))
            ],
        )
        part(r, shoe, [0.0, 0.0, 0.0], I, shoe + "/profile", "steel")
        if shim:
            box(
                b, "shim/" + name, [x, -155.0, shim * 0.5], [12.0, 208.0, shim], "copper", mask=PART
            )
            # Control specimens use an alternate raised seat at all detents.
            contact(root, shoe, "shim/" + name, 0.38)
        else:
            contact(root, shoe, "rail/" + name, 0.38)
    else:
        box(r, shoe, [0, 0, 2.85], [15.0, 10.0, 5.7], "steel", mask=PART)
    box(
        r,
        "grip/" + name,
        [0.0, 0.0, 17.3],
        [22.0, PAD, 23.2],
        "coal" if j == 2 else "brass",
        mask=PART,
        mu=1.2,
    )


def beam(w, root, weight, shim, k, c):
    # Static tare collapses the fixed beam and its counterweight to one measured inertia.
    y0 = (MASS.sum() * START - M_PAN * L) / M_BEAM
    b = body(w, "beam", O, mass=M_BEAM, dims=(158.0, 196.0, 16.0), com=[0, y0, 0])
    shaft(b, "angle", EX, [-2.0, 2.0], c=c, k=k, inertia=ARMATURE)
    cyl(b, "pivot", [0, 0, 0], 6.9, 168.0, "steel", X, mask=PART)
    box(b, "front", [0.0, -28.0, -5.0], [162.0, 46.0, 10.0], "ivory", mask=PART)
    box(b, "rear", [0.0, -263.0, -5.0], [162.0, 8.0, 10.0], "ivory", mask=PART)
    box(b, "beam/pan", [0.0, 35.0, 0.0], [20.0, 57.0, 11.0], "brushed", mask=PART)
    box(b, "needle", [0.0, -271.0, 0.0], [5.0, 18.0, 1.8], "ink", mask=PART, mu=0.03)
    p = body(b, "level", [0.0, L, 0.0], mass=M_PAN, dims=(113.0, 113.0, 18.0), com=[0, 0, 22.0])
    shaft(p, "fourbar", EX, [-3.0, 3.0])
    ratio(root, "fourbar", "angle", -1.0)
    cyl(p, "boss", [0.0, 0.0, 11.0], 8.0, 22.0, "brushed", mask=PART)
    cyl(p, "pan", [0, 0, 24.0], 56.0, 4.0, "bright", mask=PART, mu=1.2)
    # A real free mass. Interchangeable inserts have identical exterior volume.
    a = free(w, "unknown", O + [0, L, 37.0], weight * 0.001, (41.0, 41.0, 22.0))
    cyl(
        a,
        "mass",
        [0.0, 0.0, 0.0],
        20.5,
        22.0,
        "steel",
        mask=PART,
        mu=1.2,
        priority=4,
        solref=".0055 1.10",
        solimp=".926 .988 .00012",
    )
    for j in range(3):
        rack(b, root, j, shim[j] if j < 2 else 0.0)


class Instrument(Apparatus):
    key = "S27"
    ports = ("index",)
    handles = tuple("grip/" + n for n in NAMES)
    fields = dict(
        q="deg",
        pointer="mm",
        speed="deg/s",
        u="mm",
        v="mm",
        w="mm",
        h1="mm",
        h2="mm",
        velocity="mm/s",
        mass="g",
        reading="g",
        shift="mm",
        error="g",
        offset="deg",
    )

    def __init__(
        self,
        seed=0,
        *,
        grams=None,
        shim=(0.0, 0.0),
        stiffness=0.249,
        damper=0.158,
        stop_k=1280.0,
        stop_c=4.1,
    ):
        self.stops = (stop_k, stop_c)
        rng = np.random.default_rng(seed)
        self.grams = (
            (227.36 if not seed else rng.uniform(112.2, 298.9)) if grams is None else float(grams)
        )
        self.c = damper
        self.k = stiffness
        self.shim = tuple(shim)
        self.monitor_pairs = {
            "pan_load": ("mass", "pan"),
            "limit": ("needle", ("buffer1", "buffer-1")),
        }
        for j, n in enumerate(NAMES[:2]):
            self.monitor_pairs["seat/" + n] = ("shoe/" + n, ("shim/" if shim[j] else "rail/") + n)
            self.monitor_pairs["wall/" + n] = (
                "shoe/" + n,
                [f"tooth/{n}{i}" for i in range(FULL[j] + 2)],
            )
        self.configure(
            seed,
            dict(
                pivot=O.tolist(),
                ticks=list(DIV),
                interval=list(PITCH),
                arms=list(POS),
                travel=list(FULL),
                lever=L,
                mag=POINTER,
                nominal_mm_per_g=POINTER
                * 9.81e-6
                * L
                / (stiffness - 9.81e-3 * HEIGHT * MASS.sum()),
            ),
            weight_g=self.grams,
            shim=shim,
            elastic=stiffness,
            damping=damper,
            buffer=self.stops,
        )

    def build(self, w, root):
        stand(w, *self.stops)
        beam(w, root, self.grams, self.shim, self.k, self.c)

    def measure(self, m, d, obs):
        q = self.q(d, "angle")
        u, v, w = (self.mm(d, "pos/" + name) for name in NAMES)
        r = u * DIV[0] / PITCH[0] + v * DIV[1] / PITCH[1] + w * DIV[2] / PITCH[2]
        dx = self.pos(d, "unknown") - self.pos(d, "level") - self.R(d, "level")[:, 2] * 37.0
        return dict(
            q=math.degrees(q),
            pointer=-math.sin(q) * POINTER,
            speed=math.degrees(d.qvel[self.dof["angle"]]),
            u=u,
            v=v,
            w=w,
            h1=self.mm(d, "lift/hundred"),
            h2=self.mm(d, "lift/ten"),
            velocity=d.qvel[self.dof["pos/fine"]] * 1e3,
            mass=self.grams,
            reading=r,
            shift=np.linalg.norm(dx),
            error=r - self.grams,
            offset=self.deg(d, "fourbar") + math.degrees(q),
        )

    def expose(self, m, d, cam):
        x, y = xy()
        h = -math.sin(self.q(d, "angle")) * POINTER * SCALE
        card = np.where(
            (x >= 27.0) & (abs(y - np.round(y / (2 * SCALE)) * 2 * SCALE) < 1.2), 53.0, 216.0
        )
        card = np.where((x > 0) & (abs(y) < 0.84), 39.0, card)
        needle = abs(x + 32.0) < 59.0
        pen = card - np.where(needle, 192.0 * np.exp(-(((y - h) / 2.7) ** 2)), 0.0)
        return np.uint8(np.clip(np.rint(pen), 0, 255)), dict(name=cam, px_mm=SCALE)


def index(s, tag):
    a, cal = s.photo("index", tag)
    dens = np.maximum(192.0 - a[:, 63:94].astype(float), 0.0).sum(axis=1)
    return np.dot(119.5 - np.arange(240), dens) / max(dens.sum(), 1.0) / cal["px_mm"]


def drive(
    s,
    g,
    *,
    retries=5,
    stage=9,
    hold=1.83,
    dwell=2.35,
    excess=0.0,
    jump=10.0,
    pressure=17.06,
    friction=0.0,
    release=0.06,
):
    s.photo("head", "load")
    last = [0.0, 0.0, 0.0]
    taking = 0

    def rider(j, u):
        nonlocal taking
        taking += 1
        label = NAMES[j]
        reach = lambda z: rot("x", -math.degrees(math.asin(z / g.mag)))
        q = reach(index(s, "pick"))
        p = O + q @ boss(j, last[j])
        s.move(p + EZ * 44.0, 1.27 if taking == 1 else 0.78, q, 29.0)
        s.move(p, 0.47)
        s.settle(0.17)
        s.pinch(18.54, 0.21)
        s.pinch(pressure if j == 0 else 17.37, 0.42)
        s.require_grip(17.8, 18.2)
        s.note("pick-" + label, goal=float(u))
        distance = abs(u - last[j]) * g.interval[j]
        if j != 2:
            s.move(p + q[:, 2] * jump, 0.70)
            s.wait(0.13)
            q = reach(index(s, "rise"))
            p = O + q @ boss(j, u)
            s.move(p + q[:, 2] * jump, 0.52 + 0.0048 * distance, q)
            s.wait(0.13)
            q = reach(index(s, "set"))
            p = O + q @ boss(j, u)
            s.move(p + q[:, 2] * release, 0.73, q)
        else:
            # The fine rider moves along the rail with a friction leaf, without lift.
            p0 = last[j]
            steps = round(s.hz * (0.47 + 0.0084 * distance))
            for ii in range(steps):
                t = (ii + 1) / steps
                r = 3.0 * t * t - 2.0 * t * t * t
                s.cart(0, O + q @ boss(j, p0 + (u - p0) * r), q)
                s.tick()
                if ii % 7 == 6:
                    q = reach(index(s, "track"))
            p = O + q @ boss(j, u)
            s.move(p, 0.21, q)
        s.wait(0.15, "set-" + label)
        s.pinch(27.0, 0.32, name="open-" + label)
        s.move(p + EZ * 44.0, 0.42)
        last[j] = u
        s.wait(hold, "withdrawn")
        e = index(s, "balance")
        # Near an exact decade the first swing may be on the wrong side.
        if j < 2 and abs(e) < 0.85:
            s.wait(1.75, "damp")
            e = index(s, "settled")
        s.note(label, index=e, division=u)
        return e

    sign = rider(0, 2.0)
    if sign < -0.028:
        sign = rider(0, 1.0)
    if stage == 1:
        return
    low = 0
    high = 10
    while high - low > 1:
        mid = (low + high) // 2
        if rider(1, float(mid)) >= -0.029:
            low = mid
        else:
            high = mid
    if last[1] != low:
        sign = rider(1, float(low))
    if stage == 2:
        return
    s.wait(0.5)
    err = index(s, "fine-start")
    estimated = 5.0 if err > 5.78 else err / g.nominal_mm_per_g
    for k in range(retries):
        target = min(10.0, max(0.0, last[2] + estimated))
        if k == 0 and target < 0.04:
            target = 0.20
        rider(2, target + friction)
        s.wait(1.45)
        err = index(s, "check")
        estimated = err / g.nominal_mm_per_g
        if abs(estimated) < 0.033:
            break
    if excess:
        rider(2, np.clip(last[2] + excess, 0.0, 10.0))
    s.wait(dwell, "stable")
    s.photo("head", "result")


def score(trace, scene):
    v = evaluation(trace, scene)
    v.require(v["shift"].max() <= 0.10 and v["pan_load"].min() > 0.01, "mass")
    v.require(abs(v["offset"]).max() <= 0.04, "link")
    still = np.ones(v.N + 1, bool)
    for j, n in enumerate(NAMES):
        grip = gripped(v, "grip/" + n)
        v.require(grip.any(), "hold/" + n)
        if j < 2:
            h = v["h" + str(j + 1)]
            v.require((grip & (h >= 3.3)).any(), "rise/" + n)
            u = v["uv"[j]] / PITCH[j]
            slot = (
                (abs(u - np.rint(u)) * PITCH[j] <= 0.10)
                & (abs(h) <= 0.10)
                & (v["seat/" + n] > 0.01)
            )
            v.require(slot[-1], "seat/" + n)
            still &= slot
    v.require(np.ptp(v["w"]) > 0.025, "fine")
    still &= (
        (abs(v["velocity"]) <= 0.02)
        & (v["limit"] < 1e-6)
        & (abs(v["pointer"]) <= 0.50)
        & (abs(v["speed"]) <= 0.2)
        & (v["pads"] == 0)
    )
    v.require(abs(v["error"][-1]) <= 0.10, "mass_error")
    still &= abs(v["error"]) <= 0.10
    ms = terminal(v, still, 500, "balance")
    return certify(
        v,
        primary=abs(v["error"][-1]),
        mass_g=v["mass"][-1],
        reading_g=v["reading"][-1],
        pointer_mm=v["pointer"][-1],
        zero_ms=ms,
        pan_shift=v["shift"].max(),
        coarse_mm=max(abs(v["h1"][-1]), abs(v["h2"][-1])),
        max_deg_s=abs(v["speed"][-1001:]).max(),
    )
