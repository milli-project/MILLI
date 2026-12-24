"""S25. Low-force inserts on the manual ES30 envelope. The side handle drives the crosshead."""

import math
import numpy as np
from .platform import (
    body,
    free,
    box,
    cyl,
    ring,
    shape,
    slide,
    shaft,
    PART,
    EX,
    EY,
    EZ,
    Y,
    rot,
    Apparatus,
    evaluation,
    certify,
    gripped,
    terminal,
    blocks,
    transfer,
)
from .dials import thread
from .micrometer import sector, part
from . import display

P = np.array([243.0, 92.0, 33.4])  # ground plate
HOLDER = P + [0, -99.0, 0.0]
H = 40.0
COIL_R = 7.43
WIRE = 0.90
RIM = COIL_R + WIRE
HAND = 38.521
CENTER = np.array([P[0] + 123.825, P[1] - 73.0, 82.194])
GRAB = CENTER - EY * 42.0
GAUGE = np.array([P[0] - 18.0, P[1], 172.0])
GAUGE_R = rot("y", -70.0)
LIFT = 1.27
SPACING = 0.65
END_SECTORS = 48
TOP = tuple("spring/top/%02d" % j for j in range(END_SECTORS))
BASE = tuple("spring/base/%02d" % j for j in range(END_SECTORS))
SEGMENTS = 48
COUNT = 7
HELIX = tuple(f"wire/{q:03d}" for q in range(COUNT * SEGMENTS))


def peg(a):
    return GRAB - rot("y", -a)[:, 2] * HAND


def base(w):
    # Dimensions read from the datum and cylinder axes in ES30.stp (2017-06-21).
    x, y = P[:2]
    box(w, "ES30/base", [x + 77.692, y, 10.0], [254.8255, 151.892, 18.1], "abs")
    for s in (-1, 1):
        for j in (-1, 1):
            cyl(
                w,
                f"insert{s}{j}",
                [x + 77.692 + 117.47 * s, y + 66.42 * j, 0.475],
                8.9,
                0.95,
                "rubber",
            )
    box(w, "ES30/plate", [x, y, 23.495], [70.0, 72.0, 8.89], "brushed")
    cyl(w, "bottom", [x, y, 30.67], 10.0, 5.46, "steel", mu=0.86)
    mid = CENTER[0]
    box(w, "ES30/drive", [mid, y, 75.31], [99.0, 69.8, 112.52], "grey")
    for j in (-1, 1):
        cyl(w, "column" + str(j), [mid + j * 38.1, y, 421.64], 9.5314, 580.136, "bright")
    cyl(w, "worm", [mid, y, 421.64], 6.85, 580.136, "steel")
    box(w, "ES30/bridge", [mid, y, 727.71], [99.0, 42.2, 32.0], "grey")
    for j in (-1, 1):
        cyl(w, "nut" + str(j), [mid + j * 38.1, y, 744.9], 9.1, 2.62, "steel")
    cyl(w, "housing", [mid, y - 44.0, CENTER[2]], 17.0, 18.2, "brushed", Y)
    cyl(w, "adapter", [mid, y - 55.9, CENTER[2]], 20.8359, 6.1, "coal", Y)
    q = HOLDER
    box(w, "tray", [q[0], q[1], 13.5], [42.0, 42.0, 27.0], "ink")
    cyl(w, "tray/plate", q - EZ * 3.2, 10.0, 6.4, "aluminum", mu=0.89)


def forcehead(w, root, backlash):
    a = body(w, "wheel", CENTER, mass=0.34, dims=(98.0, 13.0, 98.0))
    shaft(a, "handwheel", -EY, [-90.0, 1480.0], drag=0.0061, c=0.00013, inertia=0.00013)
    cyl(a, "rim", [0, 0, 0], 49.7, 10.8, "coal", Y, mask=PART)
    cyl(a, "boss", [0, 8.8, 0], 10.0, 6.8, "steel", Y, mask=PART)
    cyl(a, "hub", [0, -7.5, 0], 15.2, 4.2, "anodic", Y, mask=PART)
    cyl(a, "spacer", [0, -15.5, -HAND], 4.5, 19.8, "bright", Y, mask=PART)
    h = body(a, "handle", [0, -42.0, -HAND], mass=0.023, dims=(14.0, 34.0, 14.0))
    shaft(h, "idler", EY, c=0.000018)
    cyl(h, "crank", [0.0, 0.0, 0.0], 7.0035, 32.4, "pine", Y, mask=PART, mu=1.14)
    cyl(h, "rivet", [0.0, -17.1, 0.0], 4.1, 1.8, "steel", Y, mask=PART)
    t = body(
        w,
        "nut",
        [P[0], P[1], P[2] + H + SPACING],
        mass=0.124,
        dims=(37.0, 37.0, 56.0),
        gravcomp=1,
    )
    slide(t, "feed", -EZ, [-0.4, 6.0], c=3.2)
    thread(root, "handwheel", "feed", LIFT * 1e3 / 360.0)
    b = body(t, "crosshead", mass=0.52, dims=(140.0, 40.0, 78.0), gravcomp=1)
    slide(b, "lash", EZ, [-backlash * 0.5, backlash * 0.5], c=2.5, drag=0.08)
    ring(b, "bush", [85.725, 0.0, 124.0], 10.0, 14.0, 42.0, "steel", n=12, mask=PART)
    # C carriage inside the two guide rods; measurement head aligned with the base datum.
    box(b, "neck", [46.5, 0.0, 124.0], [52.0, 34.0, 43.0], "brushed", mask=PART)
    box(b, "bridge", [104.0, 0.0, 124.0], [15.0, 30.0, 43.0], "brushed", mask=PART)
    box(b, "transducer", [0, 0, 112.0], [41.0, 55.0, 76.0], "ivory", mask=PART)
    cyl(b, "force-stem", [0, 0, 47.0], 6.3, 54.0, "coal", mask=PART)
    f = body(b, "cell", mass=0.046, dims=(20.0, 20.0, 17.0), gravcomp=1)
    slide(f, "signal", EZ, [-0.11, 0.22], k=64000.0, c=16.0)
    cyl(f, "load-post", [0.0, 0.0, 13.5], 4.8, 12.0, "brushed", mask=PART)
    cyl(f, "anvil", [0.0, 0.0, 3.75], 10.0, 7.5, "steel", mask=PART, mu=0.91)
    # Scale on the moving head, recessed switch membranes have no secondary rigid body.
    display.hardware(b, [-25.8, 0.0, 115.0], 3, 1, scale=0.45, Q=GAUGE_R)


def endturn(b, p, key):
    # Adjacent facets share a radial edge. Rectangular tiles double-count load at corners.
    for index in range(END_SECTORS):
        part(
            b,
            f"spring/{key}/{index:02}",
            p,
            rot("z", index * 360 / END_SECTORS),
            "spring/ground",
            "wire",
            mask=PART,
            mu=0.86,
            friction=".86 .00008 .000008",
            solref=".0014 1.17",
            solimp=".98 .999 .000046",
        )


def coil(w, root, k):
    sector(
        root,
        "spring/ground",
        [
            rot("z", sign * 180 / END_SECTORS) @ [radius, 0, height]
            for radius in (COIL_R - WIRE, RIM)
            for sign in (-1, 1)
            for height in (-WIRE, WIRE)
        ],
    )
    b = free(w, "spring", HOLDER, 0.0084, (16.0, 16.0, 22.0), com=[0.0, 0.0, 12.0])
    endturn(b, [0.0, 0.0, 0.9], "base")
    h = body(b, "upper", mass=0.0061, dims=(16.0, 16.0, 17.0), com=(0, 0, 30.0))
    slide(h, "compression", -EZ, [-0.75, 2.83], k=k, c=4.0)
    shaft(h, "pitch", EY, [-2.5, 2.5], p=[0, 0, H / 2], k=0.19, c=0.00051)
    shaft(h, "roll", EX, [-2.5, 2.5], p=[0, 0, H / 2], k=0.19, c=0.00051)
    endturn(h, [0.0, 0.0, H - 0.9], "top")

    # The spring's gripping turns are full collision geometry. Split mass and
    # compliance model. The uncompressed centre turn has clearance to bottom out.
    def center(i):
        z = 1.30 + i * (H - 2.60) / len(HELIX)
        a = (i / SEGMENTS) * 2 * math.pi
        return np.array([COIL_R * math.cos(a), COIL_R * math.sin(a), z])

    for j, n in enumerate(HELIX):
        u = center(j)
        v = center(j + 1)
        length = np.linalg.norm(v - u)
        x = (v - u) / length
        y = np.cross(EZ, x)
        y /= np.linalg.norm(y)
        t = np.column_stack((y, np.cross(x, y), x))
        z = (u + v) * 0.5
        parent = b if j < SEGMENTS * 4 else h
        shape(
            parent,
            n,
            "capsule",
            z,
            [WIRE, length * 0.5],
            "wire",
            t,
            mask=PART,
            mu=1.19,
            solref=".0012 1.1",
            solimp=".979 .999 .000035",
        )


class Instrument(Apparatus):
    key = "S25"
    handles = HELIX + ("crank",)
    monitor_pairs = {
        "foot": (BASE, "bottom"),
        "crown": (TOP, "anvil"),
        "stock": (BASE, "tray/plate"),
        "flank": (HELIX, ("bottom", "anvil", "load-post", "force-stem", "ES30/plate")),
    }
    fields = dict(
        x="mm",
        y="mm",
        z="mm",
        ex="mm",
        ey="mm",
        height="mm",
        tilt="deg",
        wobble="deg",
        feed="mm",
        lash="mm",
        signal="N",
        extension="mm",
        rotation="deg",
        clearance="mm",
        ecc="mm",
    )

    def __init__(self, seed=0, *, spring=None, backlash=None):
        rng = np.random.default_rng(seed)
        self.k = (3300.0 if not seed else rng.uniform(3070.0, 3630.0)) if spring is None else spring
        self.gap = (
            (0.050 if not seed else rng.uniform(0.028, 0.082)) if backlash is None else backlash
        )
        self.configure(
            seed,
            dict(
                stock=HOLDER.tolist(),
                platform=P.tolist(),
                pin=GRAB.tolist(),
                radius=HAND,
                lead=LIFT,
                length=H,
                wire=2 * WIRE,
            ),
            N_m=self.k,
            backlash=self.gap,
        )

    def build(self, w, root):
        base(w)
        forcehead(w, root, self.gap)
        coil(w, root, self.k)

    def measure(self, m, d, obs):
        p = self.pos(d, "spring")
        a = self.pos(d, "upper") + self.R(d, "upper")[:, 2] * H
        x, y, z = p - P
        ex, ey, ez = a - P
        tilt = math.degrees(math.acos(np.clip(self.R(d, "spring")[2, 2], -1, 1)))
        amp = math.hypot(self.deg(d, "pitch"), self.deg(d, "roll"))
        q = self.xyz(d, "anvil")[2] - 3.75
        return dict(
            x=x,
            y=y,
            z=z,
            ex=ex,
            ey=ey,
            height=ez - z,
            tilt=tilt,
            wobble=amp,
            feed=self.mm(d, "feed"),
            lash=self.mm(d, "lash"),
            signal=self.mm(d, "signal") * 64.0,
            extension=self.mm(d, "compression"),
            rotation=self.deg(d, "handwheel"),
            clearance=q - a[2],
            ecc=max(math.hypot(x, y), math.hypot(ex, ey)),
        )

    def indicate(self, m, d):
        return dict(newton=round(max(0.0, self.mm(d, "signal") * 64.0), 2))

    def active(self, m, d):
        return display.names(f"{min(999, round(self.indicate(m, d)['newton'] * 100)):03d}")


def drive(
    s,
    g,
    *,
    angle=55.0,
    yaw=-90.0,
    z=17.0,
    a=3.0,
    pressure=14.48,
    side=0.0,
    cross=0.0,
    tilt=0.0,
    handle=12.02,
    az=-90.0,
    peak=0.0,
    stage=8,
    speed=1.0,
    back=True,
    delay=0.48,
    dock=97.0,
    clear=28.0,
    bow=0.022,
):
    s.photo("head", "spring")
    p = np.array(g.stock) + EZ * z - EY * a
    q = rot("x", angle) @ rot("z", yaw)
    transfer(s, 0, p - EY * 32.0, q, 28.0, 1.7, 0.026, "stock")
    s.move(p, 0.76)
    s.settle(0.23)
    s.pinch(17.2, 0.28)
    s.pinch(pressure, 0.39, name="hold")
    s.require_grip(15.4, 16.9)
    if stage == 1:
        return
    target = np.array(g.platform) + [side, -a + cross, z]
    s.move(p + [0, 0, 2.1], 0.55)
    s.wait(0.2, "rise")
    s.move(target - EY * 32.0 + EZ * 2.1, 1.06)
    s.settle(0.21)
    s.move(target - EY * 26.0 + EZ * 0.32, 0.39)
    s.move(target + EZ * 0.32, 0.81)
    s.settle(0.27, name="enter")
    s.move(target + EZ * 0.052, 0.23)
    s.pinch(24.0, 0.49, name="stand")
    s.wait(0.31, "centre")
    s.move(target - EY * 45.0, 0.91)
    if dock > 45:
        s.move(target - EY * dock + EZ * clear, 0.75)
    s.wait(0.20, "out")
    if stage == 2:
        return
    R = rot("z", az)
    transfer(s, 0, peg(0.0) + EZ * 42.0 - EY * 24.0, R, 27.0, 1.5, bow, "wheel")
    s.move(peg(0.0) + EZ * 26.0, 0.6)
    s.move(peg(0.0), 0.68)
    s.settle(0.27)
    s.pinch(14.58, 0.32)
    s.pinch(handle, 0.41, name="pinch")
    s.require_grip(13.70, 14.18)
    if stage == 3:
        return
    state = 0.0

    def turn(target, tag):
        nonlocal state
        for j in range(935):
            f = s.obs["display"]["newton"]
            if f >= target - 0.025 or state > 715.0:
                break
            rate = min(103.0, max(14.0, (target - f) * 57.0)) * speed
            state += rate * min(1.0, (j + 1) / 16.0) / s.hz
            s.cart(0, peg(state), R)
            s.tick()
        s.wait(delay, tag)
        s.note("newtons", value=s.obs["display"]["newton"], crank=state)
        s.photo("head", tag)

    turn(2.0 + peak, "first")
    if peak > 0.3:
        for tick in range(210):
            if s.obs["display"]["newton"] <= 2.025:
                break
            state -= 0.58
            s.cart(0, peg(state), R)
            s.tick()
        s.wait(0.51, "corrected")
    if stage == 4:
        return
    turn(4.0, "second")
    if back:
        s.path(0.63 + state * 0.0054, lambda t: (peg((1.0 - t) * state), R))
        s.wait(0.36, "zero")
    s.pinch(24.0, 0.36, name="free")
    if back:
        s.move(s.targets[0][0] + EZ * 47.0, 0.7)
    s.wait(0.37, "unloaded")
    s.photo("head", "zero")


def contact_mask(v):
    hands = np.zeros(v.N + 1, int)
    for g in HELIX:
        hands |= v["held/" + g].astype(int)
    return hands


def load_windows(v, hands):
    """Ordered lists of uninterrupted 300 ms intervals. Also used by inspection reports."""
    seated = (v["foot"] > 0.015) & (v["crown"] > 0.10) & (hands == 0) & (v["ecc"] <= 0.50)
    still = np.abs(np.gradient(v["rotation"]) * 2000.0) < 2.5
    return tuple(
        blocks(
            seated & still & (abs(v["signal"] - load) <= 0.15) & (abs(v["crown"] - load) <= 0.15),
            v.steps(300),
        )
        for load in (2.0, 4.0)
    )


def score(trace, scene):
    v = evaluation(trace, scene)
    hands = contact_mask(v)
    v.require(v["stock"][0] > 0.03 and (hands == 3).any(), "grasp")
    turned = gripped(v, "crank")
    v.require(turned.any() and v["rotation"].max() > 120.0, "wheel")
    i = np.flatnonzero(turned)
    take = i[0] if len(i) else 0
    v.require(v["flank"].max() < 0.008, "sidewall")
    v.require(v["extension"].max() <= 2.81, "bottoming")
    v.require((hands[take:] == 0).all(), "push")
    v.require(v["ecc"][take:].max() <= 0.50, "center")
    f = v["signal"]
    lo, hi = load_windows(v, hands)
    v.require(bool(lo), "two")
    v.require(bool(hi), "four")
    first = 0.0
    second = 0.0
    peak = 0.0
    if lo and hi:
        v.require(lo[0][1] < hi[0][0], "sequence")
        first = (lo[0][1] - lo[0][0]) * v.ms
        second = (hi[0][1] - hi[0][0]) * v.ms
        peak = max(f[: lo[0][1]].max(), v["crown"][: lo[0][1]].max())
        v.require(peak <= 2.3, "overshoot_first")
    largest = max(f.max(), v["crown"].max())
    v.require(largest <= 4.3, "overshoot_second")
    ms = terminal(
        v,
        (abs(f) <= 0.05) & (v["crown"] <= 0.005) & (v["clearance"] > 0.01) & (v["foot"] > 0.02),
        200,
        "unload",
    )
    return certify(
        v,
        primary=v["ecc"][-1],
        max_ecc_mm=v["ecc"][take:].max(),
        hold_ms=ms,
        first_ms=first,
        second_ms=second,
        first_peak=peak,
        second_peak=largest,
        unload_N=f[-1],
        turns=v["rotation"].max() / 360.0,
        run_mm=v["feed"].max(),
    )
