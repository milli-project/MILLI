"""S24. Detect first sustained downhill motion between real contacting samples."""

import math
import numpy as np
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
    FIXED,
    I,
    EX,
    EY,
    EZ,
    Y,
    rot,
    Apparatus,
    evaluation,
    gripped,
    certify,
    blocks,
    terminal,
)
from ..core import add, group
from .dials import thread

HINGE = np.array([252.0, 41.0, 49.0])
BLOCK = np.array([101.0, 0.0, 9.0])
TOP = HINGE + BLOCK + EZ * 11.0
HOME = np.array([301.0, -225.0, 36.0])
WHEEL = np.array([357.0, -126.0, 63.0])
THROW = 29.0
LEAD = 17.0  # mm per turn of the input crank via the enclosed step-up transmission
JACK = 161.0


def dial(q):
    return WHEEL + THROW * np.array([-math.cos(math.radians(q)), -math.sin(math.radians(q)), 0.0])


def height(angle):
    a = math.radians(angle)
    return JACK * math.tan(a) - 10.0 * (1 / math.cos(a) - 1)


def mount(w):
    box(w, "plinth", [377.0, 36.0, 12.0], [270.0, 175.0, 16.0], "grey")
    for i in (-1, 1):
        for j in (-1, 1):
            cyl(w, f"foot{i}/{j}", [377.0 + 115 * i, 36.0 + 68 * j, 2.0], 7.4, 4.0, "rubber")
        box(w, f"fork{i}", HINGE + [0.0, i * 48.0, -14.0], [19.0, 12.0, 30.0], "steel")
        cyl(w, f"hub{i}", HINGE + [0.0, i * 48.0, 0.0], 9.5, 12.0, "steel", Y)
    box(w, "drive", [399.0, -71.0, 17.0], [52.0, 175.0, 21.0], "anodic")
    box(w, "transmission", [355.0, -127.0, 17.0], [77.0, 77.0, 21.0], "grey")
    box(w, "support", HOME - EZ * 21.0, [77.0, 44.0, 18.0], "coal")
    box(w, "rack", HOME - EZ * 9.0, [39.0, 17.0, 6.0], "brushed")
    # A stationary angle indicator and a separate safety tray, beyond the moving samples.
    box(w, "post", [474.0, 105.0, 137.5], [18.0, 22.0, 235.0], "aluminum")
    box(w, "inclinometer", [474.0, 105.0, 245.0], [28.0, 64.0, 40.0], "ink")
    box(w, "catch", [221.0, 41.0, 15.0], [42.0, 78.0, 20.0], "rubber")
    box(w, "end", [205.0, 41.0, 37.0], [10.0, 78.0, 24.0], "oxide")


def bench(w, root, mu, mass, seat, modulus):
    mount(w)
    b = body(w, "table", HINGE, mass=0.135, dims=(201.0, 82.0, 8.0), com=(99.0, 0.0, 0.0))
    shaft(b, "incidence", -EY, [-0.08, 75.0], c=0.0029)
    box(b, "incline", [103.0, 0.0, -0.45], [206.0, 78.0, 7.1], "abs", mask=PART)
    cyl(b, "trunnion", [0.0, 0.0, 0.0], 4.8, 82.0, "brushed", Y, mask=PART)
    box(b, "shoulder", BLOCK - [31.0, 0.0, 0.8], [6.0, 32.0, 8.4], "brass", mask=PART)
    # The raised arresting pad is 6 mm downhill of the sample, beyond the measurement range.
    box(
        b,
        "stopper",
        BLOCK - [36.0, 0.0, -8.0],
        [4.0, 32.0, 18.0],
        "rubber",
        mask=PART,
        mu=0.48,
        priority=3,
        solref=".0014 1.13",
        solimp=".986 .999 .000065",
    )
    # The lower specimen rests on a keyed bed and bears directly against its end stop.
    k = body(b, "bed", BLOCK, mass=0.046, dims=(56.0, 26.0, 10.0))
    slide(
        k,
        "pad",
        EZ,
        [-0.4, 0.32],
        k=seat,
        c=2 * math.sqrt(seat * 0.046),
        rest=1000 * 0.046 * 9.81 / seat,
    )
    slide(k, "stop", EX, [-0.45, 1.5], c=14.5, k=1840.0, rest=-0.23)
    box(b, "lining", BLOCK - [0.0, 0.0, 5.54], [55.0, 25.0, 1.08], "rubber", mask=0)
    box(k, "lower", [0, 0, 0], [56.0, 26.0, 10.0], "oxide", mask=PART, mu=mu)
    add(
        group(root, "contact"),
        "pair",
        geom1="lower",
        geom2="shoulder",
        friction=".32 .32 .00003 .000005 .000005",
        solref=".0013 1.1",
        solimp=".987 .999 .00005",
    )
    # The top of the lower specimen is 14 mm above the hinge.
    for j in (-1, 1):
        box(b, "side" + str(j), [91, j * 35.0, 8.0], [156.0, 3.0, 8.0], "coal", mask=PART)
    p = free(w, "sample", HOME, mass, (56.0, 26.0, 12.0))
    box(p, "upper", [0, 0, 0], [56.0, 26.0, 12.0], "oxide", mask=PART, mu=1.10)
    add(
        group(root, "contact"),
        "pair",
        geom1="lower",
        geom2="upper",
        condim=3,
        friction=f"{mu} {mu} .00003 .000005 .000005",
        solref=".0022 1.15",
        solimp=f"{modulus} .9995 .00012",
        solreffriction=".0014 1.03",
    )
    # Captive screw jack. Only the crown transfers its normal load to the underside.
    a = body(
        w, "jack", HINGE + [JACK, 0.0, -10.0], mass=0.037, dims=(12, 12, 28.0), com=(0, 0, -7.0)
    )
    slide(a, "rise", EZ, [-0.12, 62.0], c=1.31)
    pusher = body(a, "pusher", mass=0.012, dims=(10.0, 10.0, 11.0))
    slide(pusher, "seat", EZ, [-0.5, 0.48], c=28.0, k=6900.0, rest=0.177)
    ball(pusher, "crown", [0, 0, 0], 6.0, "brushed", mask=PART, mu=0.055, priority=3)
    add(
        group(root, "contact"),
        "pair",
        geom1="crown",
        geom2="incline",
        condim=3,
        friction=".055 .055 .00003 .000006 .000006",
        solref=".0015 1.07",
        solimp=".965 .997 .00005",
        solreffriction=".025 1",
    )
    cyl(a, "ram", [0, 0, -11.6], 3.5, 10.2, "steel", mask=PART)
    cyl(w, "well", HINGE + [JACK, 0.0, -28.1], 8.0, 1.5, "ink")
    t = body(w, "winch", WHEEL, mass=0.087, dims=(72.0, 72.0, 12.0), com=(0, 0, -21.0))
    shaft(t, "crank", EZ, [-3.0, 1280.0], c=0.00061, drag=0.010, inertia=0.000018)
    cyl(t, "handwheel", [0.0, 0.0, -23.5], 37.0, 9.0, "coal", mask=PART)
    cyl(t, "hub", [0, 0, -15.4], 9.8, 7.2, "steel", mask=PART)
    cyl(t, "stud", [-THROW, 0, -16.6], 4.0, 4.8, "brushed", mask=PART)
    g = body(t, "crank-peg", [-THROW, 0.0, 0.0], mass=0.012, dims=(15.0, 15.0, 28.0))
    shaft(g, "sleeve", EZ, None, c=0.000019)
    cyl(g, "handle", [0.0, 0.0, 0.0], 7.5, 28.4, "pine", mask=PART, mu=1.1)
    thread(root, "crank", "rise", LEAD * 1000 / 360.0)


class Instrument(Apparatus):
    key = "S24"
    handles = ("upper", "handle")
    monitor_pairs = {
        "abutment": ("lower", "shoulder"),
        "friction": ("upper", "lower"),
        "bearing": ("crown", "incline"),
        "lateral": ("upper", ("side1", "side-1")),
        "impact": ("upper", ("stopper", "shoulder", "end", "catch", "incline")),
        "stock": ("upper", "rack"),
    }
    fields = dict(
        q="deg",
        speed="deg/s",
        wheel="deg",
        lift="mm",
        dx="mm",
        dy="mm",
        height="mm",
        stop="mm",
        relative="mm/s",
        heading="deg",
        alignment="mm",
        screw="mm",
    )

    def __init__(self, seed=0, *, mu=None, mass=None, seat=8000.0, modulus=0.986):
        self.modulus = modulus
        self.seat = seat
        rng = np.random.default_rng(seed)
        self.mu = (0.179 if not seed else rng.uniform(0.164, 0.194)) if mu is None else mu
        self.mass = (0.042 if not seed else rng.uniform(0.038, 0.053)) if mass is None else mass
        self.configure(
            seed,
            dict(
                pick=HOME.tolist(),
                place=TOP.tolist(),
                turn=WHEEL.tolist(),
                lead=LEAD,
                throw=THROW,
                range_deg=75.0,
            ),
            friction=self.mu,
            grams=1e3 * self.mass,
            vertical_stiffness=seat,
            normal_impedance=modulus,
        )

    def build(self, w, root):
        bench(w, root, self.mu, self.mass, self.seat, self.modulus)

    def measure(self, m, d, obs):
        u = self.R(d, "table")
        p = (self.pos(d, "sample") - HINGE) @ u
        h = self.mm(d, "stop")
        dx = p[0] - BLOCK[0] - h
        dy = p[1]
        omega = d.qvel[self.dof["incidence"]]
        v = (
            d.qvel[self.dof["sample/free"] :][:3] @ u[:, 0] * 1000.0
            + omega * p[2]
            - d.qvel[self.dof["stop"]] * 1000.0
        )
        q = u.T @ self.R(d, "sample")
        a = self.deg(d, "incidence")
        return dict(
            q=a,
            speed=math.degrees(omega),
            wheel=self.deg(d, "crank"),
            lift=self.mm(d, "rise"),
            dx=dx,
            dy=dy,
            height=p[2] - 20.0 - self.mm(d, "pad"),
            stop=h,
            relative=-v,
            heading=math.degrees(math.atan2(q[1, 0], q[0, 0])),
            alignment=max(abs(dx), abs(dy)),
            screw=height(a) - self.mm(d, "rise"),
        )

    def indicate(self, m, d):
        x = self.read(m, d)
        return dict(
            tilt_deg=round(x["q"], 3),
            relative_mm_s=round(x["relative"], 2),
            difference=round(x["dx"], 3),
        )


SLIP_MS = 50


def observed_slip(count, hz):
    """Consecutive public readings span count - 1 intervals."""
    return (count - 1) * 1000 >= SLIP_MS * hz


def drive(
    s,
    g,
    *,
    offset=0.0,
    rate=0.57,
    fast=2.65,
    cruise=6.25,
    overshoot=0.0,
    load=23.9,
    gripping=12.85,
    top=14.0,
    drop=0.22,
    twist=0.0,
    brake=True,
):
    s.photo("head", "blocks")
    p = np.array(g.pick)
    t = np.array(g.place) + EX * offset
    s.move([324.0, -204.0, 122.0], 0.94, I, 35.0)
    s.move(p + EZ * 49.0, 1.15, I, 35.0)
    s.move(p, 0.68)
    s.settle(0.25)
    s.pinch(26.52, 0.32)
    s.pinch(load, 0.39)
    s.require_grip(25.82, 26.13)
    s.move(p + EZ * 72.0, 0.84)
    s.move(t + EZ * 31.0, 1.27, rot("z", twist))
    s.settle(0.27)
    s.move(t + EZ * 3.5, 0.63)
    s.move(t + EZ * drop, 0.40)
    s.wait(0.14, "level")
    s.pinch(33.0, 0.36, name="released")
    s.wait(0.36, "rest")
    s.move(t + EZ * 48.0, 0.68, I)
    s.move(dial(0) + EZ * 47.0, 1.34, I, 26.0)
    s.move(dial(0), 0.62)
    s.settle(0.22)
    s.pinch(15.57, 0.25)
    s.pinch(gripping, 0.40, name="crank")
    s.require_grip(14.76, 15.12)
    lag = 0
    q = 0.0
    event = None
    for j in range(1850):
        r = s.obs["display"]
        if r["relative_mm_s"] >= 2.0:
            lag += 1
        else:
            lag = 0
        if observed_slip(lag, s.hz) and event is None:
            event = r["tilt_deg"]
            s.note("onset", angle=event, observed_ms=(lag - 1) * 1000 / s.hz)
        if (event is not None and brake and r["tilt_deg"] >= event + overshoot) or q >= top:
            break
        v = rate + np.clip((cruise - q) / 1.2, 0.0, 1.0) * (fast - rate)
        q += v * min(1.0, (j + 1) / 21.0) / s.hz
        theta = 360.0 * height(q) / g.lead
        s.cart(0, dial(theta), I)
        s.tick()
    s.wait(0.19, "stop")
    s.pinch(25.0, 0.30, name="clear")
    s.move(s.targets[0][0] + EZ * 41.0, 0.68)
    s.wait(0.46, "result")
    s.photo("head", "angle")


def score(trace, scene):
    v = evaluation(trace, scene)
    cranked = gripped(v, "handle")
    held = gripped(v, "upper")
    v.require(held.any() and cranked.any() and v["stock"][0] > 0.01, "setup")
    start = np.flatnonzero(cranked)
    t0 = int(start[0]) if len(start) else 0
    v.require(t0 > 0 and not held[t0:].any(), "pushed")
    v.require(v["alignment"][t0] <= 0.50 and abs(v["heading"][t0]) <= 0.50, "alignment")
    v.require(
        len(
            blocks(
                (v["friction"][:t0] > 0.03) & (~held[:t0]) & (abs(v["relative"][:t0]) < 0.2),
                v.steps(300),
            )
        )
        > 0,
        "rest",
    )
    active = np.arange(v.N + 1) >= t0
    hits = blocks(active & (v["relative"] >= 2.0), v.steps(SLIP_MS))
    v.require(len(hits) > 0, "onset")
    turning = hits[0][0] if hits else v.N
    a = v["q"][turning]
    high = v["q"][turning:].max() - a
    v.require(high <= 0.30, "overrun")
    v.require(
        v["lateral"][:turning].max(initial=0) < 0.01
        and v["impact"][t0:turning].max(initial=0) < 0.01,
        "wall",
    )
    v.require(abs(v["stop"][t0:turning]).max(initial=0.0) <= 0.10, "lower")
    v.require(0.0 < a < 75.0 and v["bearing"][t0:turning].min(initial=1.0) > 0.01, "jack")
    v.require(v["friction"][t0:turning].min(initial=1.0) > 0.02, "contact")
    # A calibrated encoder interval rejects both hasty input and a prolonged creep.
    # The 100 ms window resolves the effective travel of the shaft, not solver jitter.
    n = v.steps(100)
    lo = max(t0, int(np.searchsorted(np.maximum.accumulate(v["q"][: turning + 1]), a - 2.0)))
    if turning - lo > n:
        speed = (v["q"][lo + n : turning + 1] - v["q"][lo : turning + 1 - n]) / 0.100
        moving = speed[abs(speed) > 0.025]
    else:
        moving = np.zeros(0)
    v.require(len(moving) and moving.min() >= 0.20 and moving.max() <= 1.0, "feed")
    v.require(abs(v["dx"][t0] - v["dx"][max(t0, turning - v.steps(100))]) < 0.45, "creep")
    stable = abs(v["q"] - v["q"][-1]) <= 0.05
    ms = terminal(v, stable, 300)
    return certify(
        v,
        primary=high,
        angle_deg=a,
        hold_ms=ms,
        final_deg=v["q"][-1],
        edge_mm=v["alignment"][t0],
        lower_mm=v["stop"][-1],
        lowest_dps=moving.min() if len(moving) else 0.0,
        highest_dps=moving.max() if len(moving) else 0.0,
        event_ms=turning * v.ms,
        turns=v["wheel"][-1] / 360.0,
    )
