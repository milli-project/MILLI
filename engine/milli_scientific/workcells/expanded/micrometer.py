"""S12. Two-jaw outside micrometer with a compliant spindle and a mechanical slipping stop."""

import math
import numpy as np
from .platform import (
    body,
    free,
    box,
    cyl,
    ball,
    ring,
    slide,
    shaft,
    ratio,
    PART,
    FIXED,
    HANDS,
    EY,
    EZ,
    X,
    Y,
    I,
    rot,
    Apparatus,
    gripped,
    evaluation,
    certify,
    blocks,
    transfer,
)
from ..core import group, add, mm, quat, fmt

C = np.array([316.0, 39.0, 78.0])
PITCH = 0.50
GRIP = 14.0
ANGLE = 15.0
NS = 24
LUG = 0.315
BASE = 4.8
PEAK = 11.0
CAM = C + [0.0, -77.0, 0.0]
WHEEL = C + [0.0, -90.0, 0.0]
BEARING = tuple(f"outer/{i}" for i in range(8))
TEETH = tuple(f"tooth/{i}/{j}" for i in range(NS) for j in range(2))


def sector(root, name, vertices):
    add(group(root, "asset"), "mesh", name=name, vertex=mm(np.ravel(vertices)))


def part(b, tag, p, Q, key, color, *, mu=0.38, mask=PART, **kw):
    spec = dict(
        material="lab-" + color,
        group=1,
        contype=mask,
        conaffinity=(PART | HANDS | FIXED),
        density="0",
        friction=fmt([mu, 0.000002, 0.0000004]),
        solref=".0012 1.15",
        solimp=".984 .999 .00004",
    )
    spec.update(kw)
    add(b, "geom", name=tag, type="mesh", mesh=key, pos=mm(p), quat=quat(Q), **spec)


def race(w, root, r, skew=0.0):
    # 608 envelope. Each sector contains the two small shoulders and a 6.40 mm rolling land.
    pts = []
    for x in (-3.50, 3.50):
        for a in (-22.5, 22.5):
            pts.append(rot("x", a) @ [x, 4.356, 0.0])
    for x, radius in ((-3.5, r - 0.30), (-3.2, r), (3.2, r), (3.5, r - 0.30)):
        # 256 facets around the 22 mm reference diameter keep chord loss below 1 µm.
        for a in np.linspace(-22.5, 22.5, 33):
            pts.append(rot("x", a) @ [x, radius, 0.0])
    sector(root, "race-sector", pts)
    b = free(
        w, "bearing", C + [0.0, 11.0 - r, r - 11.0], 0.012, (7.0, 20.0, 20.0), Q=rot("z", skew)
    )
    for i, tag in enumerate(BEARING):
        part(b, tag, [0, 0, 0], rot("x", i * 45.0), "race-sector", "steel", mu=1.1)
    box(w, "rest", C + [0.0, 0.0, -13.0], [6.0, 16.0, 4.0], "brass", mu=0.32)
    box(w, "pedestal", C + [0.0, 0.0, -21.0], [7.0, 17.0, 12.0], "coal")
    return b


def frame(w):
    box(w, "inspection/table", C + [0.0, -17.0, -69.0], [99.0, 186.0, 18.0], "abs")
    box(w, "fixture/base", C + [0.0, -4.0, -51.0], [34.0, 48.0, 18.0], "ink")
    box(w, "yoke", C + [0.0, -4.0, -34.5], [12.0, 44.0, 15.0], "blue")
    box(w, "anvil/arm", C + [0.0, 18.3, -12.0], [12.0, 9.0, 32.0], "blue")
    box(w, "spindle/arm", C + [0.0, -22.6, -17.0], [12.0, 12.0, 25.0], "blue")
    cyl(w, "frame/lock", C + [0, -24, 0], 7.6, 15.0, "blue", Y)
    cyl(w, "bushing", C + [0.0, -33.0, 0.0], 6.5, 3.0, "brushed", Y)
    cyl(w, "sleeve", C + [0.0, -39.75, 0.0], 6.25, 10.5, "steel", Y)
    cyl(
        w,
        "fixed/face",
        C + [0.0, 12.40, 0.0],
        3.175,
        2.8,
        "bright",
        Y,
        mu=0.06,
        priority=2,
        solimp=".997 .9999 .00002",
    )
    cyl(w, "frame/pivot", C + [-8.5, -24.0, 0.0], 3.2, 3.8, "brushed", X)
    box(w, "frame/lever", C + [-9.2, -22.0, -7.0], [2.4, 4.0, 13.0], "brushed", rot("x", 15.0))


def stop(w, root, gap, compression, loss, preload):
    spindle = body(w, "spindle", CAM, mass=0.034, com=(0.0, 21.0, 0.0), dims=(15.0, 61.0, 15.0))
    shaft(spindle, "screw/turn", EY, [-25.0, 70.0], c=0.00006, drag=loss, inertia=0.000002)
    slide(spindle, "screw/feed", EY, [-0.05, 0.15], c=6.0)
    ratio(root, "screw/turn", "screw/feed", 2000.0 * math.pi / PITCH, tau=0.0012)
    cyl(spindle, "body/thimble", [0, 17.2, 0], 8.65, 29.3, "satin", Y, mask=PART)
    # The stem enters the fixed bore by a sliding cylindrical pair. Internal threads are the lead constraint.
    stopend = 66.0 - gap
    shaft_tip = body(
        spindle, "spindle-measuring-face", [0.0, stopend, 0.0], mass=0.008, dims=(6.0, 21.0, 6.0)
    )
    slide(shaft_tip, "cell", EY, [-0.06, 0.020], k=compression, c=297.0, inertia=0.118)
    cyl(
        shaft_tip,
        "live/face",
        [0, -1.5, 0],
        3.175,
        3.0,
        "bright",
        Y,
        mu=0.032,
        mask=PART,
        priority=2,
        solimp=".997 .9999 .00002",
    )
    cyl(shaft_tip, "rod", [0, -4.18, 0], 3.165, 2.36, "brushed", Y, mask=PART, mu=0.04)
    cyl(spindle, "wheel/core", [0, 0.0, 0], 3.89, 5.1, "gold", Y, mask=PART)
    # Inclined flanks transmit torque. The short ramp discharges the compression spring once per tooth.
    for j, (a, b, lo, hi) in enumerate(
        ((0.0, PEAK, BASE, BASE + LUG), (PEAK, ANGLE, BASE + LUG, BASE))
    ):
        k = "tooth" + str(j)
        pts = []
        for y in (-1.85, 1.85):
            for theta, r in ((a, lo), (b, hi)):
                pts.append(rot("y", theta) @ [0, y, 3.89])
                pts.append(rot("y", theta) @ [0, y, r])
        sector(root, k, pts)
        for i in range(NS):
            part(
                spindle,
                f"tooth/{i}/{j}",
                [0, 0, 0],
                rot("y", i * ANGLE),
                k,
                "brass",
                mu=0.015,
                priority=2,
                solref=".001 1",
                solimp=".995 .9999 .00002",
            )
    hand = body(spindle, "ratchet", mass=0.015, com=(0, -11.0, 0), dims=(13.0, 20.0, 13.0))
    shaft(hand, "stop/overrun", EY, c=0.000021, inertia=0.00000062)
    cyl(hand, "ratchet/drive", [0.0, -13.0, 0.0], GRIP * 0.5, 15.8, "pine", Y, mask=PART, mu=1.25)
    cyl(hand, "ratchet/cap", [0.0, -21.2, 0.0], 4.1, 0.6, "brushed", Y, mask=PART)
    cyl(hand, "ratchet/shoulder", [0.0, -3.96, 0.0], 7.0, 2.28, "brushed", Y, mask=PART)
    ring(hand, "guard", [0.0, -0.135, 0.0], 7.25, 8.62, 5.35, "satin", Y, n=20, mask=PART)
    cyl(hand, "ratchet/spring", [0.0, 0.0, 6.53], 1.35, 1.17, "brushed", mask=0)
    pawl = body(hand, "plunger", [0.0, 0.0, BASE + 0.49], Q=I, mass=0.0052, dims=(1, 1, 2))
    slide(pawl, "lift", EZ, [-0.08, 0.56], k=620.0, rest=-preload, c=3.25)
    ball(
        pawl,
        "pawl",
        [0, 0, 0],
        0.45,
        "steel",
        mask=PART,
        mu=0.015,
        priority=2,
        solref=".001 1",
        solimp=".995 .9999 .00002",
    )
    cyl(pawl, "pawl/stem", [0, 0, 0.70], 0.33, 0.55, "steel", mask=0)


class Instrument(Apparatus):
    key = "S12"
    handles = (*BEARING, "ratchet/drive")
    fields = dict(
        diameter="mm",
        error="mm",
        skew="deg",
        screw="deg",
        overrun="deg",
        knob="deg",
        advance="mm",
        rise="mm",
        compression="mm",
        axis_z="mm",
        axis_x="mm",
        ecc="mm",
        click_rate="mm/s",
        load_cell="N",
    )
    monitor_pairs = {
        "fixed_N": ("fixed/face", BEARING),
        "moving_N": ("live/face", BEARING),
        "cradle": ("rest", BEARING),
        "tooth_N": ("pawl", TEETH),
        "abnormal": (("frame/lock", "spindle/arm", "rod", "anvil/arm"), BEARING),
    }

    def __init__(
        self,
        seed=0,
        *,
        gap=None,
        radius=11.0,
        stiffness=700000.0,
        loss=0.00116,
        spring=1.52,
        skew=0.0,
    ):
        rng = np.random.default_rng(seed)
        self.gap = (
            (0.012 if seed == 0 else float(rng.uniform(0.009, 0.016))) if gap is None else gap
        )
        self.radius = radius
        self.skew = skew
        self.k = stiffness
        self.loss = loss
        self.preload = spring
        self.configure(
            seed,
            dict(origin=C.tolist(), drive=WHEEL.tolist(), diameter=2 * radius, lead=PITCH),
            gap=self.gap,
            skew=skew,
            radius=radius,
            preload=spring,
            stiffness=stiffness,
            loss=loss,
        )

    def build(self, w, root):
        frame(w)
        race(w, root, self.radius, self.skew)
        stop(w, root, self.gap, self.k, self.loss, self.preload)

    def measure(self, m, d, obs):
        center = self.pos(d, "bearing")
        skew = math.degrees(math.asin(min(1.0, abs(self.R(d, "bearing")[1, 0]))))
        diameter = self.xyz(d, "fixed/face")[1] - 1.4 - (self.xyz(d, "live/face")[1] + 1.5)
        screw = self.deg(d, "screw/turn")
        delta = self.deg(d, "stop/overrun")
        disp = -self.mm(d, "cell")
        return dict(
            diameter=diameter,
            error=abs(diameter - 2.0 * self.radius),
            skew=skew,
            screw=screw,
            overrun=delta,
            knob=screw + delta,
            advance=self.mm(d, "screw/feed"),
            rise=self.mm(d, "lift"),
            compression=disp,
            axis_z=center[2] - C[2],
            axis_x=center[0] - C[0],
            ecc=abs(center[1] - C[1]),
            click_rate=1000 * d.qvel[self.dof["lift"]],
            load_cell=self.k * 0.001 * disp,
        )

    def indicate(self, m, d):
        # External stop pickup, masked at low speed. The public circular scale has 0.01 mm divisions.
        return dict(
            tick=round((22.0 + self.gap - self.mm(d, "screw/feed")) * 100.0),
            click=bool(d.qvel[self.dof["lift"]] < -0.0018),
        )


def drive(
    s,
    g,
    *,
    tilt=45.0,
    depth=4.0,
    travel=40.0,
    grip=11.5,
    light=5.3,
    heading=90.0,
    height=-1.2,
    stop_click=True,
    trim=8.0,
    first=4.0,
    wait=0.32,
    release=True,
):
    p = np.array(g.origin)
    axis = np.array(g.drive)
    Q = rot("z", heading)

    def point(a, gap=0.0):
        return axis + [0.0, -depth - gap, 0.0], rot("y", a) @ rot("x", tilt) @ rot("z", 90.0)

    def rotate(a, b, seconds, name):
        s.track(seconds, lambda t: point(a + (b - a) * t), 1, name, pre=1.0, corr=0.3)
        s.wait(0.12)

    s.photo("head", "instrument")
    a = -travel * 0.5
    pos, R = point(0.0, 72.0)
    transfer(s, 1, pos, R, 29.0, 2.1, 0.065, "access")
    pos, R = point(a * 0.65, 34.0)
    s.move(pos, 0.72, R, 24.0, i=1)
    pos, R = point(a)
    s.move(pos, 0.75, R, 23.0, i=1)
    s.settle(0.26, 1)
    s.pinch(GRIP + 0.45, 0.24, 1)
    s.pinch(grip, 0.38, 1, "engage")
    s.require_grip(GRIP - 0.14, GRIP + 0.16, 1)
    rotate(a, a + first, 0.46, "approach")
    s.note("zero", scale=s.obs["display"]["tick"])
    pos = p + [0, 0, height]
    s.move(pos + [0, 0, 36], 1.55, Q, 15.0, i=0)
    s.move(pos, 0.54, i=0)
    s.settle(0.24, 0, "address")
    s.pinch(7.42, 0.24, 0)
    s.pinch(light, 0.34, 0, "held")
    s.require_grip(6.8, 7.19, 0)
    s.photo("left_wrist", "land")
    b = a + first
    if not stop_click:
        rotate(b, a + travel, 2.65, "travel")
        b = a + travel
    else:
        step = 0.22

        for t in range(1, round((travel - first) / step) + 1):
            rate = min(1.0, t / 12)
            b += step * rate
            s.cart(1, *point(b))
            s.tick()
            if s.obs["display"]["click"]:
                s.note("click", angle=b - a)
                rotate(b, b + trim, 0.16, "stop")
                b += trim
                break
    s.wait(0.24, name="contact")
    s.photo("right_wrist", "stop")
    s.pinch(22.0, 0.38, 1, "release")
    s.wait(wait, name="read")
    s.note("scale", value=s.obs["display"]["tick"] * 0.01)
    pos, R = point(b, 34.0)
    s.move(pos, 0.75, R, i=1)
    pos, R = point(0.0, 68.0)
    s.move(pos, 0.82, R, i=1)
    transfer(s, 1, [365.0, -201.0, 140.0], I, 49.0, 2.05, 0.07, "out")
    if release:
        s.pinch(16.0, 0.30, 0, "clear-race")
        s.move(p + [0.0, 0.0, 36.0], 0.62, Q, i=0)
        s.move([361.0, 185.0, 142.0], 1.46, I, 43.0, i=0)
    s.wait(0.42, name="final")


def held_race(v):
    flags = np.zeros_like(v["pads"], dtype=int)
    f = np.zeros_like(v["load"])
    for n in BEARING:
        flags |= v["held/" + n].astype(int)
        f += v["force/" + n]
    return ((flags & 3) == 3) & (f > 0.5)


def score(trace, scene):
    v = evaluation(trace, scene)
    supported = held_race(v)
    held = gripped(v, "ratchet/drive", 1)
    double = (v["fixed_N"] > 0.1) & (v["moving_N"] > 0.1)
    loaded = (
        double
        & (v["error"] <= 0.03)
        & (v["skew"] <= 1.0)
        & (abs(v["axis_x"]) < 0.6)
        & (abs(v["axis_z"]) < 0.75)
    )
    v.require(v["abnormal"].max() <= 0.01, "frame_contact")
    v.require(np.any(supported & held & double), "no_dual_grip")
    v.require(np.ptp(v["advance"]) > 0.006, "no_advance")
    r = v["overrun"]
    v.require((np.ptp(v["knob"][held]) if held.any() else 0) > 8.0, "finger_slip")
    clicks = []
    for a, b in blocks((v["rise"] > 0.17) & held & double & supported, v.steps(5)):
        if not a or b >= v.N:
            continue
        prev = blocks((v["rise"][:a] < 0.055) & held[:a])
        after = blocks((v["rise"][b:] < 0.055) & held[b:])
        if not prev or not after:
            continue
        i = prev[-1][1] - 1
        j = b + after[0][0]
        if r[j] - r[i] > 9.0 and abs(v["screw"][j] - v["screw"][i]) < 7.0 and loaded[a:b].all():
            clicks.append((i, j))
    v.require(bool(clicks), "no_reset")
    released = np.flatnonzero(held)
    start = min(v.N, int(released[-1] + 1)) if len(released) else v.N
    fi = v["fixed_N"][start:]
    fo = v["moving_N"][start:]
    mm = v["diameter"][start:]
    drift = np.ptp(mm[: v.steps(200) + 1])
    v.require(drift <= 0.01, "drift")
    ok = (
        (v["fixed_N"] >= 5.0)
        & (v["moving_N"] >= 5.0)
        & (v["fixed_N"] <= 10.0)
        & (v["moving_N"] <= 10.0)
    )
    valid, ms = v.terminal(loaded & ok & (~held) & (v["pads"] == 0), 200.0)
    v.require(
        len(blocks(loaded & ok & (~held) & supported, v.steps(200))) >= 1, "unsupported_readout"
    )
    observed = round(22.0 + scene.gap - v["advance"][-1], 2)
    v.require(abs(observed - 2.0 * scene.radius) <= 0.03, "readout")
    v.require(valid, "measurement_force")
    return certify(
        v,
        primary=v["error"][-1],
        fixed_N=fi[-1],
        movable_N=fo[-1],
        peak_N=v["moving_N"].max(),
        measured=v["diameter"][-1],
        graduation_mm=observed,
        drift_mm=drift,
        resets=len(clicks),
        relative_deg=r[-1],
        lift=v["rise"].max(),
        skew_deg=v["skew"][-1],
        hold_ms=ms,
    )
