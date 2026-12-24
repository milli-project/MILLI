"""S03 two-arm post clamp with a sliding brake, radial adjustment screw and proof load."""

from .platform import (
    body,
    box,
    cyl,
    slide,
    shaft,
    ring,
    ratio,
    PART,
    HANDS,
    FIXED,
    EX,
    EY,
    EZ,
    X,
    Y,
    I,
    rot,
    Apparatus,
    gripped,
    terminal,
    evaluation,
    certify,
    blocks,
    angle,
)
from ..core import add, group
import math
import numpy as np
import cv2

C = np.array([335.0, 0.0, 0.0])
KNOB = C + [0.0, -35.0, 62.1]
LEFT = np.array([0.0, 52.0, 104.2])
HT = 104.0
PITCH = 0.795
ARMS = ("bracket/edge", "lock/knob")
ROLLER = (-38.0, 38.0)
R = 6.35
HEIGHT = 76.2


class Instrument(Apparatus):
    key = "S03"
    proof_load = -1.0
    ports = ("reticle",)
    handles = ARMS
    monitor_pairs = {
        "faceA": ("post", "rib0"),
        "faceB": ("post", "rib1"),
        "brake": ("post", "shoe"),
        "thrust": ("shoe", "screw/tip"),
    }
    fields = dict(
        height="mm",
        yaw="deg",
        spin="deg",
        advance="mm",
        slip="mm",
        spring="mm",
        displacement="mm",
        test_N="N",
        axis_mm="mm",
        azimuth_deg="deg",
        speed="mm/s",
    )

    def __init__(self, seed=0, *, rise=None, angle=None, preload=0.021):
        rng = np.random.default_rng(seed)
        self.rise = (float(rng.uniform(2.3, 5.5)) if seed else 4.0) if rise is None else rise
        self.angle = (float(rng.uniform(-3.8, 3.8)) if seed else 3.35) if angle is None else angle
        self.preload = preload
        self.configure(
            seed,
            dict(origin=C.tolist(), focal_length=62.0, scale=13.0, pitch=PITCH),
            nominal_rise=self.rise,
            azimuth=self.angle,
            setting=preload,
        )

    def build(self, w, root):
        fixed = body(w, "sleeve", C)
        cyl(fixed, "seat", [0, 0, 4], 12.7, 8, "anodic")
        ring(fixed, "sleeve", [0, 0, 31], 7.15, 12.7, 46, "anodic", n=24)
        ring(fixed, "collar", [0, 0, 72.8], 7.15, 12.7, 6.8, "coal", n=24)
        for k in range(-9, 10):
            A = rot("z", k * 15.0)
            box(
                fixed,
                f"slot/{k}",
                A @ [0, 10, 61.7],
                [2 * 12.7 * math.tan(math.pi / 24), 5.4, 15.4],
                "coal",
                A,
            )
        # Contact lands oppose the spring brake along two separate generators of the bore.
        for n, degrees in enumerate(ROLLER):
            U = rot("z", degrees)
            box(
                fixed,
                "rib" + str(n),
                U @ [0, R + 0.51, 48],
                [1.9, 1.02, 48],
                "brass",
                U,
                mu=0.44,
                solref=".002 1.25",
                solimp=".976 .997 .00004",
            )
        post = body(w, "optical-post", C, mass=0.074, dims=(21, 66, 96), com=(0, 12.0, 71.0))
        slide(post, "post/y", EY, [-0.12, 0.12], c=1.5)
        slide(post, "post/z", EZ, [-8.0, 14.0], c=0.16)
        shaft(post, "post/yaw", EZ, [-14.0, 14.0], c=0.00005)
        cyl(post, "post", [0, 0, 51.0], R, 78, "steel", mask=PART, mu=0.40, solref=".0015 1.3")
        box(post, "bracket/base", [0, 23.0, 92.5], [18.0, 64.0, 5.0], "anodic", mask=PART)
        box(post, "bracket/edge", [0, 52.0, 109.0], [18.0, 17.0, 28.0], "pine", mask=PART, mu=1.3)
        cyl(post, "mirror/back", [0.0, 0.0, HT], 12.0, 7.0, "coal", Y, mask=PART)
        cyl(post, "mirror/window", [0.0, -4.0, HT], 10.75, 1.0, "bright", Y, mask=PART)
        # Nominal screw axis is 14.1 mm below the rim. Radial spring force persists when unlocked.
        shoe = body(w, "brake-shoe", C + [0.0, -8.35, 62.1], mass=0.007, dims=(5, 4, 9))
        slide(shoe, "shoe/y", EY, [-0.22, 0.24], c=0.64, k=1750, rest=0.48)
        box(
            shoe,
            "shoe",
            [0, 0, 0],
            [5.0, 4.0, 9.0],
            "brass",
            mask=PART,
            mu=0.48,
            solref=".0013 1.3",
        )
        lead = body(w, "screw", KNOB, mass=0.019, dims=(16.0, 28.0, 16.0))
        slide(lead, "feed", EY, [-0.45, 0.45], c=3.0, inertia=0.005)
        shaft(lead, "turn", EY, [-42.0, 23.0], c=0.00045, drag=0.0013)
        cyl(lead, "lock/knob", [0, 0, 0], 7.85, 12.2, "pine", Y, mask=PART, mu=1.3)
        cyl(lead, "lock/stud", [0, 14.0, 0], 2.85, 15.8, "steel", Y, mask=PART)
        cyl(
            lead,
            "screw/tip",
            [0, 23.275 + self.preload * 0.5, 0],
            1.9,
            2.75 + self.preload,
            "satin",
            Y,
            mask=PART,
            solref=".001 1.2",
            solimp=".985 .999 .00006",
        )
        ratio(
            root,
            "turn",
            "feed",
            2.0 * math.pi / (PITCH * 0.001),
            tau=0.0018,
            imp=".985 .999 .00006",
        )
        # The auxiliary load is a separate, limited test stand input. It cannot move the arm.
        add(
            group(root, "actuator"),
            "motor",
            name="axial-proof",
            joint="post/z",
            gear="1",
            ctrllimited="true",
            ctrlrange="-1 0",
        )

    def ready(self, m, d):
        self.aux = np.array([m.actuator("axial-proof").id])

    def measure(self, m, d, obs):
        dz = self.xyz(d, "mirror/window")[2] - HT
        yaw = self.deg(d, "post/yaw")
        return dict(
            height=dz,
            yaw=yaw,
            spin=self.deg(d, "turn"),
            advance=self.mm(d, "feed"),
            slip=self.mm(d, "post/y"),
            spring=self.mm(d, "shoe/y"),
            test_N=-d.actuator_force[self.aux[0]],
            displacement=self.mm(d, "post/z"),
            axis_mm=dz - self.rise,
            azimuth_deg=yaw - self.angle,
            speed=1000 * d.qvel[self.dof["post/z"]],
        )

    def expose(self, m, d, cam):
        data = self.measure(m, d, {})
        # Calibrated return at 62 mm. Vertical and horizontal offsets are sampled on a reticle.
        u = 119.5 + 13.0 * 62.0 * math.tan(math.radians(data["azimuth_deg"]))
        v = 119.5 - 13.0 * data["axis_mm"]
        y, x = np.mgrid[:240, :240]
        a = np.where(((x + 1) % 26 == 0) | ((y + 1) % 26 == 0), 42, 14.0)
        a[119:121, :] = 72.0
        a[:, 119:121] = 72.0
        a = np.maximum(a, 240 * np.exp(-((x - u) ** 2 + (y - v) ** 2) / 12.0))
        return np.uint8(np.round(a)), dict(name=cam, pitch_mm=1 / 13.0, focal_mm=62.0)


def observe(s):
    im, cal = s.photo("reticle", "sight")
    y, x = np.mgrid[:240, :240]
    a = np.where(im > 80.0, im, 0.0)
    if a.sum() < 900:
        raise RuntimeError("no visible mark")
    dh = (119.5 - (y * a).sum() / a.sum()) * cal["pitch_mm"]
    yaw = math.degrees(
        math.atan(((x * a).sum() / a.sum() - 119.5) * cal["pitch_mm"] / cal["focal_mm"])
    )
    s.note("sight", height=dh, angle=yaw)
    return dh, yaw


def drive(
    s,
    g,
    *,
    travel=21.0,
    grip=13.0,
    angle_tilt=60.0,
    depth=4.0,
    retighten=True,
    push=True,
    force=14.15,
    bow=0.07,
    press=0.154,
    proof=True,
    bias=0.0,
):
    def grasp(z, theta):
        R = rot("z", theta)
        return C + R @ LEFT + z * EZ, R

    def knob(a, b=0.0):
        return KNOB + [0.0, -depth - b, 0.0], rot("y", a) @ rot("x", angle_tilt) @ rot("z", 90.0)

    def walk(a, b, secs, tag):
        s.track(secs, lambda t: knob(a + t * (b - a)), 1, tag, pre=1.0, corr=0.3)
        s.wait(0.12)

    s.photo("head", "assembly")
    z0, a0 = observe(s)
    p0, Q = grasp(0, 0)
    s.move(p0 + [0, 0, 29], 0.84, Q, 25.0, i=0)
    s.move(p0, 0.43, i=0)
    s.settle(0.28, i=0)
    s.pinch(17.34, 0.24, 0)
    s.pinch(force, 0.27, 0, "supported")
    s.photo("left_wrist", "elevation")
    s.require_grip(16.87, 17.16, 0)
    a = travel * 0.5
    from .platform import transfer

    p, Q = knob(0.0, 70.0)
    transfer(s, 1, p, Q, 29.0, 2.0, bow, "side")
    p, Q = knob(0.0, 35.0)
    s.move(p, 0.65, Q, 26.0, i=1)
    p, Q = knob(a)
    s.move(p, 0.89, Q, 26.0, i=1)
    s.settle(0.24, 1, "approach")
    s.pinch(16.12, 0.24, 1)
    s.pinch(grip, 0.31, 1, "held")
    s.require_grip(15.4, 16.0, 1)
    walk(a, -a, 1.12, "unlocked")
    dz, da = observe(s)
    level = -dz
    aim = -da

    def align(h, q, t):
        p, Q = grasp(h, q)
        s.move(p, t, Q, i=0)
        s.settle(0.24, i=0, name="height")

    align(level, aim, 0.92)
    for _ in range(2):
        dz, da = observe(s)
        if abs(dz) < 0.07 and abs(da) < 0.2:
            break
        level -= dz
        aim -= da
        align(level, aim, 0.26)
    if bias:
        level += bias
        align(level, aim, 0.32)
    s.photo("right_wrist", "azimuth")
    if retighten:
        walk(-a, a + 2.5, 1.20, "locked")
    s.pinch(25.0, 0.30, 1, "free-knob")
    # A changed rig pose can put the fifth wrist joint against its limit as
    # the fingers clear the knob. Preflight both segments on scratch IK and
    # start unwinding earlier if needed, without changing the grasp or turn.
    from engine.milli_robots.motion import ReachError
    from ..core import ease, mix

    retract_angle = a + 2.5 if retighten else -a
    duration = 0.65
    samples = round(duration * s.hz)
    for straight in (32.0, 24.0, 18.0, 12.0):
        away = (knob(retract_angle, straight), knob(0.0, 70.0))
        previous = s.q[1].copy()
        origin, initial = s.targets[1]
        try:
            for target, orientation in away:
                for u in np.arange(1, samples + 1) / samples:
                    t = ease(u)
                    xyz = origin + t * (target - origin)
                    previous = s.chains[1].solve(
                        0.001 * xyz, mix(initial, orientation, t), previous
                    )
                origin, initial = target, orientation
        except ReachError:
            continue
        break
    else:
        raise ReachError("no feasible withdrawal from post knob")
    for target, orientation in away:
        s.move(target, duration, orientation, i=1)
    transfer(s, 1, [365.0, -201.0, 140.0], I, 49.0, 2.0, bow, "right-out")
    s.pinch(26.0, 0.28, 0, "free-bracket")
    p, Q = grasp(level, aim)
    s.move(p + EZ * 29.0, 0.55, Q, i=0)
    s.wait(0.15, name="hands-clear")
    if push:
        s.pinch(4.0, 0.36, 0)
        s.move(p + EZ * (123.0 + 6.07 - LEFT[2] - press), 0.41, Q, i=0)
        s.wait(0.24, name="manual-probe")
        s.move(p + EZ * 29.0, 0.34, Q, i=0)
    s.move([346.0, 181.0, 143.0], 0.94, I, 48.0, i=0, name="released")
    s.wait(0.27)
    observe(s)
    if proof:
        s.challenge()
    s.wait(0.45, name="clear")
    observe(s)


def score(trace, scene):
    v = evaluation(trace, scene)
    holder = gripped(v, ARMS[0], 0)
    knob = gripped(v, ARMS[1], 1)
    opened = (v["thrust"] < 0.10) & (v["spin"] < -6) & holder & knob
    v.require(np.any(opened), "did_not_unlock")
    if opened.any():
        v.require(np.ptp(v["height"][opened]) > 1.5, "no_unlocked_travel")
        v.require(v["brake"][opened].mean() > 0.05, "missing_spring")
    locked = (v["thrust"] > 1.0) & (v["faceA"] > 0.1) & (v["faceB"] > 0.1) & (v["brake"] > 1.0)
    load = (v["test_N"] >= 0.9999) & (v["pads"] == 0)
    ok = (abs(v["axis_mm"]) <= 0.25) & (abs(v["azimuth_deg"]) <= 0.5)
    spans = blocks(load, v.steps(200))
    v.require(len(spans) == 1, "no_proof")
    slip = 0.0
    manual = 0.0
    peak = 0.0
    for start, end in spans:
        base = max(0, start - v.steps(70))
        slip = max(slip, float(np.ptp(v["height"][base:end])))
        v.require(locked[base:end].all() and ok[base:end].all(), "lost_lock")
        lock_grip = holder & knob & locked & ok
        v.require(lock_grip.any(), "no_retightening")
        if lock_grip.any():
            u = int(np.flatnonzero(lock_grip)[-1])
            gap = blocks((v["pads"][u:start] == 0), v.steps(100))
            if gap:
                i = u + gap[0][1]
                probe = v["force/bracket/edge"][i:start]
                peak = probe.max(initial=0.0)
                manual = max(
                    (
                        (b - a) * v.ms
                        for a, b in blocks((probe > 0.025) & (v["held/lock/knob"][i:start] == 0))
                    ),
                    default=0.0,
                )
            v.require(manual >= 100.0 and peak < 3.2, "active_inspection")
    v.require(slip <= 0.10, "axial_slip")
    ms = terminal(v, ok & locked & (v["test_N"] == 0.0), 300)
    return certify(
        v,
        primary=abs(v["axis_mm"][-1]),
        angle_deg=abs(v["azimuth_deg"][-1]),
        manual_ms=manual,
        push_N=peak,
        slip_mm=slip,
        lock_N=v["thrust"][-1],
        hold_ms=ms,
        left_N=v["faceA"][-1],
        right_N=v["faceB"][-1],
    )
