"""S21. Two movable saddles, compliant shoe locks, free 10 mm rolls and one loose strip."""

import math
import numpy as np
from .platform import (
    shape,
    body,
    free,
    box,
    cyl,
    shaft,
    slide,
    ratio,
    PART,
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
from .dials import thread

X0 = 380.0
SPAN = 132.0
Y0 = 35.0
AX = np.array([X0, Y0, 43.0])
MID = np.array([X0, Y0, 51.0])
TRAY = np.array([378.0, -207.0, 41.0])
STRIP = np.array([231.0, 18.0, 6.0])
PUSH = -91.0
OFF = -93.0
SIDES = ("near", "far")
PITCH = 15.0  # um/degree on the cam


def table(w):
    box(w, "liner", [378.0, -24.0, 3.0], [359.0, 466.0, 6.0], "abs")
    box(w, "beam", [X0, -24.0, 11.0], [314.0, 180.0, 10.0], "anodic")
    box(w, "rail", [X0, PUSH, 18.0], [268.0, 16.0, 4.0], "brushed", mu=0.74)
    for n in (-1, 1):
        box(w, "rail" + str(n), [X0, Y0 + n * 23.0, 18.0], [270.0, 11.0, 4.0], "steel")
    box(w, "upper/pillar", [X0, 125.0, 76.0], [47.0, 47.0, 140.0], "grey")
    box(w, "upper/bracket", [X0, 81.0, 143.0], [26.0, 41.0, 21.0], "brushed")
    cyl(w, "upper/spindle", [X0, 57.0, 143.0], 3.0, 9.0, "steel", Y)
    cyl(w, "upper/mandrel", [X0, Y0, 143.0], 5.0, 35.0, "bright", Y)
    box(w, "tray", [TRAY[0], TRAY[1], 8.0], [254.0, 50.0, 16.0], "ink")
    for j in (-1, 1):
        box(w, "rack" + str(j), TRAY + [j * 71.0, 0.0, -14.0], [9.0, 34.0, 22.0], "pine", mu=0.80)
    b = free(w, "stock", TRAY, 0.022, STRIP)
    box(
        b,
        "coupon",
        [0, 0, 0],
        STRIP,
        "ivory",
        mask=PART,
        mu=1.18,
        solref=".0013 1.12",
        solimp=".982 .999 .00004",
        friction="1.18 .000012 .000001",
    )


def saddle(w, root, n, x, drag, failed):
    b = body(w, n, [x, 0.0, 0.0], mass=0.18, dims=(31.0, 151.0, 20.0), com=(0.0, -18.0, 24.0))
    slide(b, n + "/x", EX, [-23.0, 23.0], c=0.69, drag=0.106)
    box(b, n + "/plate", [0, -9.0, 24.25], [29.0, 138.0, 8.0], "coal", mask=PART)
    for j in (-1, 1):
        box(
            b,
            n + "/boss" + str(j),
            [0.0, Y0 + j * 20.0, 36.0],
            [18.0, 6.0, 15.5],
            "satin",
            mask=PART,
        )
        cyl(b, n + "/top" + str(j), [0.0, Y0 + j * 20.0, 43.7], 9.0, 6.0, "satin", Y, mask=PART)
        cyl(b, n + "/axle" + str(j), [0.0, Y0 + j * 20.0, 43.0], 3.1, 9.0, "brass", Y, mask=PART)
    a = body(b, n + "/bearing", [0, Y0, 43.0], mass=0.020, dims=(10.0, 33.0, 10.0))
    shaft(a, n + "/rotation", EY, None, c=1.0e-5, drag=(0.005 if failed else 7.0e-6))
    # The centre 22.9 mm is a true 10 mm cylinder. Rounded ends leave the
    # full 18 mm specimen width on the land. Analytic line / plane contact.
    shape(
        a,
        n + "/spindle",
        "capsule",
        [0, 0, 0],
        [5.0, 11.45],
        "bright",
        Y,
        mask=PART,
        mu=0.43,
        priority=3,
        friction=".43 .000013 .000001",
        solref=".0013 1.12",
        solimp=".983 .999 .00004",
    )
    box(b, n + "/bracket", [0.0, -76.0, 33.0], [28.0, 34.0, 9.0], "steel", mask=PART)
    # Keyed brake with a true, compressible shoe. Torque raises a helical plunger.
    t = body(
        b, n + "/key", [0.0, PUSH, 59.0], mass=0.038, dims=(23.0, 23.0, 27.0), com=(0, 0, -5.0)
    )
    shaft(t, n + "/angle", EZ, [-29.0, 3.0], drag=drag, c=0.00058, inertia=3.8e-6)
    box(t, n + "/handle", [0.0, 0.0, 0.0], [16.0, 16.0, 24.0], "pine", mask=PART, mu=1.24)
    cyl(t, n + "/hub", [0.0, 0.0, -15.0], 13.0, 6.0, "brushed", mask=PART)
    cyl(t, n + "/screw", [0.0, 0.0, -19.65], 4.0, 3.3, "steel", mask=PART)
    l = body(b, n + "/plunger", [0.0, PUSH, 26.0], mass=0.008, dims=(9.0, 9.0, 4.0))
    slide(l, n + "/advance", -EZ, [-0.5, 0.12], c=0.8)
    thread(root, n + "/angle", n + "/advance", PITCH)
    cyl(l, n + "/follower", [0.0, 0.0, 0.0], 6.0, 4.0, "steel", mask=PART)
    h = body(l, n + "/shoe", mass=0.004, dims=(14.0, 10.0, 3.0))
    slide(h, n + "/spring", EZ, [-0.39, 0.15], k=12000.0, rest=-0.195, c=3.6)
    box(
        h,
        n + "/brake",
        [0.0, 0.0, -4.5],
        [13.0, 10.0, 3.0],
        "rubber",
        mask=PART,
        mu=0.89,
        priority=3,
        solref=".0014 1.12",
        solimp=".977 .999 .00006",
    )


class Instrument(Apparatus):
    key = "S21"
    handles = ("coupon", "near/handle", "far/handle")
    monitor_pairs = {
        "tray": ("coupon", ("rack-1", "rack1")),
        "shoulders": (
            "coupon",
            [n + "/" + k + str(i) for n in SIDES for i in (-1, 1) for k in ("boss", "top")]
            + ["upper/mandrel"],
        ),
    }
    fields = dict(x="mm", y="mm", z="mm", span="mm", mid="mm", end="mm", tilt="deg", yaw="deg")
    for n in SIDES:
        fields.update(
            {
                n + "/x": "mm",
                n + "/turn": "deg",
                n + "/rise": "mm",
                n + "/spin": "deg",
                n + "/loss": "N m",
            }
        )
        monitor_pairs[n + "/support"] = (n + "/spindle", "coupon")
        monitor_pairs[n + "/clamp"] = (n + "/brake", "rail")

    def __init__(self, seed=0, *, start=None, span=None, seized=False):
        rng = np.random.default_rng(seed)
        self.span = (
            (SPAN if not seed else float(rng.integers(61, 70)) * 2.0) if span is None else span
        )
        self.start = np.array([X0 - 73.0, X0 + 75.0]) if start is None else np.array(start)
        self.seized = seized
        self.drag = 0.00475 if not seed else rng.uniform(0.0043, 0.0051)
        self.configure(
            seed,
            dict(
                start=self.start.tolist(),
                target=[X0 - self.span * 0.5, X0 + self.span * 0.5],
                tray=TRAY.tolist(),
                place=MID.tolist(),
                offset=OFF,
                lock=PUSH,
            ),
            brake=self.drag,
            seized=seized,
        )

    def build(self, w, root):
        table(w)
        for n, x in zip(SIDES, self.start):
            saddle(w, root, n, x, self.drag, self.seized and n == "far")

    def measure(self, m, d, obs):
        z = {}
        for n in SIDES:
            z[n + "/x"] = self.xyz(d, n + "/spindle")[0]
            z[n + "/turn"] = self.deg(d, n + "/angle")
            z[n + "/rise"] = -self.mm(d, n + "/advance")
            z[n + "/spin"] = self.deg(d, n + "/rotation")
            z[n + "/loss"] = m.dof_frictionloss[self.dof[n + "/rotation"]]
        x, y, h = self.pos(d, "stock")
        A = self.R(d, "stock")
        yaw = math.degrees(math.atan2(A[1, 0], A[0, 0]))
        tilt = math.degrees(math.asin(np.clip(A[2, 0], -1.0, 1.0)))
        mid = (z["near/x"] + z["far/x"]) * 0.5
        z.update(
            x=x,
            y=y,
            z=h,
            span=z["far/x"] - z["near/x"],
            mid=mid - X0,
            end=2 * (x - mid),
            tilt=tilt,
            yaw=yaw,
        )
        return z

    def indicate(self, m, d):
        a = self.read(m, d)
        return dict(
            position=[round(a[n + "/x"] * 50) / 50.0 for n in SIDES],
            force=[round(a[n + "/clamp"], 2) for n in SIDES],
        )


def drive(
    s, g, *, shift=0.0, grow=0.0, miss=False, tilt=0.0, close=15.6, xoff=0.0, sink=0.0, hand=13.95
):
    s.photo("head", "test-span")
    for i, n in enumerate(SIDES):
        x = s.obs["display"]["position"][i]
        target = g.target[i] + shift + grow * (-0.5 if i == 0 else 0.5)
        p = np.array([x, g.lock, 55.0])
        s.move(p + EZ * 43.0, 1.18, I, 27.0)
        s.move(p, 0.57)
        s.settle(0.24)
        s.pinch(16.5, 0.25)
        s.pinch(hand, 0.41, name="grip")
        s.require_grip(15.8, 16.38)
        q = rot("z", -23.0)
        s.move(p, 0.74, q)
        s.settle(0.22, name="released")
        for _ in range(3):
            err = target - s.obs["display"]["position"][i]
            if abs(err) < 0.041:
                break
            p += EX * err
            s.move(p, 0.39 + 0.036 * abs(err), q)
            s.settle(0.21, name="read-scale")
        if not (miss and i == 1):
            s.move(p, 0.79, I)
            s.wait(0.19, "preload")
        s.pinch(26.0, 0.32)
        s.wait(0.18, "lock")
        s.move(p + EZ * 40.0, 0.58)
    grip = np.array(g.tray) + EX * g.offset
    s.move([327.0, -133.0, 106.0], 1.0, I, 26.0)
    s.move(grip + EZ * 46.0, 0.79)
    s.move(grip, 0.61)
    s.settle(0.23)
    s.pinch(18.45, 0.30)
    s.pinch(close, 0.43, name="strip")
    s.require_grip(17.78, 18.15)
    s.move(grip + EZ * 52.0, 0.86)
    goal = np.array(g.place) + EX * (g.offset + xoff)
    Q = rot("z", tilt)
    s.move(goal + EZ * 42.0, 1.54, Q)
    s.settle(0.28)
    s.move(goal + EZ * 4.0, 0.84)
    s.move(goal + EZ * sink, 0.52)
    s.wait(0.19, "support")
    s.pinch(26.0, 0.35, name="free")
    s.move(goal + EZ * 47.0, 0.63)
    s.move([301.0, -112.0, 123.0], 1.24, I, 36.0)
    s.wait(0.48, name="clear")
    s.photo("head", "seated")


def score(trace, scene):
    v = evaluation(trace, scene)
    mask = (
        (abs(v["span"] - scene.span) <= 0.50)
        & (abs(v["mid"]) <= 0.25)
        & (abs(v["end"]) <= 1.0)
        & (abs(v["yaw"]) <= 1.0)
    )
    t0 = np.flatnonzero(gripped(v, "coupon"))
    v.require(len(t0) and v["tray"][0] > 0.01, "pickup")
    v.require(v["shoulders"].max() < 0.005, "wrong_seat")
    shift = []
    for n in SIDES:
        f = v[n + "/clamp"]
        x = v[n + "/x"]
        unlocked = blocks(gripped(v, n + "/handle") & (f < 0.02), v.steps(65))
        v.require(f[0] > 0.45 and len(unlocked) > 0, "release/" + n)
        v.require(v[n + "/loss"].max() < 0.0003, "seized")
        v.require(f[-1] > 0.50, "lock/" + n)
        v.require(v[n + "/support"][-1] > 0.008, "rest/" + n)
        mask &= (v[n + "/support"] > 0.008) & (f > 0.50)
        start = t0[0] if len(t0) else 0
        v.require(
            f[start:].min() > 0.5 and (not unlocked or unlocked[0][1] < start), "preload/" + n
        )
        shift.append(np.ptp(x[start:]))
    v.require(max(shift) <= 0.10, "drift")
    v.require(abs(v["span"][-1] - scene.span) <= 0.50, "span")
    v.require(abs(v["mid"][-1]) <= 0.25, "middle")
    v.require(abs(v["end"][-1]) <= 1.0, "overhang")
    v.require(abs(v["yaw"][-1]) <= 1.0, "yaw")
    ms = terminal(v, mask, 300, "support")
    return certify(
        v,
        primary=abs(v["span"][-1] - scene.span),
        span_mm=v["span"][-1],
        center_mm=v["mid"][-1],
        overhang_mm=v["end"][-1],
        yaw_deg=v["yaw"][-1],
        drift_mm=max(shift),
        forces_N=[v[k + "/support"][-1] for k in SIDES],
        brakes_N=[v[k + "/clamp"][-1] for k in SIDES],
        hold_ms=ms,
    )
