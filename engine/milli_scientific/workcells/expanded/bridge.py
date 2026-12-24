"""S19. Metre bridge with a spring jockey and a moving-coil centre-zero detector."""

import math
import numpy as np
import cv2
from .platform import (
    body,
    box,
    cyl,
    ball,
    slide,
    shaft,
    ring,
    PART,
    FIXED,
    HANDS,
    I,
    EX,
    EY,
    EZ,
    Y,
    rot,
    Apparatus,
    gripped,
    evaluation,
    certify,
    blocks,
)
from ..core import group, add
from ..camera import project

FEELER = np.array([320.0, 0.0, 34.0])
TAP = FEELER + [0, 0, 41.0]
DIAL = np.array([180.0, 197.0, 69.0])
SPAN = 32.0
SENSE = 61.0


def meter(w, root):
    g = body(w, "galvanometer", DIAL)
    cyl(g, "bakelite", [0, 0, -36.0], 67.0, 66.0, "ink")
    cyl(g, "skid", [0, 0, -67.0], 69.0, 4.0, "rubber")
    cyl(g, "rim", [0, 0, -6.0], 69.0, 7.0, "brushed")
    cyl(g, "dial", [0, 0, -2.0], 64.0, 1.0, "paper")
    ring(g, "bezel", [0, 0, 2.0], 63.0, 67.0, 9.0, "coal", n=32, mask=0)
    cyl(g, "cover", [0, 0, 4.8], 66.0, 2.1, "acrylic", aff=HANDS, mask=FIXED)
    for j in range(-10, 11):
        q = rot("z", j * 3.2)
        box(
            g,
            "rule/" + str(j),
            q[:, 0] * (55.0 if j % 5 else 53.0),
            [4.0 if j % 5 else 8.0, 0.7, 0.055],
            "ink",
            q,
            mask=0,
        )
    cyl(g, "zero", [0, 0, 1.0], 5.0, 3.5, "brushed", mask=0)
    a = body(g, "moving-coil", mass=0.00078, dims=(60.0, 2.8, 1.9), com=(10.0, 0.0, 0.0))
    shaft(a, "needle", limits=[-34.0, 34.0], k=0.001075, c=0.000033)
    box(a, "pointer", [26.0, 0.0, 0.0], [45.0, 2.3, 0.48], "red", mask=0)
    box(a, "tail", [-7.5, 0, 0], [7.0, 4.6, 1.2], "ink", mask=0)
    add(
        group(root, "actuator"),
        "motor",
        name="coil",
        joint="needle",
        ctrllimited="true",
        ctrlrange="-1 1",
        gear=math.radians(SPAN) * 0.001075,
    )


def plank(w):
    box(w, "mahogany", [320, 0, 11.0], [126.0, 1100.0, 22.0], "oxide")
    box(w, "ruler", [298.0, 0.0, 23.5], [29.0, 1010.0, 3.0], "ivory")
    cyl(w, "wire", [320.0, 0.0, 26.0], 0.32, 1000.0, "steel", Y, mu=0.38)
    box(w, "bus", [336, 0, 23.5], [9.0, 1010.0, 3.0], "copper")
    for k in (-1, 1):
        y = k * 506.0
        box(w, "solder" + str(k), [331.0, y, 25.0], [44.0, 12.0, 6.0], "brass")
        for i in (290.0, 320.0, 341.0):
            cyl(w, f"clamp{i}/{k}", [i, k * 518.0, 31.0], 6.0, 18.0, "gold")
            cyl(w, f"cap{i}/{k}", [i, k * 518.0, 43.0], 7.0, 8.0, "ink" if i == 320.0 else "red")
        box(w, "end" + str(k), [355.0, k * 198.0, 29.0], [24.0, 16.0, 14.0], "anodic")
    box(w, "guide", [360.0, 0.0, 27.0], [11.0, 382.0, 10.0], "brushed")
    b = body(w, "saddle", [360.0, 0.0, 34.0], mass=0.05, dims=(25.0, 21.0, 12.0))
    slide(b, "along", EY, [-176.0, 176.0], drag=0.033, c=0.31)
    box(b, "carriage", [0, 0, 3.0], [18.0, 24.0, 9.0], "coal", mask=PART)
    box(b, "link", [-15.0, 0.0, 6.0], [27.0, 12.0, 7.0], "brass", mask=PART)
    # Jockey is spring-supported in a guide. The contact stud can retreat an extra 1.4 mm.
    a = body(b, "jockey", [-40.0, 0.0, 0.0], mass=0.029, dims=(16, 16, 57), com=(0, 0, 32.0))
    slide(a, "down", EZ, [-9.2, 1.0], k=84.0, c=2.55, rest=3.643)
    slide(a, "float", EX, [-0.4, 0.4], k=1280.0, c=4.6)
    box(a, "handle", [0, 0, 52.0], [16.0, 15.0, 39.0], "ink", mask=PART, mu=1.26)
    cyl(a, "button", [0, 0, 74.0], 7.4, 5.0, "oxide", mask=PART)
    cyl(a, "flange", [0, 0, 28.0], 9.2, 5.0, "brass", mask=PART)
    cyl(a, "tube", [0, 0, 16.0], 4.7, 20.0, "brushed", mask=PART)
    p = body(a, "feeler", mass=0.0022, dims=(2.1, 2.1, 16.0), com=(0, 0, 5.8))
    slide(p, "travel", EZ, [-0.1, 1.4], k=720.0, c=1.85, rest=0.030)
    cyl(p, "neck", [0, 0, 3.0], 0.57, 5.5, "gold", mask=PART)
    ball(
        p,
        "stud",
        [0, 0, 0],
        0.65,
        "brass",
        mask=PART,
        mu=0.42,
        priority=3,
        solref=".0011 1.15",
        solimp=".986 .999 .000045",
    )


class Instrument(Apparatus):
    key = "S19"
    handles = ("handle",)
    fields = dict(
        tap="mm",
        x="mm",
        z="mm",
        tip="mm",
        position="mm",
        delta="mm",
        volts="mV",
        coil="FS",
        swing="deg",
        speed="deg/s",
        angular="FS",
        feed="mm/s",
    )
    monitor_pairs = {"touch": ("stud", "wire"), "copper": (("stud", "neck"), "bus")}

    def __init__(self, seed=0, *, balance=None):
        rng = np.random.default_rng(seed)
        self.zero = (
            (38.4 if not seed else rng.uniform(-100, 100)) if balance is None else balance - 500.0
        )
        self.configure(
            seed,
            dict(
                home=TAP.tolist(),
                dial=DIAL.tolist(),
                swing=SPAN,
                sensitivity=SENSE,
                ends=[-500, 500],
                stroke=7.03,
            ),
            balance_mm=self.zero + 500.0,
        )

    def build(self, w, root):
        plank(w)
        meter(w, root)

    def ready(self, m, d):
        self.aux = np.array([m.actuator("coil").id])

    def transduce(self, m, d):
        # Ratio arms from 0 to 1000 mm with 1 V excitation. Sample and hold an isolated
        # detector signal once per command. Open contact removes all coil drive.
        r = self.read(m, d)
        return np.array([math.tanh(r["volts"] / SENSE) if r["touch"] > 0.015 else 0.0])

    def measure(self, m, d, obs):
        x, y, z = self.xyz(d, "stud")
        a = self.deg(d, "needle")
        return dict(
            tap=self.mm(d, "down"),
            x=x - 320.0,
            z=z,
            tip=self.mm(d, "travel"),
            position=y + 500.0,
            delta=y - self.zero,
            volts=(y - self.zero) if obs["touch"] > 0.015 else 0.0,
            coil=d.actuator_force[self.aux[0]],
            swing=a,
            angular=a / SPAN,
            speed=np.rad2deg(d.qvel[self.dof["needle"]]),
            feed=d.qvel[self.dof["along"]] * 1000,
        )

    def indicate(self, m, d):
        return dict(continuity=bool(self.read(m, d)["touch"] > 0.015))


def angle(s, g):
    im, lens = s.photo("head", "galvanometer")
    angles = np.linspace(-36, 36, 577)[:, None]
    radii = np.linspace(16.0, 46.5, 48)[None, :]
    x = radii * np.cos(np.deg2rad(angles))
    y = radii * np.sin(np.deg2rad(angles))
    xyz = np.stack((x, y, np.zeros_like(x)), axis=-1) + g.dial
    uv = project(lens, xyz).astype(np.float32)
    tile = cv2.remap(im.astype(np.float32), uv, None, cv2.INTER_LINEAR)
    p = np.maximum(0.0, tile[:, :, 0] - tile[:, :, 1] - 10).mean(axis=1)
    # Use the contiguous central lobe only. Interpolate the weighted centre in angular space.
    if p.max() < 8:
        raise RuntimeError("detector occluded or unlit " + str(p.max()))
    a = angles[:, 0]
    w = np.maximum(0.0, p - p.max() * 0.15) * (abs(a - a[p.argmax()]) < 7.0)
    q = float(a @ w / w.sum())
    s.note("pointer", degrees=q, contrast=float(p.max()), live=s.obs["display"]["continuity"])
    return q


def drive(s, g, *, extra=0.0, lift=False, bracket=True, probe=0.47, gap=13.35):
    start = np.array(g.home)
    ref = angle(s, g)
    s.move(start + EZ * 48.0, 1.10, I, 30.0)
    s.move(start, 0.66)
    s.settle(0.22)
    s.pinch(15.48, 0.28)
    s.pinch(gap, 0.41)
    s.require_grip(14.8, 15.15)

    def sample(y):
        p = start + EY * y
        s.move(p, 0.53 + 0.006 * abs(y - s.targets[0][0][1]))
        s.settle(0.19)
        s.move(p - EZ * 5.85, 0.30)
        s.move(p - EZ * (g.stroke + probe), 0.37)
        s.wait(0.40, "contact")
        if not s.obs["display"]["continuity"]:
            raise RuntimeError("no bridge current")
        return angle(s, g) - ref

    def leave():
        p = s.targets[0][0]
        s.move(p + EZ * 1.5, 0.37)
        s.move(p + EZ * (g.stroke + probe), 0.32)
        s.wait(0.16, "isolated")

    lo, hi = -115.0, 115.0
    if bracket:
        for y in (lo, hi):
            r = sample(y)
            if r * y <= 0:
                raise RuntimeError("bridge range")
            leave()
    else:
        lo = hi = -111.0
    y = (lo + hi) * 0.5
    for _ in range(6 if bracket else 1):
        q = sample(y)
        if abs(q) < 0.30:
            break
        if not bracket:
            break
        if q > 0:
            hi = y
        else:
            lo = y
        step = g.sensitivity * math.atanh(np.clip(q / g.swing, -0.83, 0.83))
        z = y - step
        if not lo < z < hi:
            z = 0.5 * (lo + hi)
        leave()
        y = z
    if extra:
        leave()
        sample(y + extra)
    if lift:
        leave()
    s.wait(0.45, "steady")
    angle(s, g)


def score(trace, scene):
    v = evaluation(trace, scene)
    touch = (v["touch"] > 0.015) & gripped(v, "handle")
    v.require(v["copper"].max() < 0.005, "copper_strip")
    pulses = blocks(touch, v.steps(60))
    opposite = set()
    drifts = []
    for start, stop in pulses:
        if stop <= v.N:
            read = stop - v.steps(30)
            peak = np.mean(v["swing"][read:stop])
            if abs(peak) > 0.7 and v["delta"][read] * peak > 0:
                opposite.add(int(np.sign(peak)))
        drifts.append(math.hypot(np.ptp(v["x"][start:stop]), np.ptp(v["position"][start:stop])))
    v.require(len(opposite) == 2, "two_sides")
    v.require(
        max(drifts, default=0.0) <= 0.20 and np.abs(v["x"][touch]).max(initial=0) <= 0.20, "slip"
    )
    # The pointer and the travelling contact have different units.
    still = (abs(v["feed"]) < 1.5) & (abs(v["speed"]) < 1.5)
    ok = (abs(v["angular"]) <= 0.02) & (abs(v["delta"]) <= 1.0) & touch & still
    good, ms = v.terminal(ok, 300)
    v.require(touch[-1], "open_circuit")
    v.require(abs(v["delta"][-1]) <= 1.0, "position")
    v.require(good, "null")
    return certify(
        v,
        primary=abs(v["delta"][-1]),
        hold_ms=ms,
        samples=len(pulses),
        mark_mm=v["position"][-1],
        null_mm=scene.zero + 500.0,
        swing_deg=v["swing"][-1],
        final_feed_peak_mm_s=abs(v["feed"][-v.steps(300) - 1:]).max(),
        final_needle_peak_deg_s=abs(v["speed"][-v.steps(300) - 1:]).max(),
        percent=100 * v["angular"][-1],
        load_N=v["touch"][-1],
        slip_mm=max(drifts, default=0.0),
    )
