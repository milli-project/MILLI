"""S06 conjugate focus by image modulation. Physical shoe and camera-referred test card."""

import math
import cv2
import numpy as np
from .platform import (
    Apparatus,
    box,
    cyl,
    ring,
    body,
    slide,
    shaft,
    I,
    PART,
    EX,
    EY,
    EZ,
    X,
    Y,
    gripped,
    certify,
    terminal,
    evaluation,
)
from ..grading import blocks
from ..core import rot

F = 100.0
SPAN = 500.0
HEIGHT = 85.0
ORIGIN = 411.0
OFF = 64.0
MID = math.sqrt((SPAN / 2) ** 2 - F * SPAN)
GRIP = 58.0


def plane(y, tilt, dh, f):
    """Effective conjugate and image position in the screen frame."""
    u = y + SPAN * 0.5
    v = SPAN - u
    img = f * u / (u - f)
    return u, v, img, img - v, abs(dh * (1.0 + img / u) + v * math.tan(tilt)), img / u


def project_card(x, blur, magnification, offset, energy):
    yy, xx = np.mgrid[:240, :240].astype(np.float32)
    # 48 mm square digital crop. The ruling is inverted by the lens.
    u = (119.5 - xx) * 0.2 / magnification
    v = (yy - 119.5 - offset * 5) * 0.2 / magnification
    scale = 0.80 if magnification < 1 else 0.14
    bars = (np.cos(2 * np.pi * scale * u) > 0).astype(np.float32)
    inside = (np.abs(v) < (17 if magnification < 1 else 3.1)) & (
        np.abs(u) < (33 if magnification < 1 else 5.9)
    )
    target = np.where(inside, 34.0 + 195.0 * bars, 153.0)
    # Asymmetric notch and arrow reveal inversion, lens scale and the requested branch.
    w = 1.0 if magnification < 1 else 0.185
    arrow = ((u > -5 * w) & (u < 5 * w) & (v > 22 * w) & (v < 42 * w)) | (
        (v > 35 * w) & (v < 51 * w) & (abs(u) < (51 * w - v) * 0.84)
    )
    target[arrow] = 25.0
    target[(abs(v + 29 * w) < 2 * w) & (u > -33 * w) & (u < -6 * w)] = 242.0
    sigma = math.hypot(0.53, blur / 0.2 * 0.30)
    return (
        np.clip(
            cv2.GaussianBlur(np.asarray(target, np.float32), (0, 0), min(35.0, sigma)) * energy,
            0,
            255,
        )
        .round()
        .astype("uint8")
    )


def modulation(im):
    a = im[101:139, 73:167].astype(np.float32)
    if a.mean() < 65:
        return 0.0
    return float(a.std() / a.mean())


class Instrument(Apparatus):
    key = "S06"
    ports = ("screen",)
    handles = ("carriage/grip",)
    monitor_pairs = {"left": ("rail/l", "foot/l"), "right": ("rail/r", "foot/r")}
    fields = {
        "scale": "mm",
        "defocus": "mm",
        "decenter": "mm",
        "mag": "1",
        "light": "1",
        "blur": "mm",
        "tilt": "deg",
        "velocity": "mm/s",
        "intercept": "mm",
        "beam": "bit",
    }

    def __init__(self, seed=0, *, branch=None, start=None, shift=0.0, flux=1.0):
        rng = np.random.default_rng(seed)
        self.sign = -1 if (seed % 2 if branch is None else branch == "large") else 1
        self.start = (
            self.sign * round(MID) - (3.0 if self.sign < 0 else 7.0)
            if start is None
            else float(start)
        )
        self.f = F + (float(rng.uniform(-0.24, 0.24)) if seed else 0.0)
        self.shift = float(shift)
        self.flux = float(flux)
        self.configure(
            seed,
            dict(side=self.sign, start=self.start, scale_mm=0.05, object_mm=500.0, focal_mm=100.0),
            effective_focus=self.f,
            shim_mm=shift,
            flux=flux,
        )

    def build(self, w, root):
        for j in (-1, 1):
            box(w, "pedestal-" + str(j), [ORIGIN, j * 508, 3], [88, 124, 6], "rubber")
        box(w, "extrusion", [ORIGIN, 0, 10], [49, 1200, 8], "aluminum")
        for x, u in [(-15, "l"), (15, "r")]:
            box(
                w,
                "rail/" + u,
                [ORIGIN + x, 0, 16],
                [8, 1200, 4],
                "satin",
                mu=0.035,
                solref=".008 1.1",
                solimp=".955 .98 .0001",
            )
        for sign in (-1, 1):
            side = "lamp" if sign < 0 else "screen"
            b = body(w, side, [ORIGIN, sign * 250.0, 0])
            box(b, side + "/foot", [0, 0, 22], [63, 54, 8], "coal")
            cyl(b, side + "/stem", [0, 0, 40], 6, 28)
            if sign < 0:
                box(b, "lamp/case", [0, -27, HEIGHT], [70, 54, 62], "ivory")
                box(b, "lamp/negative", [0, 0.15, HEIGHT], [60, 0.3, 56], "anodic")
            else:
                box(b, "screen/casting", [0, 5, HEIGHT], [108, 9, 84], "coal")
                box(b, "screen/paper", [0, 0.25, HEIGHT], [102, 0.5, 78], "paper")
        b = body(
            w,
            "saddle",
            [ORIGIN, self.start, 0.025],
            mass=0.234,
            dims=(78, 35, 97),
            com=(-6.0, 0.0, 39.0),
        )
        slide(b, "travel", EY, [-38.0, 38.0], drag=0.38, c=0.15)
        slide(b, "bearing", EZ, [-0.4, 0.45], c=14.0, k=5800.0, rest=-1.55)
        shaft(b, "pitch", EX, [-0.55, 0.55], p=[0, 0, 18], c=0.008)
        for x, u in [(-15, "l"), (15, "r")]:
            box(
                b,
                "foot/" + u,
                [x, 0, 19.5],
                [6, 32, 3],
                "brass",
                mask=PART,
                mu=0.035,
                solref=".008 1.1",
                solimp=".955 .98 .0001",
            )
        # Leaf clips wrap under the extrusion. Their resultant is the bearing preload.
        for sign in (-1, 1):
            box(
                b,
                "skirt" + str(sign),
                [27.0 * sign, 0, 15.15],
                [3.0, 29.0, 18.5],
                "coal",
                mask=PART,
            )
            box(
                b,
                "keeper" + str(sign),
                [22.7 * sign, 0, 5.1],
                [11.6, 29.0, 1.5],
                "satin",
                mask=PART,
            )
        box(b, "yoke", [0, 0, 24], [53, 35, 6], "anodic", mask=PART)
        box(b, "shuttle", [-43, 0, 27], [40, 19, 6], "pine", mask=PART)
        cyl(b, "stalk", [-OFF, 0, 35.0], 6, 17, "satin", mask=PART)
        box(b, "carriage/grip", [-OFF, 0, 63], [20, 17, 39], "pine", mask=PART, mu=1.15)
        cyl(b, "lens/shank", [0, 0, 41], 7, 28, "satin", mask=PART)
        ring(b, "bezel", [0, 0, HEIGHT + self.shift], 25.0, 30.0, 9, "anodic", Y, n=32, mask=PART)
        cyl(b, "lens", [0, 0, HEIGHT + self.shift], 25.0, 4.3, "optic", Y, mask=PART)

    def measure(self, m, d, obs):
        z = self.xyz(d, "lens")
        theta = self.q(d, "pitch")
        u, v, img, delta, centre, mag = plane(z[1], theta, z[2] - HEIGHT, self.f)
        diameter = 46.0 * abs(delta) / img
        # Distinct sensor validity gate. Fingers passing through the beam cannot simulate sharp focus.
        touch = False
        for pad in self.pad_gids:
            x, y, h = d.geom_xpos[pad] * 1000
            if (
                -250 < y < 250
                and (x - ORIGIN) ** 2 + (h - HEIGHT) ** 2 < (20.0 + self.extents[pad]) ** 2
            ):
                touch = True
                break
        return dict(
            scale=z[1],
            defocus=delta,
            decenter=centre,
            mag=mag,
            light=self.flux * max(0.0, 1.0 - (centre / 32.0) ** 2) * int(not touch),
            blur=diameter,
            tilt=self.deg(d, "pitch"),
            velocity=d.qvel[self.dof["travel"]] * 1000.0,
            intercept=img,
            beam=int(not touch),
        )

    def ready(self, m, d):
        self.pad_gids = np.flatnonzero((self.pads != 0) & (m.geom_group == 3))
        self.extents = m.geom_rbound * 1000
        self.baseline = modulation(
            project_card(0, 0, (SPAN / 2 - self.sign * MID) / (SPAN / 2 + self.sign * MID), 0, 1.0)
        )

    def indicate(self, m, d):
        return dict(ruler_mm=round(self.xyz(d, "lens")[1] * 20.0) / 20.0)

    def expose(self, m, d, cam):
        q = self.measure(m, d, None)
        im = project_card(q["scale"], q["blur"], q["mag"], q["decenter"], q["light"])
        return im, dict(name=cam, pitch_mm=0.2, diameter_mm=46.0)


def drive(s, g, *, offset=0.0, no_reverse=False):
    start = s.obs["display"]["ruler_mm"]
    x = ORIGIN - OFF
    s.move([x, start, 128], 0.94, I, 27.0)
    s.move([x, start, GRIP], 0.55)
    s.settle(0.2, name="scale")
    s.pinch(17.42, 0.27)
    s.pinch(15.5, 0.42, name="grasp")
    s.require_grip(16.6, 17.25)
    guess = math.sqrt((g.object_mm / 2.0) ** 2 - g.focal_mm * g.object_mm) * g.side
    observations = []

    def meter():
        image, _ = s.photo("screen", "pattern")
        c = modulation(image)
        y = s.obs["display"]["ruler_mm"]
        s.note("contrast", value=c, ruler_mm=y)
        observations.append((c, y))
        return c

    def align(y):
        error = y - s.obs["display"]["ruler_mm"]
        t = s.targets[0][0].copy()
        t[1] += error
        s.move(t, min(0.82, 0.19 + 0.075 * abs(error)))
        s.settle(0.16)

    meter()
    # Sweep through the nominal conjugate. Use only contrast and the 0.05 mm ruler for correction.
    pitch = 0.54 if g.side < 0 else 0.88
    for d in (-2, -1, 0, 1, 2):
        align(guess + d * pitch)
        meter()
    c0, y0 = max(observations)
    if not no_reverse:
        for step in (pitch * 0.47, pitch * 0.19):
            c0, y0 = max(observations)
            for y in (y0 - step, y0 + step):
                align(y)
                meter()
        c0, y0 = max(observations)
        align(y0 + offset)
    s.note("focused")
    s.pinch(30.0, 0.20)
    s.move([x, y0, 135.0], 0.61)
    s.move([280.0, -164.0, 176.0], 1.25, I, 48.0)
    s.wait(0.5, name="clear")
    meter()


def score(trace, scene):
    v = evaluation(trace, scene)
    held = gripped(v, "carriage/grip")
    v.require(held.sum() >= v.steps(300), "no_grip")
    v.require((v["left"] > 0.04).all() and (v["right"] > 0.04).all(), "lost_shoe")
    pos = v["scale"]
    active = np.flatnonzero(held)
    if len(active):
        a = pos[active]
        v.require(a.max() - a.min() > 2.0 and a.max() - pos[-1] > 0.1, "no_peak_return")
    desired = (pos * scene.sign > 0) & (np.sign(1.0 - v["mag"]) == scene.sign)
    physical = (
        desired
        & (abs(v["defocus"]) <= 1.0)
        & (v["decenter"] <= 1.0)
        & (v["light"] >= 0.70)
        & (abs(v["velocity"]) < 0.15)
    )
    # Check focus analytically at physics cadence. Reconstruct the entire terminal image series at
    # actual exposure times and its worst optical endpoint to independently check the image threshold.
    trailing = np.arange(max(0, v.N - v.steps(400)), v.N + 1)
    sample = np.unique(np.r_[trailing[::40], trailing[np.argmax(v["blur"][trailing])], v.N])
    ratios = [
        modulation(project_card(pos[i], v["blur"][i], v["mag"][i], v["decenter"][i], v["light"][i]))
        / scene.baseline
        for i in sample
    ]
    v.require(min(ratios) >= 0.9, "ruling_contrast")
    ms = terminal(v, physical, 400)
    return certify(
        v,
        hold_ms=ms,
        contrast=min(ratios),
        position_mm=pos[-1],
        decenter_mm=v["decenter"][-1],
        magnification=v["mag"][-1],
        light=v["light"][-1],
        primary=abs(v["defocus"][-1]),
    )
