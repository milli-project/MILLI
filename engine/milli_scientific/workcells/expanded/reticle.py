"""S08 two-point stage micrometer calibration with a separate ocular reticle."""

import math
import numpy as np
from .platform import (
    body,
    box,
    slide,
    shaft,
    PART,
    EX,
    EY,
    EZ,
    Apparatus,
    terminal,
    evaluation,
    certify,
)
from .dials import Turn, thread, coupler, controls
from . import scope

KEYS = ("longitudinal", "eyering", "lateral")
KNOBS = scope.layout(KEYS)
SCALE = 2.0
SPAN = 500.0
PITCH = 1.0
GAIN = 0.2
N = 50


def anchors(x, y, a):
    rad = math.radians(a)
    dx = 250.0 * (math.cos(rad) - 1.0)
    dy = 250.0 * math.sin(rad)
    return (x + dx, y + dy, x - dx, y - dy)


class Instrument(Apparatus):
    key = "S08"
    ports = ("plate", "ocular", "coincidence")
    handles = tuple(k + "/grip" for k in KEYS)
    fields = dict(
        x_um="um",
        y_um="um",
        theta="deg",
        zero="um",
        far="um",
        lost_x="um",
        lost_y="um",
        pitch="um/div",
        vertical="mm",
        long_deg="deg",
        cross_deg="deg",
        ring_deg="deg",
    )

    def __init__(self, seed=0, *, off=None, angle=None, pitch=10.0):
        rng = np.random.default_rng(seed)
        self.origin = np.array(
            ([-21.4, 14.1] if seed == 0 else rng.choice([-1, 1], 2) * rng.uniform(12, 24, 2))
            if off is None
            else off
        )
        self.angle = (
            (3.7 if seed == 0 else float(rng.choice([-1, 1]) * rng.uniform(1.5, 4.6)))
            if angle is None
            else angle
        )
        if not math.isfinite(pitch) or pitch <= 0:
            raise ValueError("positive ocular pitch required")
        self.pitch = pitch
        self.configure(
            seed,
            dict(knobs=KNOBS, pitch=PITCH, gain=GAIN, span_um=SPAN, pixels_um=SCALE, divisions=N),
            marks=self.origin.tolist(),
            error_deg=self.angle,
            pitch=pitch,
        )

    def build(self, w, root):
        scope.frame(w, KNOBS)
        scope.fixed(w)
        carriage = body(
            w, "carriage", scope.ORIGIN, mass=0.120, com=(0, 0, 86.0), dims=(108, 14, 10)
        )
        slide(carriage, "screw/x", EX, [-0.15, 0.15], c=1.0)
        slide(carriage, "screw/y", EY, [-0.15, 0.15], c=1.0)
        for sign in (-1, 1):
            box(
                carriage,
                "guide/" + str(sign),
                [0, sign * 58.0, 84.5],
                [130.0, 8.0, 7.0],
                "satin",
                mask=PART,
            )
            box(
                carriage,
                "nut/" + str(sign),
                [sign * 51.0, 0.0, 84.5],
                [9.0, 100.0, 7.0],
                "brass",
                mask=PART,
            )
        stage = body(carriage, "stage", mass=0.080, dims=(102, 128, 14), com=(0, 0, 94))
        # Preloaded split nuts run against the positive flanks. Each can lose 1.6 um on reversal.
        slide(stage, "lost/x", EX, [-0.0008, 0.0008], k=5000, rest=0.017, c=28.0)
        slide(stage, "lost/y", EY, [-0.0008, 0.0008], k=5000, rest=0.017, c=28.0)
        scope.slide_plate(stage, xy=False)
        eye = body(
            w, "eyepiece", scope.ORIGIN + [3.0, 0.0, 273.0], mass=0.029, dims=(42.0, 42.0, 14.0)
        )
        shaft(eye, "reticle", EZ, [-12.0, 12.0], c=0.00032)
        slide(eye, "reticle/z", EZ, [-0.004, 0.004], c=18.0, k=3000.0)
        # External graduated locking sleeve clears fixed camera tube and is axially captured.
        from .platform import ring

        ring(eye, "reticle/cell", [0, 0, 0], 18.1, 22.0, 16.0, "steel", n=30, mask=PART)
        box(eye, "reticle/datum", [-22.0, 0, 0], [0.8, 1.0, 14.0], "red", mask=0)
        thread(root, "longitudinal", "screw/x", PITCH)
        thread(root, "lateral", "screw/y", PITCH)
        coupler(root, "reticle", "eyering", GAIN)

    def measure(self, m, d, obs):
        lx = self.mm(d, "lost/x") * 1000.0
        ly = self.mm(d, "lost/y") * 1000.0
        x = self.origin[0] + self.mm(d, "screw/x") * 1000.0 + lx
        y = self.origin[1] + self.mm(d, "screw/y") * 1000.0 + ly
        a = self.deg(d, "reticle") + self.angle
        c = math.cos(math.radians(a)) * N * self.pitch * 0.5
        h = math.sin(math.radians(a)) * N * self.pitch * 0.5
        return dict(
            x_um=x,
            y_um=y,
            theta=a,
            zero=math.hypot(x + c - 250.0, y + h),
            far=math.hypot(x - c + 250.0, y - h),
            pitch=math.hypot(2.0 * c, 2.0 * h) / N,
            lost_x=lx,
            lost_y=ly,
            vertical=self.mm(d, "reticle/z"),
            long_deg=self.deg(d, "longitudinal"),
            cross_deg=self.deg(d, "lateral"),
            ring_deg=self.deg(d, "eyering"),
        )

    def expose(self, m, d, cam):
        return self.render_windows(self.measure(m, d, {}), cam)

    def render_windows(self, data, cam):
        a = math.radians(data["theta"])
        c = math.cos(a)
        h = math.sin(a)
        x, y = scope.xy((120, 240))
        im = np.empty((240, 240))
        for j, u in enumerate([-250.0, 250.0]):
            z = x / SCALE + u
            v = y / SCALE
            plate = (z - data["x_um"], v - data["y_um"])
            eye = (c * z + h * v, c * v - h * z)
            out = np.full_like(x, 222.0)
            for side, pts, level, step in (
                ("plate", plate, 92.0, 10.0),
                ("ocular", eye, 45.0, self.pitch),
            ):
                if cam not in ("coincidence", side):
                    continue
                px, py = pts
                n = np.rint(px / step)
                tick = px - step * n
                tall = abs(n) == 25.0
                rule = abs(py) <= np.where(tall, 21.0, np.where(n % 5 == 0, 15.0, 8.0))
                q = 1.0 - np.maximum(
                    0.63 * np.exp(-(tick**2) / 0.45) * rule, 0.38 * np.exp(-(py**2) / 0.32)
                )
                dx = px - (u / 10.0) * step
                anchor = np.exp(-(dx * dx + py * py) / 2.35)
                out = np.minimum(out, level + (222 - level) * q - 80.0 * anchor)
            im[j * 120 : j * 120 + 120] = out
        im[119:121] = 24.0
        return np.uint8(np.clip(np.rint(im), 0, 255)), dict(
            name=cam, pixels_um=SCALE, windows_um=[-250, 250]
        )


def observe(s, g):
    result = []
    for cam, limit in (("plate", 120.0), ("ocular", 99.0)):
        a, _ = s.photo(cam, "alignment")
        spots = []
        for j in range(2):
            tile = a[120 * j : 120 * (j + 1)].astype(float)
            tile[0] = tile[-1] = 255.0
            spots.append(scope.sample_centroid(np.maximum(limit - tile, 0.0)) / g.pixels_um)
        result.append(np.array(spots))
    d = result[0] - result[1]
    a = math.degrees(
        math.atan2(result[1][1, 1] - result[1][0, 1], g.span_um + result[1][1, 0] - result[1][0, 0])
    )
    s.photo("coincidence", "both")
    s.note("read", left=d[0].tolist(), right=d[1].tolist(), theta=a)
    return d.mean(axis=0), a


def drive(s, g, *, fudge=0.0, skew=0.0, correct=True):
    wheel = Turn(s, g.knobs)
    s.photo("head", "finder")
    d, a = observe(s, g)
    wheel.index("eyering", (-a + skew) / g.gain)
    d, a = observe(s, g)
    for j, key in enumerate(("longitudinal", "lateral")):
        wheel.enter(key)
        wheel.turn((-d[j] + (fudge if not j else 0.0)) / g.pitch)
        d, a = observe(s, g)
        if correct and abs(d[j]) > 0.5 and not fudge:
            wheel.turn(-d[j] / g.pitch)
            d, a = observe(s, g)
        wheel.exit()
    wheel.park()
    observe(s, g)


def optical_pitch(scene, theta):
    # Reconstruct the calibrated ocular image at the measured final angle.
    # Decode both fiducials from pixels, independent of the pitch trace.
    image, lens = scene.render_windows(dict(theta=theta, x_um=0, y_um=0), "ocular")
    markers = []
    for index, center in enumerate(lens["windows_um"]):
        tile = image[120 * index:120 * (index + 1)].astype(float)
        tile[0] = tile[-1] = 255.0
        spot = scope.sample_centroid(np.maximum(99.0 - tile, 0.0))
        markers.append(spot / lens["pixels_um"] + [center, 0.0])
    return float(np.linalg.norm(markers[1] - markers[0]) / N)


def score(trace, scene):
    v = evaluation(trace, scene)
    hits = [controls(v, k) for k in KEYS]
    v.require(all(hits), "missed_knob")
    if all(hits):
        v.require(hits[1][0][0] < min(hits[j][0][0] for j in (0, 2)), "order")
    v.require(abs(v["vertical"]).max() <= 0.012, "axial_guard")
    v.require(abs(v["theta"][-1]) <= 0.2, "angle")
    v.require(max(v["zero"][-1], v["far"][-1]) <= 3.0, "anchor")
    valid = (
        (abs(v["theta"]) <= 0.2)
        & (v["zero"] <= 3.0)
        & (v["far"] <= 3.0)
        & (abs(v["pitch"] - 10.0) <= 0.12)
    )
    try:
        observed = optical_pitch(scene, v["theta"][-1])
    except ValueError:
        observed = None
    v.require(
        observed is not None
        and abs(observed - 10.0) <= 0.12
        and abs(observed - v["pitch"][-1]) <= 0.01,
        "optical_scale",
    )
    ms = terminal(v, valid, 400)
    return certify(
        v,
        primary=max(v["zero"][-1], v["far"][-1]),
        zero_um=v["zero"][-1],
        far_um=v["far"][-1],
        hold_ms=ms,
        angle_deg=v["theta"][-1],
        um_per_div=SPAN * math.cos(math.radians(v["theta"][-1])) / N,
        independent_pitch=observed,
        nominal_pitch=v["pitch"][-1],
        play_um=max(np.ptp(v["lost_x"]), np.ptp(v["lost_y"])),
    )
