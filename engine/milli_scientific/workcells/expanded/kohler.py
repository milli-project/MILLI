"""S10 Köhler optical alignment. One rotating slotted cam drives eight independent leaves."""

import math
import numpy as np
from .platform import (
    body,
    box,
    cyl,
    ball,
    ring,
    shaft,
    slide,
    PART,
    HANDS,
    FIXED,
    EZ,
    EX,
    EY,
    I,
    rot,
    Apparatus,
    gripped,
    terminal,
    evaluation,
    certify,
    blocks,
)
from .dials import Turn, thread, coupler, controls
from . import scope

KEYS = ("condenser-x", "field-stop", "condenser-y", "condenser-z")
KNOBS = scope.layout(KEYS, order=(2, 1, 0, 4))
BLADE = np.arange(8) * 45.0
TURNS = [rot("z", a) for a in BLADE]
DIRECTIONS = np.array([T[:2, 0] for T in TURNS])
N = 8
R0 = 18.0
EDGE = 7.31
FILL = 6.4
RATIO = 0.57
PIX = 200.0
GAIN = 2.5
SENS = 0.24
C = scope.O + [0.0, 0.0, 58.0]


def plate(w, root, bad):
    box(w, "led/tray", scope.O + [0, 0, 45.0], [64.0, 64.0, 2.0], "anodic")
    cyl(w, "source", scope.O + [0, 0, 47.0], 12.0, 2.0, "ceramic")
    ring(w, "stop/foot", C - [0, 0, 8], 12.0, 33.0, 4.0, "coal", n=18)
    ring(w, "stop/cover", C + [0, 0, 2.6], 13.0, 33.0, 2.0, "anodic", n=24)
    # The outer race never intersects the travelling follower pins.
    cam = body(w, "field-cam", C, mass=0.063, dims=(48.0, 48.0, 4.0))
    shaft(cam, "field/cam", EZ, [-1.6, 17.0], c=0.00015)
    ring(cam, "drive/rim", [0, 0, 0], 25.0, 32.0, 2.4, "brushed", mask=PART, n=24)
    for j, T in enumerate(TURNS):
        axis = T[:, 0]
        slide_center = (j - 3.5) * 0.27 - 3.75
        b = body(w, f"leaf{j}", C + axis * R0, mass=0.0019, dims=(15.0, 11.0, 1.0))
        slide(b, f"leaf{j}", axis, [-4.2, 0.88], c=0.22, k=1.1, rest=0.12)
        k = f"leaf/{j}"
        # Thin overlapping leaves run in individual height levels in the closed cassette.
        box(
            b,
            k + "/foil",
            axis * (EDGE - R0 + 6.25) + EZ * slide_center,
            [12.5, 13.0, 0.18],
            "anodic",
            T,
            mask=PART,
        )
        if j != bad:
            ball(b, k + "/pin", [0, 0, 0], 0.65, "brass", mask=PART, mu=0.07)
            cyl(
                b,
                k + "/post",
                EZ * (slide_center - 0.60) * 0.5,
                0.38,
                -0.6 - slide_center,
                "steel",
                mask=0,
            )
        else:
            # A missing follower leaves an empty bore. Do not constrain this leaf to the cam.
            cyl(b, k + "/empty", EZ * (slide_center + 0.10), 0.48, 0.04, "ink", mask=0)
        V = T @ rot("z", 45.0)
        center = R0 * axis - 2.20 * V[:, 0]
        for side in (-1, 1):
            box(
                cam,
                k + f"/rail{side}",
                center + side * 1.265 * V[:, 1],
                [10.2, 1.2, 2.3],
                "steel",
                V,
                mu=0.06,
            )
        box(cam, k + "/tail", center + 8.48 * V[:, 0], [6.77, 3.72, 2.3], "brushed", V)
    coupler(root, "field/cam", "field-stop", RATIO)


def condenser(w, root):
    b = body(w, "condenser", scope.O + [0, 0, 73.0], mass=0.077, dims=(36.0, 32.0, 19.0))
    for axis, direction in zip("xyz", (EX, EY, EZ)):
        slide(b, "cond/" + axis, direction, [-0.24, 0.24], c=2.0)
        thread(root, "condenser-" + axis, "cond/" + axis, GAIN)
    cyl(b, "condenser/cell", [0, 0, -4.0], 22.0, 10.0, "coal", mask=PART)
    cyl(b, "condenser/mount", [0, 0, 3.0], 24.0, 4.0, "steel", mask=PART)
    cyl(b, "condenser/top", [0, 0, 6.5], 16.0, 3.0, "ink", mask=PART)
    cyl(b, "condenser/lens", [0, 0, 8.5], 12.0, 1.0, "optic", mask=PART)
    box(b, "condenser/fork", [48.0, 0.0, 0.0], [48.0, 22.0, 6.0], "anodic", mask=PART)
    box(b, "cond/slider", [76.0, 0.0, 1.0], [8.0, 22.0, 21.0], "brushed", mask=PART)
    for j in (-1, 1):
        box(w, "cond/gib" + str(j), [541.0, j * 15.0, 67.0], [36.0, 7.0, 41.0], "satin")
    box(w, "cond/column", [546.0, 0, 66.0], [26.0, 23.0, 41.0], "ivory")


def edge_width(z):
    return math.hypot(1.75, 0.218 * z)


class Instrument(Apparatus):
    key = "S10"
    ports = ("illuminator",)
    handles = tuple(k + "/grip" for k in KEYS)
    fields = dict(
        u="px",
        v="px",
        distance="px",
        z="um",
        index_deg="deg",
        size="1",
        spread="px",
        aperture="deg",
        min_ray="1",
        max_ray="1",
        miss="mm",
        slot_end="mm",
        clearance="mm",
        **{f"edge{j}": "mm" for j in range(N)},
    )

    def __init__(self, seed=0, *, off=None, focus=None, broken=-1):
        rng = np.random.default_rng(seed)
        self.off = np.array(
            ([-11.6, 8.7] if not seed else rng.choice([-1, 1], 2) * rng.uniform(7.0, 14.5, 2))
            if off is None
            else off
        )
        self.focus = (61.0 if not seed else rng.uniform(46.0, 76.0)) if focus is None else focus
        self.broken = int(broken)
        self.monitor_pairs = {
            f"wall{j}": (f"leaf/{j}/pin", tuple(f"leaf/{j}/rail{k}" for k in (-1, 1)))
            for j in range(N)
            if j != self.broken
        }
        self.configure(
            seed,
            dict(knobs=KNOBS, field=PIX, pitch=GAIN, ratio=RATIO, sensitivity=SENS),
            center_px=self.off.tolist(),
            distance_um=self.focus,
            missing=self.broken,
        )

    def build(self, w, root):
        scope.frame(w, KNOBS, substage=False)
        scope.fixed(w)
        scope.stage(w, xy=False)
        plate(w, root, self.broken)
        condenser(w, root)

    def measure(self, m, d, obs):
        x = self.mm(d, "cond/x") * 1000.0 * SENS + self.off[0]
        y = self.mm(d, "cond/y") * 1000.0 * SENS + self.off[1]
        z = self.mm(d, "cond/z") * 1000.0 - self.focus
        a = self.q(d, "field/cam")
        c = math.cos(a)
        h = math.sin(a)
        miss = end = 0.0
        small = lo = 100.0
        large = hi = 0.0
        edges = {}
        for j, (u, v) in enumerate(DIRECTIONS):
            q = self.mm(d, f"leaf{j}")
            r = R0 + q
            miss = max(miss, abs((r * (c + h) - R0) * 0.70710678))
            end = max(end, abs((r * (c - h) - R0) * 0.70710678 + 2.20))
            edge = EDGE + q
            edges[f"edge{j}"] = edge
            coverage = edge / FILL + (u * x + v * y) * 2.0 / PIX
            small = min(small, coverage)
            large = max(large, coverage)
            lo = min(lo, edge)
            hi = max(hi, edge)
        return dict(
            u=x,
            v=y,
            distance=math.hypot(x, y),
            z=z,
            index_deg=self.deg(d, "field-stop"),
            size=lo / FILL,
            spread=edge_width(z),
            aperture=math.degrees(a),
            min_ray=small,
            max_ray=large,
            miss=miss,
            slot_end=end,
            clearance=88.0 - self.xyz(d, "condenser/lens")[2] - 0.5,
            **edges,
        )

    def expose(self, m, d, cam):
        r = self.measure(m, d, {})
        x, y = scope.xy()
        x -= r["u"]
        y -= r["v"]
        edge = np.full((240, 240), -1e5)
        for j, (u, v) in enumerate(DIRECTIONS):
            edge = np.maximum(edge, u * x + v * y - r[f"edge{j}"] * 0.5 * PIX / FILL)
        # Logistic line spread. Width is the calibrated 10–90% transition.
        a = 17.0 + 204.0 / (1.0 + np.exp(np.clip(4.394449 * edge / r["spread"], -55.0, 55.0)))
        return np.uint8(np.rint(a)), dict(name=cam, field_px=PIX)


def location(line):
    def cut(v):
        idx = np.flatnonzero(line >= v)
        i = int(idx[0])
        if i == 0:
            raise ValueError("field stop outside camera")
        return i - 1 + (v - line[i - 1]) / (line[i] - line[i - 1])

    return cut(119.0), cut(200.6) - cut(37.4)


def observe(s):
    a, lens = s.photo("illuminator", "stop")
    sides = []
    for plane in (a, a.T):
        row = plane[117:123].mean(axis=0)
        p, w = location(row)
        q, h = location(row[::-1])
        sides.append(((p - q) * 0.5, (239.0 - p - q) / lens["field_px"], (w + h) * 0.5))
    x = np.mean(sides, axis=0)
    center = np.array([sides[0][0], -sides[1][0]])
    s.note("edge", pixel=center.tolist(), width=x[2], fill=x[1])
    return center, x[1], x[2]


def from_size(size):
    c = R0 / (R0 + FILL * size - EDGE)
    return 45.0 - math.degrees(math.acos(c * math.sqrt(0.5)))


def drive(s, g, *, target=1.035, open_only=False, finish=True, bias=0.0, step=0.67):
    wheel = Turn(s, g.knobs)
    s.photo("head", "assembly")
    if not open_only:
        wheel.index("field-stop", from_size(step) / g.ratio)
        xy, ratio, width = observe(s)
        delta = math.sqrt(max(width**2 - 1.75**2, 0.0)) / 0.218 / g.pitch
        wheel.index("condenser-z", delta)
        xy, ratio, width = observe(s)
        for i, k in enumerate(("condenser-x", "condenser-y")):
            wheel.index(k, (-xy[i] + (bias if i == 0 else 0.0)) / (g.pitch * g.sensitivity))
            xy, ratio, width = observe(s)
        if finish:
            wheel.enter("field-stop")
            wheel.turn((from_size(target) - from_size(ratio)) / g.ratio)
            xy, ratio, width = observe(s)
            if abs(ratio - target) > 0.0025:
                wheel.turn((from_size(target) - from_size(ratio)) / g.ratio)
                observe(s)
            wheel.exit()
    else:
        wheel.index("field-stop", from_size(target) / g.ratio)
    wheel.park()
    s.photo("illuminator", "final")


def score(trace, scene):
    v = evaluation(trace, scene)
    hits = controls(v, "field-stop")
    v.require(v["clearance"].min() > 0.30, "crash")
    v.require(v["miss"].max() < 0.085 and v["slot_end"].max() < 4.46, "escaped")
    for j in range(N):
        if scene.broken == j or np.ptp(v[f"edge{j}"]) < 1.55 or not (v[f"wall{j}"] > 0.0002).any():
            v.require(False, "uncoupled")
            break
    centered = (v["distance"] <= 0.01 * PIX) & (v["spread"] <= 0.02 * PIX)
    narrow = (v["max_ray"] < 0.91) & centered
    interval = blocks(narrow & (v["pads"] == 0), v.steps(200))
    v.require(len(hits) >= 2 and interval and interval[0][0] < hits[-1][0], "no_closed_view")
    grips = [controls(v, k) for k in ("condenser-z", "condenser-x", "condenser-y")]
    if all(grips) and hits:
        v.require(hits[0][0] < grips[0][0][0] < min(grips[1][0][0], grips[2][0][0]), "sequence")
    else:
        v.require(False, "sequence")
    width = (v["size"] >= 1.02) & (v["size"] <= 1.05)
    v.require(width[-1], "diameter")
    v.require(v["min_ray"][-1] >= 1.0, "clipped")
    ms = terminal(v, centered & width & (v["min_ray"] >= 1.0) & (v["miss"] < 0.05), 400)
    return certify(
        v,
        primary=v["distance"][-1] * 100.0 / PIX,
        hold_ms=ms,
        field_percent=v["size"][-1] * 100.0,
        sharp_percent=v["spread"][-1] * 100.0 / PIX,
        minimum_ray=v["min_ray"][-1],
        slot_mm=v["miss"].max(),
        clearance=v["clearance"].min(),
        closed_ms=max([0.0] + [(b - a) * v.ms for a, b in interval]),
    )
