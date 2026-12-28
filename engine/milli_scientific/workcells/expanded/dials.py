"""Vertical service sockets and passive transmission elements for the optical benches."""

from .platform import body, box, cyl, shaft, ratio, PART, EZ, I, rot, gripped, blocks
import numpy as np
import math


def socket(
    w,
    label,
    p,
    *,
    h=20.0,
    radius=22.0,
    color="coal",
    cap="pine",
    width=18.0,
    limit=None,
    drag=0.00125,
    c=0.00035,
    solid=False,
):
    """p is the centre of the square, on the axis 24 mm above the output bearing."""
    p = np.array(p, dtype=float)
    box(
        w,
        label + "/stand",
        p - [0, 0, (p[2] + 26.0 - h) * 0.5],
        [radius * 2.3, radius * 2.3, p[2] - 26.0 - h],
        "ivory",
    )
    cyl(w, label + "/race", p - 21.8 * EZ, radius * 0.7, 8.4, "brushed")
    # The microscope extension consists of three adjoining solids. The fixed
    # race, printed witness and reflected drive inertia are accounted separately.
    stock = {}
    if solid:
        volume_mm3 = math.pi * (radius**2 * 5.0 + 7.0**2 * 1.5) + width**2 * 22.0
        stock["density"] = 0.053 * 1e9 / volume_mm3
        b = body(w, label, p)
    else:
        b = body(w, label, p, mass=0.053, com=(0, 0, -17), dims=(radius * 1.85, radius * 1.85, 31))
    shaft(b, label, EZ, limit, c=c, drag=drag, inertia=1.1e-5)
    cyl(b, label + "/dial", [0, 0, -15.0], radius, 5.0, color, mask=PART, **stock)
    cyl(b, label + "/stem", [0, 0, -11.75], 7.0, 1.5, "steel", mask=PART, **stock)
    box(b, label + "/grip", [0, 0, 0], [width, width, 22.0], cap, mask=PART, mu=1.15, **stock)
    box(b, label + "/worm", [0, -5, 11.06], [1.0, 4.0, 0.12], "paper", mask=0)
    box(w, label + "/zero", p + [0.0, radius * 1.04, -25.9], [1.4, 3.2, 0.24], "ink", mask=0)
    return b


def thread(root, dial, feed, um_per_deg):
    ratio(
        root, dial, feed, math.pi / (180.0 * 1e-6 * um_per_deg), tau=0.0015, imp=".988 .999 .00004"
    )


def coupler(root, driven, drum, scale):
    ratio(root, driven, drum, scale, tau=0.002, imp=".982 .999 .00004")


def controls(v, n, min_ms=65):
    return blocks(gripped(v, n + "/grip"), v.steps(min_ms))


class Turn:
    """Approach a keyed drum, turn under encoder control and leave by the same free space."""

    def __init__(self, s, layout, h=174.0):
        self.s = s
        self.knobs = {k: np.asarray(v) for k, v in layout.items()}
        self.h = h
        self.last = None
        self.theta = dict.fromkeys(self.knobs, 0.0)

    def enter(self, key, read=None, *, gap=27.0, width=18.0, grip=1.2, hand=0):
        s = self.s
        self.key = key
        self.hand = i = hand
        if read is None:
            read = self.theta[key]
        self.a = (read + 45.0) % 90.0 - 45.0
        R = rot("z", self.a)
        self.top = p = self.knobs[key] + [0, 0, self.h - self.knobs[key][2]]
        self.p = u = self.knobs[key] - EZ * 7.2

        def traverse(pos):
            stride = np.linalg.norm(s.targets[i][0] - pos)
            s.move(pos, 0.45 + 0.0041 * stride, R, gap, i=i)

        if self.last and self.last != key and max(p[0], self.knobs[self.last][0]) > 350.0:
            prev = self.knobs[self.last]
            if prev[0] > 350.0:
                traverse(np.array([334.0, prev[1], self.h]))
            if p[0] > 350.0:
                traverse(np.array([334.0, p[1], self.h]))
        traverse(p)
        s.move(u, 0.31 + (p[2] - u[2]) * 0.004, i=i)
        s.settle(0.24, i, "approach/" + key)
        s.pinch(width + 0.43, 0.25, i)
        s.pinch(width - grip, 0.33, i, "close/" + key)
        s.require_grip(width - 0.16, width + 0.16, i)
        self.theta[key] = read

    def turn(self, d, rate=1.0, extra=0.0):
        s = self.s
        i = self.hand
        a = self.a
        s.path((0.39 + 0.026 * abs(d)) / rate + extra, lambda t: (self.p, rot("z", a + d * t)), i)
        s.settle(0.20, i, "trim/" + self.key)
        self.a += d
        self.theta[self.key] += d

    def exit(self):
        s = self.s
        i = self.hand
        s.pinch(28.0, 0.23, i, "open/" + self.key)
        s.move(self.top, 0.38 + 0.0031 * (self.h - self.p[2]), i=i)
        if self.key in ("azimuth", "objective", "field-stop"):
            s.move(self.top, 0.35 + 0.009 * abs(self.a), I, 28.0, i=i)
        self.last = self.key
        self.key = None

    def index(self, key, delta, *, read=None, rate=1.0, **kwargs):
        self.enter(key, read, **kwargs)
        self.turn(delta, rate)
        self.exit()

    def park(self, t=0.5):
        s = self.s
        if self.last and self.knobs[self.last][0] > 350.0:
            s.move([338.0, self.knobs[self.last][1], self.h], 1.05, I, 31.0)
        pos = [275.0, -201.0, 186.0]
        s.move(pos, 0.48 + 0.0035 * np.linalg.norm(s.targets[0][0] - pos), I, 46.0)
        s.wait(t, name="clear")
