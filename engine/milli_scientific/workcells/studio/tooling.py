"""Fasteners, leads, labels and numeric readouts shared by the instruments."""

from math import sin, cos, pi
from .atelier import mat
from .atelier import black, coal, al, steel, rubber, void, paper, ivory, cable, led
from .surfaces import (
    jet,
    matte,
    hard,
    steelblue,
    ivor,
    ivor as resinwhite,
    ceram,
    oxide,
    silver,
    brass,
    bronze,
    gold,
    pine,
    sea,
    peach,
    wine,
    leaf,
    resin,
    optic,
)
from .machining import Plane, face, half, radius, pos, hide, hideone, recolor
import numpy as np


def plate(w, x, y, z, a, b, text, sub=None, surface=matte, ink=paper, riveted=True):
    w.box(x, y, z + 0.108, a, b, 0.214, surface, 0.095)
    if riveted:
        for side in (-1, 1):
            w.disc(x + side * (a * 0.5 - 1.7), y, z + 0.26, 0.69, 0.19, hard, 0.067, n=20)
    margin = 7.5 if riveted else 1.8
    w.label(
        text,
        x,
        y + (b * 0.179 if sub else 0),
        z + 0.236,
        b * (0.486 if sub else 0.688),
        ink,
        True,
        fit=a - margin,
    )
    if sub:
        w.label(sub, x, y - b * 0.218, z + 0.236, b * 0.373, ink, fit=a - margin)


def serial(w, x, y, z, a, b, ref, side=1):
    w.box(x, y, z + 0.058, a, b, 0.114, ivory, 0.046)
    marks = []
    rng = np.random.default_rng(sum(ord(k) for k in ref))
    left = x - a * 0.424
    while left < x + a * 0.416:
        t = rng.choice([0.118, 0.17, 0.262, 0.314, 0.38])
        left += t / 2
        marks.append((left, y - b * 0.085, left, y + b * 0.36, t))
        left += t * 0.5 + rng.uniform(0.118, 0.31)
    w.strokes(marks, z + 0.128, jet)
    w.label(ref, x, y - 0.28 * b, z + 0.137, 0.312 * b, jet, fit=a - 1)


def collar(p, x, y, z, r, m=black):
    p.disc(x, y, z + 1.6, r + 2.6, 3.2, m, 0.46)
    p.disc(x, y, z + 3.36, r + 2.38, 0.6, hard, 0.092)
    p.disc(x, y, z + 4.6, r + 1.8, 2.2, m, 0.25)
    p.torus(x, y, z + 5.74, r + 0.24, 0.24, matte)


def coax(p, x, y, z=0, m=black, scale=1):
    S = scale
    for r, h, H, T, N in [
        (7.6, 1.4, 0.6, rubber, 40),
        (6.6, 2.4, 2.1, hard, 6),
        (4.8, 5.0, 5.2, hard, 40),
        (5.1, 1.4, 7.8, jet, 48),
        (5.95, 4.15, 10, steel, 64),
        (4.25, 2.68, 13, m, 40),
        (3.76, 8.9, 18.3, m, 40),
    ]:
        p.disc(x, y, z + S * H, S * r, S * h, T, 0.19 * S, n=N)
    p.grip(x, y, z + S * 10, 6.24 * S, 3.38 * S, hard, 38, 0.22 * S)
    for i in range(4):
        p.disc(x, y, z + S * (15.1 + 1.82 * i), S * (4.31 - 0.12 * i), 0.82 * S, m, 0.14 * S, n=32)
    p.disc(x, y, z + S * 23.6, 2.85 * S, 2.3 * S, m, 0.5 * S)


def thread(p, x, y, z, r, h, pitch, m=hard, depth=0.24, name="Thread"):
    # Closed helical crest. Nominal OD and pitch are independent of tessellation.
    from .machining import regular

    turns = (h - 0.83 * pitch) / pitch
    if turns <= 0:
        return
    n = round(turns * 32)
    v = []
    f = []
    for i in range(n + 1):
        a = turns * 2 * pi * i / n
        c = cos(a)
        s = sin(a)
        for R, dz in ((r - depth, -0.411), (r, -0.074), (r, 0.074), (r - depth, 0.411)):
            v.append(
                (
                    0.1 * (x + R * c),
                    0.1 * (y + R * s),
                    0.1 * (z + (dz + 0.414 + i * turns / n) * pitch),
                )
            )
        if i:
            for k in range(4):
                j = (k + 1) % 4
                f.append((4 * i - 4 + k, 4 * i + k, 4 * i + j, 4 * i - 4 + j))
    f.extend([(0, 1, 2, 3), (4 * n + 3, 4 * n + 2, 4 * n + 1, 4 * n)])
    ob = regular(name, v, f, m, 0, True)
    return p.attach(ob, name)


def numeric(rig, top, units, sub, band=sea):
    n = "meter/case"
    p = face(rig, n)
    W, H, C = half(rig, n)[[1, 0, 2]]
    a, b = half(rig, "meter/window")[[1, 0]]
    radius(rig, n, 2.92)
    radius(rig, "meter/window", 0.51)
    # Printed surrounds and glass-retaining lips stay well clear of the seven-segment strokes.
    for i in (-1, 1):
        p.box(0, i * (b + 0.72), 0.66, a * 2 + 1.85, 1.48, 1.3, matte, 0.29)
        p.box(i * (a + 0.72), 0, 0.66, 1.48, 2 * b, 1.3, matte, 0.25)
        p.box(i * (W - 2.34), 0, 0.06, 1.74, H * 1.75, 0.52, black, 0.23)
        for y in (-H + 4.7, H - 4.7):
            p.bolt(i * (a - 1.54), y, 0, 1.14, hard, 0.16, "cross")
    p.box(0, (H + b) / 2, 0.04, W * 1.49, (H - b) * 0.69, 0.15, band, 0.065)
    p.label(top, 0, (H + b) / 2, 0.138, min(4.55, 0.537 * (H - b)), paper, True, fit=W * 1.37)
    p.label(sub, -W * 0.22, -(H + b) / 2, 0.14, min(3.33, 0.48 * (H - b)), paper, fit=W * 0.82)
    p.label(
        units, W * 0.51, -(H + b) / 2, 0.14, min(5.12, 0.57 * (H - b)), paper, True, fit=W * 0.38
    )
    # The line between the bumper halves wraps around the case.
    q = Plane(rig, n)
    q.box(0, 0, -2.8, 2 * W + 0.08, 2 * H + 0.08, 1.16, jet, 0.41)
    for x in (-W + 6, W - 6):
        for y in (-H + 6, H - 6):
            q.disc(x, y, -C + 1.1, 3, 2.1, rubber, 0.44)
    ff = face(rig, n, "front")
    for j in range(5):
        ff.box(-4.4 + 2.2 * j, 0.35, 0.06, 1.1, 6.3, 0.14, void, 0.07)
    ff.label("M I L L I", W * 0.56, 0.1, 0.14, 3.03, silver, True, fit=W * 0.56)
