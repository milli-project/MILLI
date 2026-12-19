"""Polarization and conjugate-image benches."""

from math import pi, cos, sin, atan2, sqrt, radians
import numpy as np
from .atelier import al, black, amber, steel, void, paper, rubber, coal, cable, led, mat, ivory
from .equipment import silver as mirror
from .surfaces import (
    jet,
    matte,
    hard,
    steelblue,
    ivor,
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
    film,
    slide,
    azure,
    acryl,
    nickel,
    crystal,
)
from .machining import Plane, face, half, radius, pos, hide, hideone, recolor
from .tooling import plate, serial, collar, coax, thread, numeric

from .projection import signal
from .machining import regular
from .edition import show


def belt(p, c, d, r0, r1, z, depth=1.37, width=0.63):
    # Common external tangents. The groove bottoms touch the line of pitch.
    D = np.array(d) - c
    L = np.linalg.norm(D)
    e = np.arctan2(D[1], D[0])
    a = np.arccos((r0 - r1) / L)
    path = []
    for centre, r, start, stop in ((c, r0, e + a, e + 2 * pi - a), (d, r1, e - a, e + a)):
        for q in np.linspace(start, stop, 68):
            path.append((np.array(centre), r, np.array([cos(q), sin(q)])))
    verts = []
    faces = []
    for i, (centre, r, N) in enumerate(path):
        for delta, h in ((0, 0), (width, 0), (width, depth), (0, depth)):
            u, v = centre + (r + delta) * N
            verts.append((u * 0.1, v * 0.1, (z + h) * 0.1))
        j = (i + 1) % len(path)
        for k in range(4):
            l = (k + 1) % 4
            faces.append((4 * i + k, 4 * j + k, 4 * j + l, 4 * i + l))
    p.attach(regular("Timing belt", verts, faces, rubber, 0.075, True), "Endless belt")


def analyzer(r):
    numeric(r, "PHOTODETECTOR", "V", "Si    /    650 nm")
    p = face(r, "polarimeter/bench")
    radius(r, "polarimeter/bench", 1.35)
    p.bolts(17.0, 177.24, 2.54, m=hard, raised=0.58)
    for k in range(4):
        n = f"foot{k}"
        q = face(r, n)
        radius(r, n, 0.93)
        collar(q, 0, 0, 0, 8)
        q.bolts(17.21, 10.1, 1.91)
        f = face(r, n, "right")
        f.label(
            ["01  /  650 nm", "02  /  P", "03  /  A", "04  /  Si"][k],
            0,
            0,
            0.098,
            3.34,
            paper,
            True,
            fit=27.0,
        )
    q = face(r, "polarimeter/bench", "right")
    q.box(0, -0.04, 0.21, 364.4, 2.1, 0.52, steelblue, 0.21)
    q.ruler(
        -175, 175, 1.61, 0.035, step=1, major=10, mid=5, h=(1.0, 1.45, 2.34), m=silver, width=0.111
    )
    q = face(r, "polarimeter/bench", "left")
    plate(q, -74.0, 0, 0, 86, 7.48, "POLARIZATION   /   M 04", surface=silver, ink=jet)
    # 650 nm emitter, focus barrel, connector, collimator stop and warning stripe.
    p = Plane(r, "optic0", "rear")
    p.disc(0, 0, 0, 14.35, 54.1, black, 0.92)
    p.grip(0, 0, 21, 14.83, 9.8, matte, 84, 0.35)
    for w in (-25, -22.73, -20.46, -18.18, -15.9):
        p.disc(0, 0, w, 15.43, 1.01, matte, 0.22)
    for w in (13.77, 15.03, -13.85):
        p.disc(0, 0, w, 14.51, 0.69, steelblue, 0.18)
    p.disc(0, 0, 11.87, 14.49, 1.57, wine, 0.15)
    q = face(r, "port0", "rear")
    q.sleeve(0, 0, 0.52, 4.86, 9.48, 1.58, black, 0.16)
    q.sleeve(0, 0, 1.37, 2.87, 6.69, 0.38, hard, 0.066)
    hot = mat("650 nm / emission", "FF3832", 0.01, 0.26, 0, 3.1)
    on = [bool(d["light"]) for d in r.readings]
    show(r, q.disc(0, 0, 0.36, 1.25, 0.35, hot, 0.064), on)
    q = face(r, "optic0", "front")
    coax(q, 0, 0, 0, black, 0.69)
    q.disc(7.59, 2.1, 0.12, 1.48, 0.54, matte, 0.072)
    show(r, q.disc(7.59, 2.1, 0.48, 0.97, 0.44, led, 0.14), on)
    q.label("650 nm", 0, 8.74, 0.03, 2.04, paper, True)
    # Fixed Polaroid in stop ring, independent analyzer on three preloaded rollers.
    hide(r, "fixed/bezel/")
    q = Plane(r, "optic1", "front")
    polar = crystal("Linear polarizer", "456978", 0.924, 0.037, 1.5, 0.043)
    recolor(r, "optic1", polar)
    recolor(r, "analyzer/film", crystal("Crossed analyzer", "697686", 0.938, 0.046, 1.506, 0.043))
    q.sleeve(0, 0, 0, 24.91, 30.01, 10.0, matte, 0.37)
    for side in ("front", "rear"):
        d = Plane(r, "optic1", side)
        d.sleeve(0, 0, 4.86, 24.62, 25.93, 0.34, hard, 0.064)
        for u in (-27.45, 27.45):
            d.bolt(u, 0, 5, 1.22, hard, 0.16, "slot")
        d.label("P", 0, 27.35, 5.05, 3.47, paper, True)
        d.label("LIN", 0, -27.46, 5.03, 2.87, paper, True, angle=180)
    # The small automatic encoder sits on the source side of the analyzer.
    # Both pulleys are cut for the same 1.38 mm belt and a 2:1 transmission.
    hide(r, "rim/")
    p = Plane(r, "analyzer/film", "front")
    p.sleeve(0, 0, 0, 25, 34, 8, black, 0.209)
    p.sleeve(0, 0, 5.38, 25.07, 31.4, 2.86, matte, 0.105)
    p.sleeve(0, 0, 6.88, 25.14, 32.63, 0.45, steelblue, 0.088)
    p.sleeve(0, 0, 7.22, 24.54, 26.04, 0.46, black, 0.071)
    p.graduation(
        0,
        0,
        7.138,
        32.19,
        180,
        big=15,
        medium=5,
        heights=(1.18, 1.57, 2.07),
        width=0.099,
        labels=lambda k: f"{2 * k}",
        rl=28.44,
        textsize=2.34,
        rotate=True,
    )
    d = Plane(r, "analyzer/film", "rear")
    d.graduation(
        0,
        0,
        4.047,
        33,
        180,
        span=360,
        big=15,
        medium=5,
        heights=(1.45, 2.38, 3.22),
        width=0.13,
        labels=lambda k: f"{2 * k}",
        rl=27.81,
        textsize=2.87,
        rotate=True,
    )
    d.sleeve(0, 0, 4.056, 24.51, 25.53, 0.46, steelblue, 0.083)
    for q in (p, d):
        for u in (-24.86, 24.86):
            q.box(u, 0, 7.55 if q == p else 4.34, 1.07, 1.24, 0.11, void, 0.051)
    radius(r, "analyzer/key", 1.08)
    for side in ("front", "rear"):
        f = face(r, "analyzer/key", side)
        f.label("A", 0, 3.21, 0.019, 6.41, paper, True)
        f.bolt(0, -5, 0.01, 1.87, hard, 0.144)
        f.line(-4.39, -0.75, 4.39, -0.75, 0.038, 0.33, amber)
    hideone(r, "encoder/pulley")
    f = Plane(r, "encoder/pulley", "front")
    f.disc(0, 0, 0, 15.71, 6.0, matte, 0.157)
    f.disc(0, 0, 1.3, 17, 3.4, black, 0.196)
    f.sleeve(0, 0, 2.94, 12.15, 16, 0.44, steelblue, 0.08)
    f.graduation(0, 0, 3.18, 15.29, 60, heights=(1.05, 1.51, 2.51), width=0.17, m=silver)
    f.disc(0, 0, 3.4, 6.15, 2.84, black, 0.55)
    f.bolt(0, 0, 4.88, 2.85, hard, 0.53)
    f.line(0, 7, 0, 11.1, 3.07, 0.83, amber)
    # Groove [418.3,419.8] mm. Interrupted at neither tensioner nor workpiece.
    f = Plane(r, "encoder/bridge", "front", [425, -24, 82])
    belt(f, (0.0, 0.0), (60.0, -24.0), 31.4, 15.7, 5.235, 1.396, 0.58)
    f = face(r, "encoder/base", "front")
    plate(f, 0, 1.3, 0, 28.6, 16.7, "ENC", "2 : 1", surface=steelblue, riveted=False)
    d = Plane(r, "foot2", "front", [415, -24, 82])
    d.sleeve(0, 0, 0, 36.0, 45.0, 5.86, black, 0.26, n=128, a=177, span=186)
    for j in range(3):
        g = face(r, f"roller/{j}/head", "rear")
        g.disc(0, 0, 0.054, 1.03, 0.143, jet, 0.03, n=6)
        g.sleeve(0, 0, -1.8, 2.1, 4.71, 0.31, hard, 0.042)
        g.sleeve(0, 0, -1.625, 3.7, 3.98, 0.23, steelblue, 0.05)
    # PIN photodiode with baffle rings and integral amplifier housing.
    q = face(r, "port3", "front")
    for i in range(4):
        q.sleeve(0, 0, i * 1.16 + 0.28, 7 + i * 0.25, 15.62 - i * 0.21, 1.36, matte, 0.22)
        q.sleeve(0, 0, i * 1.16 + 0.87, 7.2 + i * 0.25, 15.81 - i * 0.21, 0.32, steelblue, 0.08)
    d = Plane(r, "optic3", "rear")
    d.disc(0, 0, 0, 17.16, 38, steelblue, 0.57)
    d.disc(0, 0, 7.45, 17.38, 2.09, amber, 0.09)
    d.disc(0, 0, 16.5, 17.37, 1.18, black, 0.15)
    q = face(r, "cap3", "rear")
    coax(q, 0, 0, 0, black, 0.83)
    q.label("Si   /   OUT", 0, 11, 0.081, 3.17, paper, True)
    for x in (-12.4, 12.4):
        q.bolt(x, -3.7, 0.01, 1.72)
    for side, d in [("right", 1), ("left", -1)]:
        q = face(r, "optic3", side)
        q.label("Si", -4 * d, 0, 0.091, 5.1, paper, True)
    # Separate dark current and signal leads. The optical line is in air.
    q = face(r, "meter/case", "rear")
    coax(q, -38.0, 0, 0, black, 0.72)
    q.label("IN", -20, 0, 0.06, 3.13, paper, True)
    g = Plane(r, None, "xyz", (0, 0, 0))
    g.wire(
        [
            (583.0, -24, 82),
            (604, -24, 82),
            (633, -11, 56),
            (635, 44, 8.1),
            (604, 101, 2.06),
            (555, 106, 2.06),
            (502, 90, 2.06),
            (455, 102, 2.06),
            (406, 117, 3.04),
            (379, 119, 9.66),
            (353.6, 119, 10),
        ],
        1.86,
        cable,
    )


def positive(r):
    # Double convex visual surfaces stay inside the thin-lens collision envelope.
    p = Plane(r, "lens", "right")
    hideone(r, "lens")
    hide(r, "bezel/")
    profile = []
    for sign in (-1, 1):
        radii = np.linspace(0.001, 25, 28)
        if sign == 1:
            radii = radii[::-1]
        for R in radii:
            profile.append((R, sign * (2.15 - 1.43 * (R / 25) ** 2)))
    p.lathe(
        0,
        0,
        0,
        profile,
        crystal("Crown glass • positive group", "E1F6FA", 1, 0.012, 1.515, 0.023),
        128,
    )
    p.sleeve(0, 0, 0, 25, 30, 9, black, 0.18)
    for side in ("left", "right"):
        q = Plane(r, "lens", side)
        q.sleeve(0, 0, 2.88, 23.49, 25.2, 3.21, matte, 0.12)
        q.sleeve(0, 0, 4.43, 23.49, 24.029, 0.31, oxide, 0.074)
        q.sleeve(0, 0, 4.47, 28.96, 29.34, 0.25, sea, 0.043)
        for u in (-24.5, 24.5):
            q.box(u, 0, 4.516, 1.67, 1.31, 0.047, void, 0.016)
        for i, c in enumerate("f = +100 mm"):
            t = (i - 5) * 3.61
            a = radians(t)
            q.label(c, 27.0 * sin(a), 27.0 * cos(a), 4.554, 2.68, paper, True, -t)
        q.label("Ø 50", 0, -26.87, 4.53, 2.61, paper, True)
    # The spring carriage spans both rail edges. The fine index is rigid on the shoe.
    q = face(r, "yoke")
    q.bolts(11.61, 19.66, r=1.66)
    collar(q, 0, 0, 0, 7, black)
    q = face(r, "shuttle")
    for j in (-1, 1):
        q.bolt(5.6 * j, 5.11, 0.06, 1.53, hard, 0.14)
    q = face(r, "carriage/grip", "front")
    q.label("F", 0, 10, 0.037, 7.93, paper, True)
    q.label("+100", 0, 3.14, 0.052, 3.87, paper, True)
    q.line(-5.73, 0.11, 5.73, 0.11, 0.07, 0.43, amber)
    for v in (-6.04, -8.79, -11.54):
        q.box(0, v, 0.071, 9.93, 0.93, 0.14, matte, 0.069)
    radius(r, "carriage/grip", 1.25)
    radius(r, "shuttle", 1.32)
    q = face(r, "carriage/grip")
    q.bolt(0, 0, 0.04, 2.31, m=oxide)
    q = face(r, "skirt-1", "front")
    q.box(0, 0.44, 0.31, 24.0, 14.0, 0.62, ivor, 0.28)
    q.ruler(
        -9.5,
        9.5,
        -6.34,
        0.71,
        0.95,
        5,
        5,
        (3.42, 4.07, 4.82),
        jet,
        0.089,
        lambda i: str(abs(i - 10)),
        2.13,
    )
    q.label("0.05 mm", 0, 4, 0.706, 2.61, jet, True)
    q.line(0, -6.33, 0, -2.52, 0.75, 0.21, wine)


def focus(r):
    positive(r)
    q = face(r, "extrusion")
    for v in (-22.1, 22.1):
        q.box(0, v, 0, 1198, 1.59, 0.35, oxide, 0.112)
    q.box(0, 0, 0.16, 1199, 17.86, 0.38, ivor, 0.116)
    q.ruler(-590, 590, -8.27, 0.411, 1, 10, 5, (2.67, 3.39, 4.22), jet, 0.132)
    # Additional centred millimetre labels and half-centimetre marks cross-check the travel.
    for u in range(-590, 591, 10):
        q.label(str(u), u, -1.16, 0.44, 3.66, wine if u % 100 == 0 else jet, u % 100 == 0)
    q.line(-599, 1.93, 599, 1.93, 0.41, 0.19, peach)
    q.ruler(-590, 590, 8.25, 0.418, 1, 10, 5, (-1.61, -2.56, -3.42), matte, 0.09)
    for u in range(-500, 551, 50):
        q.label("mm" if u == 0 else str(u), u, 3.56, 0.45, 2.61, jet)
    for s in (-1, 1):
        q.box(s * 596.7, 0, 1.89, 6.5, 48, 3.79, black, 0.82)
        for v in (-15, 15):
            q.bolt(s * 596.7, v, 3.74, 1.36)
    q = face(r, "extrusion", "front")
    q.box(0, 1.59, 0.12, 1196, 0.79, 0.31, matte, 0.091)
    q.box(0, -1.88, 0.09, 1196, 0.74, 0.31, oxide, 0.076)
    for u in (-392, 378):
        plate(q, u, 0, 0.27, 99, 6.1, "OPTICAL BENCH   /   1 200 mm", surface=black)
    for j in (-1, 1):
        f = face(r, "pedestal-" + str(j))
        f.bolts(49.5, 32.91, 2.36)
        f.box(0, 31.91, 0.94, 76, 6.95, 1.87, pine, 0.88)
        f.box(0, -31.91, 0.94, 76, 6.95, 1.87, pine, 0.88)
    for a, t in [("lamp", "OBJECT"), ("screen", "IMAGE")]:
        q = face(r, a + "/foot")
        q.bolts(20, 22.21, 1.94)
        collar(q, 0, 0, 0, 6)
        q = face(r, a + "/foot", "front")
        plate(q, 0, 0, 0.057, 51, 6.93, t, surface=sea)
        for sign in (-1, 1):
            q = Plane(r, a + "/stem")
            q.box(0, sign * 16, 1, 2.71, 22, 5.1, steelblue, 0.72)
            q.disc(0, sign * 23.0, 4.67, 3.37, 4.88, black, 0.41)
            q.bolt(0, sign * 23.0, 7.08, 1.71)
    q = face(r, "screen/paper", "right")
    # This is the complete 48 mm field observed by the controller, including defocus and vignetting.
    signal(r, q, "screen", 0, 0, 0.051, 48, 48, 1.64, "FFFAE5", "565B59")
    for x in (-37.0, 37.0):
        q.ruler(
            x - 10, x + 10, 0, 0.053, step=1, major=5, mid=5, h=(1.0, 1.8, 2.7), m=jet, width=0.112
        )
        q.line(x - 10, 0, x + 10, 0, 0.057, 0.117, jet)
        q.label("10 mm", x, -4.41, 0.053, 2.48, jet, True)
    for u in (-1, 1):
        for v in (-1, 1):
            q.line(25 * u, 25 * v, 25 * u, 29 * v, 0.067, 0.37, jet)
            q.line(25 * u, 25 * v, 29 * u, 25 * v, 0.067, 0.37, jet)
    q.label("IMAGE  PLANE", 0, 32.55, 0.064, 3.01, jet, True)
    q.label("48 × 48   /   mm", 0, -31.96, 0.067, 2.96, jet)
    q = face(r, "screen/casting", "left")
    q.bolts(48.0, 36.0, 2.17)
    plate(q, 0, 0, 0.09, 74, 21, "GROUND SCREEN", "MILLI   /   OS - 06", silver, jet)
    radius(r, "screen/casting", 1.78)
    # Millimetre reading strip adjacent to the two-sided vernier, negative-x side.
    m = Plane(r, "extrusion", "front", [381.24, 0.0, 4.13])
    m.box(0, 0, -1.24, 642.0, 7.99, 2.12, black, 0.416)
    m.box(0, 0, -0.085, 639.0, 7.62, 0.16, silver, 0.075)
    m.ruler(-315, 315, 3.53, 0.064, 1, 10, 5, (-1.57, -2.15, -2.61), jet, 0.088)
    for u in range(-310, 311, 10):
        m.label(str(abs(u)), u, -1.33, 0.064, 2.26, jet, True)
    m.ruler(-310, 310, 3.53, 0.073, 10, 2, 1, (-2.71, -2.88, -3.02), jet, 0.107)
    for u in (-301, 301, -195, 195, -90, 90, 0):
        m.box(u, -1.52, -6.04, 13, 4.8, 9.71, black, 0.51)
    m = face(r, "screen/paper", "right")
    # Bottom retaining clips, paper guides.
    for i in (-1, 1):
        m.box(i * 34, -37.06, 0.45, 13.68, 4.56, 0.74, matte, 0.26)
        m.bolt(i * 34, -37.08, 0.85, 1.22)
    m.box(0, -36.9, 4.92, 18.2, 6.77, 2.53, matte, 0.63)
    m.label("ZERO", 0, -36.96, 6.216, 2.7, paper, True)

    # Backlit chrome-on-glass object mask and an asymmetric orientation mark.
    radius(r, "lamp/case", 3.62)
    p = Plane(r, "lamp/case", "left")
    p.box(0, 0, -12, 70.25, 62.25, 1.31, steelblue, 0.59)
    p.box(0, 0, -9.3, 70.31, 62.31, 1.74, pine, 0.85)
    p = face(r, "lamp/negative", "left")
    p.bolts(26.85, 24.25, 1.69)
    luminous = mat("Object screen / 6500 K", "FFFAE7", 0, 0.42, 0, 2.2)
    p.box(0, 0, 0.04, 48.8, 50, 0.076, luminous, 0.035)
    h = []
    for j in range(-18, 19):
        x = j * 1.25
        h.append((x, -12, x, 12, 0.625))
    p.strokes(h, 0.096, matte, 0.04)
    p.line(5, -18.62, 21, -18.62, 0.127, 0.997, matte)
    p.line(0, 14.73, 0, 22.43, 0.12, 2.34, jet)
    for s in (-1, 1):
        p.line(0, 22.17, 4.37 * s, 17.0, 0.117, 1.77, jet)
    p = face(r, "lamp/case", "front")
    plate(p, 4.21, 8.23, 0.0, 31.6, 12.12, "LIGHT", "OBJECT", pine)
    for u in range(-7, 18, 3):
        p.box(u, -11.28, 0.077, 1.31, 11.75, 0.17, matte, 0.076)
    p = face(r, "lamp/case", "right")
    p.bolts(29.8, 25.0, 1.84)
    for u in range(-21, 22, 3):
        p.box(u, 12.22, 0.079, 1.41, 19, 0.17, jet, 0.08)
    for u in (-23, 23):
        p.bolt(u, -7.0, 0, 1.76)
    p.label("12 V    DC", 0, -2, 0.099, 3.01, jet, True)
    coax(p, 0, -13, 0, black, 0.61)
    p.label("ON", -14, -19.01, 0.098, 2.43, jet, True)
    p.disc(-14, -12.78, 1.21, 2.56, 2.5, black, 0.37)
    p.disc(-14, -12.78, 2.66, 1.51, 1.52, led, 0.44)
    q = Plane(r, None, "xyz", (0, 0, 0))
    q.wire(
        [
            (411, -318.95, 72),
            (411, -335.0, 72),
            (413, -372, 55),
            (448, -383, 8.3),
            (471, -373, 1.87),
            (513, -348, 1.87),
            (565, -353, 1.87),
            (644, -430, 1.87),
            (740, -443, 1.87),
            (833, -432, 1.87),
            (875, -425, 1.87),
            (887, -419, 9.39),
            (871, -418, 62),
            (886, -418, 93),
            (901, -418, 94.9),
        ],
        1.7,
        cable,
    )

    f = Plane(r, None, "front", (945.8, -418.0, 94.9))
    f.disc(0, 0, 6, 19.51, 23.43, black, 1.86)
    f.disc(0, 0, 18.34, 19.92, 4.33, matte, 1.34)
    f.disc(0, 0, 26.37, 12.81, 14.88, resin, 2.83)
    coax(f, 0, 0, 30, black, 0.65)
    f.label("12 V", 0, 9.26, 33.96, 3.94, paper, True)
