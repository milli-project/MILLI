"""Four passive inspection microscopes. Upper support, imaging train, XY slide and manual transmissions."""

from math import pi, sin, cos, radians, degrees
import numpy as np
from mathutils import Matrix, Vector
from .atelier import al, amber, black, steel, void, ivory, paper, coal, cable, led, mat, rubber, tab
from .surfaces import (
    jet,
    resin,
    hard,
    ivor,
    oxide,
    silver,
    ceram,
    matte,
    steelblue,
    peach,
    azure,
    brass,
    bronze,
    pine,
    sea,
    indigo,
    wine,
    leaf,
    nickel,
    optic,
    film,
    slide,
    gold,
    crystal,
)
from .machining import Plane, face, half, radius, pos, hide, hideone, recolor, regular
from .tooling import serial, plate, coax, collar
from .cards import CARDS
from .readers import location

light = mat("Illuminator · tungsten LED", "FFE4B4", 0.02, 0.245, 0, 4.45)
edge = mat("Nickel silver • engraved", "D9CDAD", 0.69, 0.27, 29)
plum = mat("Slate polymer", "243843", 0.17, 0.377, 38)
cork = mat("Coated black · diaphragm", "272824", 0.67, 0.42, 44)
obsidian = crystal("Coated field element", "32708E", 0.54, 0.31, 1.514, 0.046)


def scale_text(p, word, arc, z, rad, h, m=jet, spacing=None):
    # Characters tangent to the barrel. Angle zero on horizontal axis toward the operator.
    step = spacing or 180 / pi * h * 0.55 / rad
    for j, c in enumerate(word):
        if c == " ":
            continue
        a = arc + (j - 0.5 * (len(word) - 1)) * step
        q = p.shift(0, 0, 0, a, 90)
        q.label(c, 0, z, rad + 0.018, h, m)


def wheel(r, tag, sub=""):
    n = tag + "/grip"
    base = tag + "/stand"
    dial = tag + "/dial"
    p = Plane(r, base)
    w, d, h = half(r, base)[[1, 0, 2]]
    W, H = half(r, n)[[1, 0]]
    rad = float(half(r, dial)[0])
    radius(r, n, 1.46)
    radius(r, base, min(w * 0.23, 5.78), 8)
    radius(r, dial, 0.46)
    q = face(r, base, "front")
    q.box(0, -h + 5.7, 0.08, 2 * w - 9, 1.12, 0.19, silver, 0.09)
    # A separate designation on each remote drive eliminates ambiguous knobs at the bench.
    plate(
        q,
        0,
        6.9,
        0.01,
        w * 1.81,
        min(h * 0.7, 18.8),
        tag.upper().replace("-", " "),
        sub or "DRIVE",
        surface=plum,
        ink=paper,
    )
    for u in (-w + 6, w - 6):
        q.bolt(u, -h + 11.74, 0.014, 1.41, hard, 0.33, "cross")
    p.box(0, 0, -h + 1.95, w * 2 + 0.06, d * 2 + 0.06, 3.84, plum, 1.84)
    p.box(0, 0, h - 4.93, w * 2 + 0.064, d * 2 + 0.064, 0.77, matte, 0.359)
    q = face(r, base)
    q.bolts(w - 5.63, d - 5.63, 1.61, raised=0.37)
    q.sleeve(0, 0, 0.83, rad * 0.703, rad * 0.887, 1.75, hard, 0.341)
    q = Plane(r, tag + "/race")
    q.disc(0, 0, 0.14, rad * 0.753, 5.51, matte, 0.31)
    q.disc(0, 0, 1.92, rad * 0.802, 0.78, hard, 0.131)
    q = Plane(r, dial)
    # Knurl occupies the 0.22 mm cosmetic edge of the input drum; labelled dial in degrees.
    q.grip(0, 0, -0.06, rad + 0.12, 3.37, steelblue, 89, 0.231)
    q.sleeve(0, 0, 2.46, rad * 0.574, rad * 0.98, 0.134, matte, 0.048)
    q.sleeve(0, 0, 2.54, rad * 0.958, rad * 0.98, 0.113, hard, 0.023)
    q.graduation(
        0,
        0,
        2.566,
        rad * 0.931,
        72,
        180,
        -360,
        6,
        3,
        (1.19, 1.68, 2.55),
        0.109,
        paper,
        labels=lambda i: str(i * 5),
        rl=rad * 0.717,
        textsize=2.12,
        rotate=True,
    )
    p = face(r, n)
    # Orientation mark at +u is the physical witness stripe in the control image.
    word = {
        "stage-u": "X",
        "stage-v": "Y",
        "objective": "OBJ",
        "fine": "Z",
        "longitudinal": "X",
        "lateral": "Y",
        "eyering": "RET",
        "azimuth": "AZ",
        "optic-u": "OX",
        "optic-v": "OY",
        "slide-u": "SX",
        "slide-v": "SY",
        "condenser-x": "CX",
        "condenser-y": "CY",
        "condenser-z": "CZ",
        "field-stop": "F",
        "rack": "Z",
    }.get(tag, tag[:2].upper())
    p.label(word, -2.34, 0, 0.061, 5.11, paper, True, fit=9.23)
    p = face(r, n, "front")
    p.line(-W * 0.65, 5.89, W * 0.65, 5.89, 0.021, 0.41, amber)
    p.label(word, 0, 0.99, 0.036, 5.44, paper, True, fit=11.72)
    p.label("DRIVE", 0, -4.67, 0.046, 2.32, al, fit=11.42)


def frame(r):
    i = int(r.key[1:]) - 7
    trim = (sea, indigo, matte, pine)[i]
    enamel = (ivor, ceram, ivor, ivor)[i]
    for name, R in [
        ("plinth", 5.76),
        ("cast/base", 8.58),
        ("cast/pillar", 6.87),
        ("cast/shoulder", 6.16),
        ("cast/cover", 2.95),
        ("cast/head", 2.71),
        ("tubes/prism", 3.76),
        ("tubes/cmos", 3.17),
    ]:
        radius(r, name, R, 7)
        if name.startswith("cast/") and name != "cast/cover" or name == "tubes/prism":
            recolor(r, name, enamel)
    recolor(r, "plinth", plum)
    p = Plane(r, "plinth")
    p.box(0, 0, -1.26, 403.06, 378.04, 1.71, silver, 0.78)
    p = face(r, "plinth")
    p.bolts(185.0, 173.0, 3.66, raised=0.88)
    for sign in (-1, 1):
        for u in [94.1, 143.3, 189.32]:
            p.bolt(u * sign, 61.1, 0.064, 2.39, m=oxide)
        p.box(179 * sign, 104, 0.14, 1.29, 68, 0.31, steelblue, 0.13)
        p.box(167 * sign, 106, 0.14, 1.31, 60, 0.31, steelblue, 0.13)
    p = face(r, "plinth", "front")
    plate(
        p,
        0.0,
        0.0,
        0.03,
        121.4,
        10.36,
        "MILLI    /    " + r.key + "      •      MICROSCOPE",
        surface=hard,
        ink=jet,
    )
    p = face(r, "cast/base")
    f = "DIA" if i != 2 else "POL"
    p.bolts(80.0, 106.0, 2.75)
    p.box(0, -103, 0.26, 97, 18.5, 0.35, trim, 0.155)
    p.label("M I L L I     /     " + f, 0, -103, 0.52, 7.83, paper, True)
    for x in (-70.0, 70.0):
        p.disc(x, -69, 2, 11.43, 4, steelblue, 0.54)
        p.disc(x, -69, 5.6, 9.34, 6.1, matte, 0.63)
        p.grip(x, -69, 6.26, 9.6, 4.2, steelblue, 62, 0.22)
        p.line(x + 1.0, -65, x + 1.4, -61, 0.0 + 8.79, 0.73, paper)
        p.graduation(
            x, -69, 0.067, 15.76, 20, 210, -240, 5, 2, (1.41, 2.06, 3.02), 0.234, jet, caps=True
        )
        p.label("N.D." if x < 0 else "LIGHT", x, -90, 0.045, 3.36, jet, True)
    p = face(r, "cast/cover", "rear")
    p.bolts(29, 56, 1.99)
    for k in range(-6, 7):
        p.box(4.2 * k, 29, 0.057, 1.97, 34.28, 0.17, void, 0.078)
    serial(p, 0, -9, 0.08, 47, 15, "MIC  /  " + r.key)
    p.box(0, -37, 0.54, 48.1, 23.4, 1.17, matte, 0.52)
    p.label("12 V   DC", 8.23, -37, 1.19, 3.73, paper, True)
    coax(p, -12, -37, 1.24, black, 0.69)
    # Rear cover, radiused bridge corners and twin vertical guide plates.
    d = Plane(r, "cast/pillar", "top", [582.0, 0.0, 0])
    for s, side in [(-1, "right"), (1, "left")]:
        p = face(r, "cast/pillar", side)
        p.box(2.1 * s, 5.3, 0.081, 1.39, 101, 0.19, resin, 0.08)
        for dx in (-12, 12):
            p.bolt(dx, 66, 0.02, 2.12, hard, 0.34)
        f = face(r, "cast/shoulder", side)
        plate(
            f,
            0,
            2.11,
            0,
            65.0,
            16.7,
            "M I L L I",
            ("BF  /  AUTO", "COMPARATOR", "POL  /  360°", "KÖHLER")[i],
            surface=trim,
        )
        h = Plane(r, "coarse/" + str(s), side)
        h.grip(0, 0, 0, 29.32, 19.82, matte, 112, 0.45)
        for a in (-9.74, 9.74):
            h.sleeve(0, 0, a, 27.88, 29.52, 0.914, black, 0.232)
        h.graduation(
            0,
            0,
            11.55,
            27.76,
            60,
            90,
            -360,
            10,
            5,
            (1.84, 2.47, 3.21),
            0.154,
            paper,
            lambda i: str(i),
            21.46,
            2.67,
            True,
        )
        h = Plane(r, "fine/" + str(s), side)
        h.grip(0, 0, 0.33, 17.24, 9.34, silver, 85, 0.34)
        h.disc(0, 0, 6.39, 16.32, 0.97, black, 0.42)
        h.disc(0, 0, 7.27, 10.56, 1.9, trim, 0.35)
        h.bolt(0, 0, 8.42, 2.77)
        h.line(0, 4.22, 0, 9.21, 8.24, 0.64, paper)
        for x in (-7.1, 7.1):
            h.disc(x, 0, 8.32, 0.78, 0.097, jet, 0.02)
        g = face(r, "cast/gib/" + str(s), side)
        for u in (-9.0, 9.0):
            g.bolt(u, 0, 0.03, 2.71)
        # A pair of thin stage carriers anchored in the column; movement is on the carriage.
        d.box(46 * s, -59.16, 81.42, 11.03, 30.3, 10.73, black, 1.11)
        d.box(46 * s, -77.1, 84.17, 10.5, 12.4, 5.81, hard, 0.48)
    p = Plane(r, "cast/head", "top")
    p.disc(0, 0, -16.07, 36.66, 1.69, trim, 0.352)
    p.disc(0, 0, 16.91, 36.53, 1.21, silver, 0.262)
    scale_text(p, "MILLI", 0, 2.72, 36.603, 5.8, jet, 5.7)
    scale_text(p, "OPTICS", 0, -3.61, 36.543, 3.6, jet, 3.51)
    # Separate the casting end and the knurled collar with a real shoulder.
    p = Plane(r, "cast/head", "top", origin=(455.0, 0.0, 216.16))
    p.disc(0, 0, 0, 31.52, 0.93, steelblue, 0.24)
    p.sleeve(0, 0, 0.62, 30.31, 31.14, 0.51, hard, 0.11)
    p = Plane(r, "tubes/collar")
    p.grip(0, 0, 0, 30.78, 7.78, black, 132, 0.392)
    p.disc(0, 0, 0.51, 30.88, 0.76, silver, 0.21)
    p = Plane(r, "tubes/prism")
    p.disc(0, 0, 14.17, 29.14, 1.05, trim, 0.25)
    for ang in (-51, 51):
        p.shift(0, 0, 0, ang, 90).bolt(0, 3.38, 29.1, 2.47)
    # Keep the beam splitter and its two independent, oblique eye tubes.
    for sign in (-1, 1):
        k = "eyepiece/" + str(sign)
        T = Matrix(r.poses[0, r.nodes[k + "/barrel"][0], 3:].reshape(3, 3))
        q = Plane(r, k + "/barrel", axes=T)
        q.disc(0, 0, -11.72, 15.6, 2.14, black, 0.51)
        q.grip(0, 0, 3.17, 13.91, 12.72, matte, 68, 0.314)
        q.sleeve(0, 0, -5.75, 13.11, 13.88, 1.2, hard, 0.24)
        q.sleeve(0, 0, 9.79, 13.13, 14.02, 1.44, trim, 0.28)
        scale_text(q, "10×", 92, -8.24, 13.51, 2.5, paper)
        q.sleeve(0, 0, 17.62, 9.34, 15.19, 2.03, rubber, 0.31)
        q.torus(0, 0, 18.21, 14.25, 1.07, rubber)
        q.sleeve(0, 0, 18.4, 8.49, 10.19, 0.98, coal, 0.22)
        recolor(r, k + "/optic", obsidian)
    if i == 1:
        hide(r, "reticle/cell/")
        q = Plane(r, "reticle/cell/00", origin=[455, 0, pos(r, "reticle/datum")[2]])
        q.sleeve(0, 0, 0, 18.1, 22.0, 16.0, silver, 0.27)
        q.grip(0, 0, 3.69, 22.09, 7.35, hard, n=86)
        for a in range(-45, 46, 5):
            h = q.shift(0, 0, 0, a, 90)
            h.line(0, -7.71, 0, -3.97 if a % 15 else -1.76, 22.055, 0.18, jet)
    else:
        p = Plane(r, "tubes/port")
        p.disc(0, 0, 1.1, 18.09, 11.0, hard, 0.57)
        p.grip(0, 0, 5.1, 18.81, 6.42, black, 59, 0.23)
    p = face(r, "tubes/cmos", "front")
    plate(p, 0, 0, 0.09, 41.17, 17.94, "CMOS", "IMAGE PORT", trim)
    p = face(r, "tubes/cmos")
    p.bolts(19.5, 17.88, 1.539, raised=0.22)
    for j in range(-6, 7):
        p.box(3 * j, 1, 0.11, 1.22, 27.0, 0.264, oxide, 0.13)
    p = face(r, "tubes/cmos", "right")
    plate(p, 0, 0, 0.088, 36.0, 17.51, "M I L L I", "USB   /   C  MOUNT", trim)
    p = face(r, "tubes/cmos", "rear")
    coax(p, 0, 0, 0, black, 0.57)
    p.disc(-16, 3.0, 0.39, 1.76, 1.34, led, 0.34)
    # The camera lead descends along the back of the support and returns to the acquisition stand.
    g = Plane(r, None, "xyz", (0, 0, 0))
    x, y, a = location(r.key)
    sign = 1 if x > 0 else -1
    g.wire(
        [
            (492.46, 0, 300),
            (525, 0, 300),
            (581, 0, 314),
            (626, 0, 291),
            (639, 0, 234),
            (636, 0, 158),
            (650, -11 * sign, 97),
            (659, -48 * sign, 31),
            (667, -95 * sign, 5.4),
            (685, -158 * sign, 2.51),
            (725, -201 * sign, 2.51),
            (793, -214 * sign, 2.51),
            (862, -248 * sign, 2.51),
            (889, -x, 5),
            (874, -x, 34),
            (853, -x, 60),
            (822, -x, 69),
        ],
        2.25,
        cable,
        "Imaging lead",
    )
    g.wire(
        [
            (628, -12, 84),
            (662, -12, 84),
            (680, -43, 47),
            (688, -71, 5.98),
            (717, -122, 2.36),
            (766, -139, 2.36),
            (810, -109, 2.36),
            (852, -36, 2.36),
            (904, 28, 2.36),
            (956, 38, 13.17),
        ],
        2.15,
        cable,
        "Power",
    )


def objectives(r):
    bearing = "boss" if r.key == "S07" else "turret/disk"
    p = Plane(r, bearing)
    # Formal S07 locators are the original meshed V-flats, with no sleeve across their contact.
    for z in (-5.54, 5.54):
        p.sleeve(0, 0, z, 25.71, 39.37, 0.78, steelblue, 0.11)
    if r.key != "S07":
        p.grip(0, 0, 0, 41.16, 7.04, matte, 131, 0.34)
        p.torus(0, 0, -4.93, 40.92, 0.22, hard)
    else:
        n = face(r, "plunger/carrier", "right")
        for z in (-7.66, 7.66):
            n.bolt(0, z, 0.04, 1.57, m=hard)
        n.label("INDEX", 0, 0, 0.04, 2.57, paper, True)
        q = face(r, "plunger/nut", "rear")
        q.disc(0, 0, 0.103, 1.42, 0.17, jet, 0, n=6)
        q = Plane(r, "plunger/carrier", "front", [528.0, 0.0, 157.0])
        q.sleeve(0, 0, 0.91, 1.55, 3.13, 1.88, brass, 0.17)
        q = Plane(r, "ram", "front")
        q.disc(0, 0, -3.06, 1.42, 2.12, hard, 0.06)
    for j in range(5 if r.key == "S09" else 4):
        k = "glass/" + str(j)
        nom = ("10×", "40×", "4×", "20×", "100×")[j]
        arc = 360 * j / (-5 if r.key == "S09" else -4)
        m = (amber, azure, wine, leaf, nickel)[j]
        q = Plane(r, k + "/sleeve")
        q.grip(0, 0, 0.22, 10.71, 4.922, black, 58, 0.217)
        q.torus(0, 0, -3.341, 10.48, 0.16, hard)
        q = Plane(r, k + "/thread")
        q.disc(0, 0, 0, 10.04, 7.86, nickel, 0.39)
        for z in (-3.17, 2.82):
            q.sleeve(0, 0, z, 9.92, 10.14, 0.3, oxide, 0.08)
        q = Plane(r, k + "/band")
        for z in (-1.271, 1.271):
            q.sleeve(0, 0, z, 9.94, 10.11, 0.32, hard, 0.07)
        n = k + "/barrel"
        recolor(r, n, silver if j in (0, 2) else hard)
        h = half(r, n)[2]
        q = Plane(r, n)
        # Mark all around the barrel, preserving the side that faces out when objectives are indexed.
        for a in [arc, arc + 90, arc + 180, arc + 270]:
            scale_text(q, "PLAN", a, min(h - 1.83, 4.54), 9.514, 1.75, jet)
            scale_text(q, nom, a, 0.077, 9.513, 3.68, jet, 11.38)
            scale_text(q, "∞", a, -min(h - 1.72, 3.68), 9.514, 2.216, jet)
        q.torus(0, 0, -h + 0.61, 9.42, 0.18, oxide)
        q.torus(0, 0, h - 0.48, 9.42, 0.143, nickel)
        q = Plane(r, k + "/lip")
        q.lathe(
            0,
            0,
            0,
            [(7.34, -2.27), (7.68, -2.27), (8.76, 1.03), (8.76, 2.48), (7.37, 2.48)],
            hard,
            e=0.067,
        )
        q.sleeve(0, 0, -2.19, 7.4, 7.841, 0.41, m, 0.04)
        q = Plane(r, k + "/nose")
        q.sleeve(0, 0, 0.4, 4.21, 5.22, 2.14, steelblue, 0.116)
        q.sleeve(0, 0, -1.389, 2.61, 4.38, 0.212, hard, 0.039)
        recolor(r, k + "/front", obsidian)
        if r.key != "S07":
            # Recessed witness dot on the underside.
            d = Plane(r, bearing, "base").shift(0, 0, 0, -arc)
            d.disc(0, -38, 6.021, 1.18, 0.096, m, 0.045)
    if r.key == "S09":
        p = face(r, "polarizer")
        p.label("P", -35.0, 0, 0.056, 3.45, paper, True)
        p = face(r, "analyzer")
        p.label("A", 38.0, 0, 0.058, 3.61, paper, True)
        for side in (-1, 1):
            h = face(r, "polarizer", "left" if side == 1 else "right")
            h.label("POL", 0, 0, 0.054, 2.63, paper, True)
            h = face(r, "analyzer", "left" if side == 1 else "right")
            h.label("ANALYZER", 0, 0, 0.054, 2.19, paper, True)


def table(r):
    # Fixed and translatable tables share one microscope stage plate and C-shaped slide holder.
    if r.key == "S09":
        tags = hide(r, "rim/")
        p = Plane(r, tags[0], "top", [452.0, 0.0, 94.5])
        p.sleeve(0, 0, 0, 16.0, 64.0, 10.0, matte, 0.139, n=180)
        p.sleeve(0, 0, 4.91, 55.0, 63.86, 0.22, silver, 0.034, n=160)
        p.graduation(
            0,
            0,
            5.061,
            62.68,
            360,
            90,
            -360,
            10,
            5,
            (1.46, 2.07, 3.42),
            0.112,
            jet,
            lambda i: str(i),
            57.03,
            2.47,
            True,
        )
        for j in range(3):
            q = face(r, f"guide/{j}/hub")
            q.disc(0, 0, 0.035, 1.11, 0.083, jet, 0.027, n=6)
            q.sleeve(0, 0, -1.32, 1.87, 4.83, 0.14, oxide, 0.053)
        t = Plane(r, "plinth", "top", [452.0, 0.0, 85.36])
        t.sleeve(0, 0, 0, 45, 58.8, 6.11, black, 0.32)
        t.box(0, -65.14, 4.36, 10, 9.0, 6, steelblue, 0.61)
        t.line(0, -61.1, 0, -69.11, 7.43, 0.44, amber)
    else:
        p = Plane(r, "stage/rib-1", origin=pos(r, "slide") - [0, 0, 6.6])
        for v in (-1, 1):
            q = face(r, "stage/rib" + str(v))
            q.bolts(18.61, 62.5, 1.97, m=oxide)
            q.line(17.16 * v, -57, 17.16 * v, 57, 0.08, 0.351, silver)
            d = q.shift(v * 14, 0, 0, 90.0)
            d.ruler(
                -50,
                50,
                0,
                0.052,
                1,
                10,
                5,
                (-1.38 * v, -2.46 * v, -3.24 * v),
                paper,
                0.093,
                lambda k: str(k),
                2.6,
            )
            p.box(48 * v, 0, -6.2, 13.5, 139.3, 0.996, steelblue, 0.38)
        q = face(r, "stage/end-1", "front")
        q.label("STAGE", 0, 1.33, 0.047, 2.85, paper, True)
        q.label(r.key, 0, -2.82, 0.042, 2.61, amber, True)
    q = face(r, "holder/bolt")
    q.disc(0, 0, 0.021, 2.01, 0.081, hard, 0.032)
    q.box(0, 0, 0.08, 2.83, 0.48, 0.08, void, 0.021, theta=38)
    radius(r, "holder/arm", 0.47)
    radius(r, "holder/toe", 0.29)
    radius(r, "slide", 0.08)
    p = face(r, "slide/label")
    p.box(0, 4.78, 0.019, 22.0, 2.89, 0.02, sea, 0.007)
    p.label(r.key, 0, 1.36, 0.039, 3.43, jet, True)
    p.label(
        ("CENTRE", "1 mm / 100", "POL", "FIELD")[int(r.key[1:]) - 7],
        0,
        -2.91,
        0.038,
        2.41,
        jet,
        True,
    )
    p = face(r, "slide")
    if r.key == "S08":
        # A full 1 mm chrome graticule. The two taps of the ocular sample a 500 µm span.
        q = p.shift(0, 0, 0, 90)
        q.ruler(-0.5, 0.5, -0.056, 0.006, 0.01, 10, 5, (0.112, 0.16, 0.211), jet, 0.0019)
        q.sleeve(0, 0, 0.006, 0.81, 0.836, 0.009, jet, 0, n=120)
    if r.key == "S07":
        u, v = r.ep["layout"]["assembly"]["origin"]
        q = p.shift(-v * 0.001, u * 0.001, 0)
        q.sleeve(0, 0, 0.004, 0.062, 0.092, 0.006, jet, 0, n=88)
        q.disc(0.178, 0.397, 0.006, 0.08, 0.006, jet, 0, n=44)
        q.strokes(
            [(j * 0.02, -0.037, j * 0.02, 0.037, 0.0078) for j in (-2, -1, 0, 1, 2)],
            0.005,
            steelblue,
            0.008,
        )
    if r.key == "S09":
        # Translucent thin section on a rock slide.
        from .atelier import grain_stone

        grain = grain_stone(
            "Section under crossed polars",
            ["454946", "6A7866", "9E855B", "6F8D89", "B0A88B"],
            18.5,
            0.22,
        )
        p.box(0, 0, 0.008, 16.0, 25.0, 0.013, grain, 0.004)
        p.disc(0, 0, 0.019, 0.056, 0.008, void, 0.001)
    if r.key == "S10":
        p.sleeve(0, 0, 0.005, 1.55, 1.6, 0.008, steelblue, 0)
    if r.key != "S10":
        n = "condenser/window"
        q = face(r, n)
        recolor(r, n, light)
        q.sleeve(0, 0, -0.78, 10.51, 13.5, 1.86, hard, 0.12)
        q = Plane(r, "led/field")
        q.grip(0, 0, 0, 25.34, 3.58, steelblue, 96, 0.23)
        q = Plane(r, "condenser")
        q.grip(0, 0, 0, 16.54, 9.92, matte, 74, 0.27)
        q.sleeve(0, 0, 0.88, 15.84, 16.77, 1.59, hard, 0.16)
    else:
        for tag, z, ri, ro, h, m in [
            ("stop/foot/", 50, 12, 33, 4, matte),
            ("stop/cover/", 60.6, 13, 33, 2, black),
            ("drive/rim/", 58, 25, 32, 2.4, hard),
        ]:
            names = hide(r, tag)
            p = Plane(r, names[0], origin=[452.0, 0.0, z])
            p.sleeve(0, 0, 0, ri, ro, h, m, 0.094)
            if tag.startswith("drive"):
                p.grip(0, 0, 0, 32.1, 2.04, oxide, 126, 0.18)
        recolor(r, "source", light)
        for u in range(8):
            t = "leaf/" + str(u) + "/foil"
            if t in r.byname:
                recolor(r, t, cork if u % 2 else matte)
        p = Plane(r, "condenser/cell")
        p.grip(0, 0, 0, 22.26, 7.41, black, 88, 0.23)
        p = face(r, "condenser/lens")
        p.sleeve(0, 0, -0.431, 11.86, 15.53, 1.14, hard, 0.14)
        recolor(r, "condenser/lens", obsidian)
        q = face(r, "condenser/fork")
        for u in (-16.0, 16.0):
            q.bolt(0, u, 0.047, 1.457)


def microscope(r):
    for name in r.ep["layout"]["public"]["knobs"]:
        word = (
            "ROTATION"
            if name in ("eyering", "objective", "azimuth", "field-stop")
            else "FINE FOCUS"
            if name == "fine"
            else "TRANSLATION"
        )
        wheel(r, name, word)
    frame(r)
    objectives(r)
    table(r)
    slide_box(r)


def slide_box(r):
    i = int(r.key[1:]) - 7
    x, y, ang = location(r.key)
    s = 1 if x > 0 else -1
    p = Plane(
        r, None, "top", ([392, 432, 405, 414][i], -s * (404 + 8 * i), 0), [11, -4.32, -12, 6.43][i]
    )
    shell = mat("Slide wallet", "234349", 0.011, 0.46, 37)
    p.box(0, 0, 3.74, 174, 114, 7.42, shell, 3.47)
    p.box(0, 0, 7.48, 168, 108, 1.5, ivor, 0.641)
    # Recesses and paper tabs, one slot conspicuously empty on each bench.
    for j in range(5):
        a = 30.86 * (j - 2)
        p.box(a, 0, 8.23, 27.65, 79.34, 0.72, resin, 0.314)
        p.disc(a, -38.85, 8.24, 7.84, 0.72, resin, 0.11)
        p.label("0" + str(j + 1), a, -47.6, 8.28, 3.86, plum, True)
        if j == i:
            continue
        g = p.shift(a, 0.1, 8.64, (-1) ** j * 0.381)
        g.box(0, 0, 0.6, 26.0, 76.0, 1.2, slide, 0.136)
        g.box(0, 28.03, 1.34, 25.75, 18.0, 0.276, ivory, 0.117)
        g.box(0, 34.39, 1.5, 23.0, 2.55, 0.094, (plum, sea, wine, pine, matte)[j], 0.027)
        g.label(["REF", "GRID", "QZ", "AXIS", "DARK"][j], 0, 29.28, 1.519, 4.33, jet, True)
        g.label("M   /   " + str(11 + j), 0, 23.66, 1.53, 2.67, jet)
        g.sleeve(0, -4, 1.292, 7.81, 8.03, 0.21, steelblue, 0.073, n=64)
        g.strokes([(x * 1.2, -9, x * 1.2, 1, 0.131) for x in range(-4, 5)], 1.28, jet)
    for u in (-85, 85):
        p.box(u, 0, 8.31, 3.82, 110.0, 7.74, shell, 1.38)
    p.box(0, -55.3, 8.24, 171.0, 3.0, 7.67, shell, 1.46)
    p.box(0, 55.4, 8.37, 171.0, 3.0, 7.91, shell, 1.46)
    for u in (-56, 56):
        j = p.shift(u, 56.1, 10.55, bank=90)
        j.disc(0, 0, 0, 3.41, 28.38, hard, 0.56)
        for x0 in (-9, 9):
            j.disc(0, 0, x0, 3.64, 6.83, shell, 0.29)
    g = p.shift(0, 56.7, 10.3, tilt=[82, 76, 83, 80][i])
    g.box(0, 55, 0, 172, 112, 4.31, shell, 2.11)
    g.box(0, 55, 2.36, 161.0, 103.0, 0.63, plum, 0.31)
    g.box(-18.34, 57, 2.87, 90.0, 65.0, 0.33, ivory, 0.141)
    g.label("ALIGNMENT SLIDES", -18.42, 82.4, 3.07, 4.53, pine, True)
    g.line(-60, 76, 23, 76, 3.07, 0.53, jet)
    for k, t in enumerate(["Reference", "Ruling", "Quartz", "Axis", "Dark"]):
        g.label(str(k + 1), -55.0, 70.0 - k * 9, 3.07, 4.29, jet, True)
        g.label(t, -28.0, 70.0 - k * 9, 3.07, 4.31, jet)
        g.label(
            "STAGE" if i == k else "—",
            8.33,
            70.0 - k * 9,
            3.07,
            4.16,
            wine if i == k else jet,
            True,
        )
        g.line(-59, 66 - k * 9, 22, 66 - k * 9, 3.11, 0.19, steelblue)
    g.label("MILLI", 53.62, 72.5, 3.0, 7.31, paper, True)
    g.label("76 × 26", 53.62, 61.1, 3.0, 4.12, amber, True)
    p.box(0, -57.17, 7.38, 32, 3.01, 9.18, hard, 0.85)
    p.box(0, -58.93, 6.95, 22, 1.22, 3.23, steelblue, 0.49)
