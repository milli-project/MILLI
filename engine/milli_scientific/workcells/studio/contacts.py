"""Insulated four-terminal clips with separately sampled force and sense contacts."""

import numpy as np
from math import sin, cos, pi
from mathutils import Matrix
from .machining import Plane, face, pos, radius, recolor, UNIT
from .edition import show
from .dimensions import retouch
from .tooling import plate, serial
from .electronics import redmat, smoke, teal, egray, copper, plateboard, smallkey, parts_cabinet
from .atelier import mat, black, al, ivory, steel, led, cable, void, rubber, amber, paper
from .surfaces import (
    gold,
    silver,
    hard,
    nickel,
    brass,
    jet,
    matte,
    ivor,
    oxide,
    steelblue,
    azure,
    ceram,
    sea,
    wine,
    leaf,
    crystal,
    resin,
)
from .oscilloscope import slate, glow, cyan, screen, frame, lemon, keys, typeface


def part_face(r, n, side, offset):
    # Reconstruct in the metal stamping's local frame including its rest angle.
    m = Matrix(r.poses[0, r.nodes[n][0], 3:].reshape(3, 3))
    return Plane(r, n, axes=m @ UNIT[side]).shift(w=offset)


def panel(r):
    p = Plane(r, None, "front", (609.0, 0.0, 82.0))
    for i in (-1, 1):
        for j in (31, 123):
            p.box(i * 112, -75.0, -j, 32.0, 14.0, 30.0, rubber, 4.26)
        p.box(i * 145.0, 0, -75.0, 8.0, 120.0, 135.0, egray, 2.13)
    p.box(0, 0, -78.0, 299.0, 136.0, 146.0, ivor, 7.24)
    p.box(0, 0, -14.91, 300.0, 137.0, 3.17, slate, 1.34)
    p.box(0, 0, -6.13, 301.0, 138.04, 12.33, ivor, 4.53)
    p.box(0, 0, 0.568, 288.44, 127.96, 1.64, frame, 0.813)
    q = p.shift(0, 0, 1.44)
    q.bolts(136.69, 57.21, 2.06, 0, m=nickel, raised=0.39, drive="cross")
    q.label("M I L L I", -110.0, 52.61, 0.068, 7.04, paper, True)
    q.label("4W   •   CONTACT  MONITOR", -19.1, 52.46, 0.071, 5.39, paper, True)
    q.label("KCM    04", 106.6, 52.67, 0.078, 5.53, ivory, True)
    q.line(-128.0, 44.56, 129.0, 44.56, 0.103, 0.59, oxide)
    for k in (-1, 1):
        v = p.shift(149.68 * k, -1.0, -87.0, bank=k * 90)
        for j in range(23):
            v.box(0, 3.99 * (j - 11), 0.049, 76.46, 2.11, 0.54, jet, 0.26)
        v.disc(0, 55.4, 0.35, 4.37, 1.01, smoke, 0.297)
        v.bolt(0, 55.4, 0.91, 2.84, steel, 0.315, "cross")
        top = p.shift(0, 68.0, -83.0, tilt=-90)
        top.box(k * 128.0, 0, 0.416, 29.64, 130.73, 1.36, ivor, 0.564)
        for y in range(25):
            top.box(k * 128.0, y * 4.37 - 52.44, 1.14, 21.19, 1.67, 0.46, oxide, 0.215)
    serial(top, 67.22, -20.13, 0.234, 58.61, 14.39, "4W   /   LAB    E-004")
    plate(
        top,
        -55.0,
        16.0,
        0.318,
        91.97,
        31.04,
        "MILLI    •    LOW  LEVEL",
        "CONTACT   MONITOR    /    FOUR  WIRE",
        ivory,
        jet,
    )
    # The lead goes up to the service rail, clear of both rear edges of the worktop.
    rear = p.shift(96, -22, -151.0, bank=180)
    rear.box(0, 0, 0.35, 39.36, 28.78, 2.44, slate, 0.94)
    rear.box(0, 0, 7.93, 29.27, 21.37, 14.92, black, 2.42)
    rear.disc(0, 0, 19.41, 7.71, 14.21, rubber, 1.21)
    for z in range(4):
        rear.sleeve(0, 0, 16.0 + 2.61 * z, 6.48, 8.26, 1.17, slate, 0.48)
    socket = p.shift(-142.0, 12.9, -345.0)
    socket.disc(0, 0, 9.11, 19.74, 24.89, black, 2.2)
    socket.disc(0, 0, 19.26, 18.86, 16.21, smoke, 3.34)
    socket.grip(0, 0, 14.59, 20.1, 9.74, egray, 51, 0.53)
    socket.disc(0, 0, 30.57, 8.19, 17.59, rubber, 1.39)
    for i in range(4):
        socket.disc(0, 0, 36.29 + i * 2.9, 8.46 - 0.66 * i, 1.84, slate, 0.88)
    socket.disc(0, 0, 43.79, 5.13, 10.81, rubber, 0.83)
    p.wire(
        [
            (96, -22, -176.0),
            (95, -22, -188.0),
            (72, -46, -211.0),
            (35, -72.91, -228.0),
            (-29.0, -77.32, -237.0),
            (-81.0, -76.69, -235.63),
            (-128, -57, -221.0),
            (-142, -19, -226.0),
            (-142, 11.89, -261.0),
            (-142.0, 12.9, -298.0),
        ],
        3.14,
        cable,
    )
    q.box(0, 2.27, 0.718, 152.36, 75.07, 1.55, jet, 0.742)
    q.box(0, 2.42, 1.51, 147.41, 70.86, 0.714, screen, 0.316)
    m = q.shift(0, 2.43, 1.97)
    m.box(0, 26.94, 0.074, 143.0, 11.04, 0.118, steelblue, 0.056)
    m.label("CONTINUITY    /    4-WIRE", -26.64, 26.91, 0.16, 4.11, typeface, True)
    m.label("CONTACT", 48.62, 26.94, 0.161, 4.03, cyan, True)
    m.line(-68, -4.88, 68, -4.88, 0.081, 0.267, oxide)
    m.line(0, -29.45, 0, 18.32, 0.072, 0.227, oxide)
    for i, key in enumerate(("high", "low")):
        s = 1 - 2 * i
        shade = redmat if not i else black
        ink = lemon if not i else cyan
        for j, branch in enumerate(("source", "sense")):
            path = key + "/" + branch
            y = 8.23 - 25.36 * j
            x = 35.1 * s
            m.label(
                ("HI" if i == 0 else "LO") + ("    I" if not j else "   V"),
                x - 20.9,
                y,
                0.133,
                5.22,
                ink,
                True,
            )
            m.disc(x - 5.16, y, 0.126, 2.19, 0.104, egray, 0.041)
            m.sleeve(x - 5.16, y, 0.172, 2.42, 2.7, 0.106, oxide, 0.027)
            states = [d[path] > 0.025 for d in r.readings]
            for live in (False, True):
                o = m.label(
                    "ON" if live else "OPEN",
                    x + 13.12,
                    y,
                    0.166,
                    6.67,
                    glow if live else ivory,
                    True,
                )
                o["kelvin_path"] = path
                o["closed"] = int(live)
                show(r, o, [bool(v) == live for v in states])
            color = glow
            lamp = m.disc(x - 5.16, y, 0.213, 2.16, 0.041, color, 0.018, n=36)
            lamp["contact_lamp"] = path
            show(r, lamp, states)
            # Four independent banana leads, gathered into two shielded pairs.
            u = s * 106.0
            v = 19.0 - 34.0 * j
            q.disc(u, v, 0.233, 11.28, 0.906, jet, 0.37)
            q.disc(u, v, 2.65, 10.14, 4.72, shade, 0.78)
            q.sleeve(u, v, 5.04, 6.19, 9.91, 1.026, ivor, 0.221)
            q.disc(u, v, 9.63, 7.04, 10.21, shade, 0.753)
            q.grip(u, v, 16.43, 6.32, 10.51, shade, 41, 0.23)
            q.disc(u, v, 21.93, 5.13, 5.71, shade, 0.72)
            for z in range(4):
                q.disc(u, v, 25.36 + z * 1.79, 4.63 - 0.37 * z, 1.22, shade, 0.38)
            q.disc(u, v, 29.39, 3.01, 9.84, rubber, 0.45)
            q.sleeve(u, v, 20.69, 4.94, 6.49, 2.68, nickel if not j else lemon, 0.26)
            q.label("FORCE" if not j else "SENSE", s * 127.23, v, 0.086, 3.46, paper, True)
            q.label(
                ("H" if not i else "L") + (" I" if not j else " V"),
                u,
                v - 13.63,
                0.09,
                3.13,
                paper,
                True,
            )
            q.wire(
                [
                    (u, v, 33.62),
                    (u, v, 40.17),
                    (u + s * 5.36, v * 0.92, 53.17),
                    (s * 128, v * 0.61 - 2.31, 66.0),
                    (s * 149.0, -6.81 + (-3.8 if j else 3.8), 89.21),
                    (s * 166.0, -7.1 + (-1.67 if j else 1.67), 110.48),
                    (s * 166, -7.03, 123.67),
                ],
                1.462,
                wine if not i else cable,
            )
        q.label("HIGH" if not i else "LOW", s * 105.21, 36.64, 0.085, 4.58, ink, True)
    q.box(
        0,
        2.22,
        2.86,
        147.51,
        70.81,
        0.511,
        crystal("KCM display", "FFFFFF", 1, 0, 1.18, 0.029),
        0.246,
    )
    for i, txt in enumerate(("AUTO", "CONTACT", "LIMIT", "HOLD", "STORE", "SETUP")):
        smallkey(
            q,
            -67.0 + i * 26.0,
            -47.88,
            0.129,
            22.28,
            10.06,
            txt,
            teal if i == 1 else keys,
            paper if i == 1 else jet,
        )
    q.disc(-122.0, -46.0, 0.318, 8.42, 0.922, jet, 0.44)
    q.disc(-122.0, -46.0, 1.22, 6.91, 2.45, smoke, 0.63)
    q.sleeve(-122.0, -46.0, 2.52, 4.16, 4.82, 0.156, glow, 0.069, n=41, a=122, span=298)
    q.line(-122.0, -45.8, -122.0, -40.86, 2.64, 0.74, glow, 0.049)
    q.label("ISOLATED    /    DC", 107.0, -46.0, 0.064, 3.59, silver, True)


def carrier(r, key, s, clad):
    n = key + "/"
    retouch(
        r,
        [
            (n + "pin", hard, 0.22),
            (n + "base", egray, 2.13),
            (n + "gland", clad, 0.45),
            (n + "post", hard, 0.423),
            (n + "terminal", nickel, 0.076),
            (n + "adjacent", silver, 0.141),
            (n + "strip", copper, 0.594),
            (n + "insulator", slate, 0.58),
        ],
    )
    q = face(r, n + "strip")
    q.line(2.73 * s, -13.15, 15.69 * s, -13.15, 0.041, 0.61, brass)
    for y in (-11.52, 11.52):
        q.bolt(-7.81 * s, y, 0, 2.42, hard, 0.38)
    q = Plane(r, n + "insulator")
    q.sleeve(0, 0, -2.39, 8.43, 9.08, 1.32, clad, 0.22)
    q.sleeve(0, 0, 3.24, 5.11, 7.34, 0.72, clad, 0.139)
    q.sleeve(0, 0, 3.38, 2.51, 3.78, 0.381, brass, 0.071)
    q = face(r, n + "adjacent")
    q.sleeve(0, 0, -25.31, 2.49, 4.11, 5.94, egray, 0.35)
    q.box(0, 0, 0.011, 3.66, 0.68, 0.064, oxide, 0.024, theta=19.1)
    q = face(r, n + "base")
    q.bolts(18.71, 21.13, 2.19, 0, raised=0.344)
    q.line(-14.86, 19.81, 14.86, 19.81, 0.063, 0.731, clad if s > 0 else ivory)
    q.label("HIGH" if s > 0 else "LOW", 0, -19.71, 0.064, 4.51, paper, True)
    for j in (-1, 1):
        o = n + "saddle" + str(j)
        radius(r, o, 0.672)
        q = face(r, o, "front" if j < 0 else "rear")
        q.box(0, -10.19, 0.32, 12.76, 12.21, 0.671, clad, 0.248)
        q.label("HI" if s > 0 else "LO", 0, -10.17, 0.711, 4.44, paper, True)
        q.bolt(0, 1.53, 0.12, 1.74, hard, 0.27)
        q.line(-4.87, 10.24, 4.87, 10.24, 0.037, 0.52, silver)
    p = Plane(r, n + "post")
    p.sleeve(0, 0, -29.33, 4.96, 10.32, 5.11, steelblue, 0.827)
    p.sleeve(0, 0, -24.71, 4.92, 8.21, 4.31, oxide, 0.538, n=6)
    p.sleeve(0, 0, 29.97, 4.85, 6.54, 4.01, resin, 0.423)
    q = face(r, n + "gland")
    q.box(0, 0.11, 1.12, 7.31, 12.32, 4.12, clad, 1.14)
    q.bolts(4.76, 1.84, 1.05, 0.01, m=hard, drive="slot", raised=0.19)
    q = Plane(r, n + "gland", "rear")
    q.disc(0, 1.48, 6.92, 3.88, 6.31, clad, 0.46)
    for i in range(3):
        q.disc(0, 1.51, 8.71 + 1.52 * i, 3.91 - 0.24 * i, 0.875, slate, 0.22)
    # The flex origin is inside the crimp at 11 mm along the cross-pin.
    q = Plane(r, n + "pin", "rear")
    q.sleeve(0, 0, 11.37, 3.12, 4.06, 2.69, resin, 0.157)
    q.sleeve(0, 0, 13.24, 2.78, 3.71, 1.71, clad, 0.17)
    q = face(r, n + "cap-1", "front")
    q.sleeve(0, 0, -0.64, 2.79, 3.54, 1.11, oxide, 0.16)
    q.bolt(0, 0, -0.12, 2.22, hard, 0.14, drive="cross")
    # A torsion spring wraps the free central length of the common pin.
    q = Plane(r, n + "pin", "rear")
    turns = np.linspace(-0.92, pi * 9.3, 126)
    q.wire(
        [(4.34 * cos(a), 4.34 * sin(a), 3.08 * a / (pi * 9.3) - 1.39) for a in turns], 0.271, hard
    )
    for j, leg in enumerate(("source", "sense")):
        tag = n + leg + "/"
        sign = 1 - 2 * j
        retouch(
            r,
            [
                (tag + "grip", clad, 0.93),
                (tag + "lower", clad, 0.548),
                (tag + "jaw", egray, 0.32),
                (tag + "lug", matte, 0.473),
                (tag + "eyelet", brass, 0.161),
            ],
        )
        for i in (-1, 1):
            recolor(r, tag + "contact" + str(i), gold)
            # The electrically active stamping remains unmodified at the contact edge.
        q = part_face(r, tag + "grip", "front", 7.0)
        q.label(
            ("I" if j == 0 else "V") + ("+" if s > 0 else "–"), 0, 4.62, 0.037, 3.03, paper, True
        )
        q.line(-1.71, 1.79, 1.71, 1.79, 0.016, 0.319, lemon if j else paper)
        q.label("FORCE" if j == 0 else "SENSE", 0, -3.78, 0.033, 1.83, paper, True, 90)
        q = part_face(r, tag + "grip", "rear", 7.0)
        q.label("MILLI", 0, -0.04, 0.022, 2.36, ivory, True, 90)
        q = part_face(r, tag + "grip", "top", 10.0)
        q.line(-1.43, 4.21, 1.43, 4.21, 0.017, 0.371, paper)
        q.label("I" if j == 0 else "V", 0, -1.47, 0.021, 3.12, ivory, True)
        q = part_face(r, tag + "lug", "front", 5.5)
        q.bolt(0, 2.37, 0.019, 1.38, hard, 0.187)
        q.line(0, -3.58, 0, -0.61, 0.026, 0.49, oxide)
        q = part_face(r, tag + "lower", "front", 5)
        q.box(0, 0.44, 0.059, 1.61, 7.21, 0.312, brass, 0.154)
        q = part_face(r, tag + "jaw", "front", 4.4)
        q.bolt(0, 0.08, 0.067, 1.21, nickel, 0.163, "slot")
        q = part_face(r, tag + "jaw", "base", 5.0)
        q.line(0, -2.1, 0, 2.1, 0.019, 0.82, lemon if j else clad)
        # Stacked cheeks are separate stampings. Their through holes share a pivot.
        q = Plane(r, tag + "lug", "front", pos(r, n + "pin"))
        q.sleeve(0, 0, -sign * 4.0, 3.86, 5.07, 3.79, slate, 0.186)
        q.sleeve(0, 0, -sign * 6.04, 3.81, 4.84, 0.348, brass, 0.074)
        q.sleeve(0, 0, -sign * 5.36, 4.74, 5.12, 0.33, clad, 0.088)
        q.box(sign * 3.42, 3.47, -sign * 3.96, 2.46, 3.71, 3.72, matte, 0.541, theta=-27 * sign)
        q.box(sign * 3.52, -3.19, -sign * 3.96, 2.29, 3.27, 3.58, clad, 0.51, theta=19 * sign)


def clips(r):
    panel(r)
    plateboard(r, "rubber/mat", "KELVIN    /    4 WIRE", "CURRENT   +   SENSE   •   Ø 5 mm")
    retouch(r, [("jig", matte, 1.79), ("resistance", oxide, 1.46)])
    p = face(r, "jig")
    p.bolts(87.44, 37.35, 2.26, 0, raised=0.49)
    p.label("KELVIN    •    5.0 mm", 0, -34.41, 0.067, 4.13, paper, True)
    p.label("CONTACT    /    4W", 0, 35.25, 0.061, 3.86, paper, True)
    q = face(r, "resistance")
    q.bolts(26.21, 15.87, 1.91, 0, m=steel, raised=0.277)
    q.box(0, 0, 0.391, 55.22, 24.21, 0.897, ceram, 0.38)
    for i in (-1, 1):
        q.box(23.51 * i, 0, 1.0, 7.12, 23.11, 1.78, copper, 0.577)
        for j in (-1, 1):
            q.bolt(i * 23.43, j * 7.88, 1.94, 1.52, hard, 0.44)
        p.label("HI" if i > 0 else "LO", 65.0 * i, -32.19, 0.079, 5.21, ivory, True)
    q.label("M I L L I", 0, 4.31, 0.923, 4.86, matte, True)
    q.label("4W   /    SHUNT", 0, -4.21, 0.93, 3.34, jet, True)
    for k, s, m in (("high", 1, redmat), ("low", -1, smoke)):
        carrier(r, k, s, m)
    parts_cabinet(
        r,
        (729.0, 375.0, 0.0),
        7.18,
        [
            ("KELVIN", "LUG", "4 mm PLUG", "CLIPS"),
            ("100 mΩ", "1 Ω", "10 Ω", "100 Ω"),
            ("TERMINAL", "SLEEVE", "JUMPERS", "SHUNT"),
        ],
    )
