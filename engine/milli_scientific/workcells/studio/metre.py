"""Metre bridge with a centre-zero moving-coil detector and a sprung jockey."""

from math import radians, cos, sin, pi
import numpy as np
from .machining import Plane, face, recolor, hide, radius, pos
from .atelier import mat, rgb, coat, paper, ivory, steel, rubber, black, cable, led, amber, void, al
from .surfaces import (
    jet,
    hard,
    gold,
    brass,
    nickel,
    bronze,
    ivor,
    resin,
    matte,
    ceram,
    oxide,
    steelblue,
    silver,
    leaf,
    wine,
    sea,
    crystal,
)
from .tooling import plate, serial
from .electronics import copper, teal, redmat, smoke, egray, binding, dialknob
from .dimensions import retouch
from .edition import show
from .reference_sets import casewood
from .oscilloscope import glow

phenol = coat(mat("Bakelite / brown", "2A1715", 0.102, 0.392, 49), 0.63, 0.25)
card = mat("Scale card / vellum", "E7DBBE", 0.016, 0.534, 67)
off = mat("Off · neon lens", "303D31", 0.094, 0.342)
sero = mat("Closed indicator", "88FA7D", 0.04, 0.298, light=2.26)
window = crystal("Instrument glass · neutral", "FFFEFA", 1.0, 0.0, 1.16, 0.021)


def walnut():
    m = casewood()
    m.name = "Hand finish / hardwood bridge"
    # The main plank's longitudinal grain runs along bench Y.
    for node in m.node_tree.nodes:
        if node.type == "VECT_MATH" and node.operation == "MULTIPLY":
            node.inputs[1].default_value = (4.07, 0.22, 15.6)
        if node.type == "VALTORGB":
            for k, v in zip(node.color_ramp.elements, ("431D14", "854425", "B97247")):
                k.color = rgb(v)
    return m


def meter(r):
    retouch(
        r,
        [
            ("bakelite", phenol, 3.17),
            ("skid", rubber, 1.32),
            ("rim", hard, 1.22),
            ("dial", card, 0.33),
            ("zero", brass, 0.287),
            ("cover", window, 0.446),
            ("pointer", wine, 0.182),
            ("tail", matte, 0.208),
        ],
    )
    hide(r, "bezel/")
    q = Plane(r, "bezel/00", origin=pos(r, "zero") + [0.0, 0.0, 1.0])
    q.sleeve(0, 0, 0, 63.0, 67.0, 9.0, phenol, 0.581, n=152)
    q.sleeve(0, 0, 4.22, 63.44, 65.83, 0.764, brass, 0.171, n=152)
    q.sleeve(0, 0, 4.63, 63.87, 65.41, 0.154, hard, 0.068, n=152)
    q.sleeve(0, 0, 2.18, 66.81, 67.03, 0.922, oxide, 0.092, n=152)
    q = Plane(r, "bakelite")
    q.sleeve(0, 0, 23.06, 66.53, 67.54, 1.41, brass, 0.234, n=132)
    q.sleeve(0, 0, -25.61, 66.46, 67.81, 2.14, oxide, 0.453, n=132)
    p = face(r, "dial")
    for sign in (-1, 1):
        p.bolt(49.42 * sign, -6.29, 0, 2.23, hard, 0.313, "slot")
        p.bolt(23.33 * sign, -47.31, 0, 1.68, oxide, 0.236, "slot")
    for j in range(-10, 11):
        recolor(r, "rule/" + str(j), jet if j else wine)
        v = p.shift(a=3.2 * j)
        if not j % 5:
            v.label(str(abs(j)), 0, 44.25, 0.071, 4.74, jet if j else wine, True)
        if j != -10:
            for t in (0.25, 0.5, 0.75):
                v = p.shift(a=3.2 * (j - 1 + t))
                v.line(0, 54.14 if t == 0.5 else 55.37, 0, 57.0, 0.059, 0.263, jet)
    p.sleeve(0, 0, 0.011, 57.33, 57.68, 0.034, jet, 0.014, n=140, a=57.0, span=66.0)
    p.sleeve(0, 0, 0.037, 35.46, 39.86, 0.068, hard, 0.027, n=140, a=57.0, span=66.0)
    p.sleeve(0, 0, 0.039, 35.08, 35.37, 0.04, oxide, 0.018, n=140, a=57.0, span=66.0)
    p.label("–", 35.44, 36.14, 0.044, 6.48, jet, True)
    p.label("+", -35.44, 36.14, 0.044, 6.48, wine, True)
    p.label("0", 0, 27.18, 0.056, 4.16, oxide, True)
    for side in (-1, 1):
        p.line(14.66 * side, 17.71, 42.38 * side, 17.71, 0.031, 0.237, oxide)
    p.label("G", -35.71, 7.19, 0.035, 8.86, jet, True)
    p.label("DC", 35.66, 6.91, 0.043, 5.02, jet, True)
    p.label("M I L L I", 0, -19.46, 0.035, 5.27, jet, True)
    p.label("GALVANOMETER", 0, -27.81, 0.057, 5.11, jet, True)
    p.label("CENTRE   ZERO    /    10 – 0 – 10", 0, -34.13, 0.051, 2.813, jet)
    p.box(0, -46.18, 0.068, 31.92, 13.18, 0.118, steelblue, 0.05)
    p.label("CONTACT", 0, -43.57, 0.173, 3.02, paper, True)
    states = [m["touch"] > 0.015 for m in r.readings]
    for closed in (0, 1):
        t = p.label(
            "CLOSED" if closed else "OPEN", 0, -48.62, 0.189, 4.33, sero if closed else ivory, True
        )
        t["bridge_closed"] = closed
        show(r, t, [int(q) == closed for q in states])
    a = face(r, "zero")
    a.disc(0, 0, 0.073, 4.06, 0.537, matte, 0.092)
    a.disc(0, 0, 0.518, 2.93, 0.482, nickel, 0.182)
    a.line(-2.21, 0.022, 2.21, 0.022, 0.797, 0.642, void, 0.096)
    # The pointer itself is the solver's body. Keep all decorations off its arc.
    p = face(r, "pointer")
    p.line(0, -20.78, 0, 20.98, 0.033, 0.374, redmat, 0.069)
    q = Plane(r, "bakelite", "front")
    q.box(0, 0, -2.41, 52.11, 29.71, 7.5, phenol, 3.18)
    plate(q, 0, 0.35, 1.37, 46.51, 21.43, "MOVING  COIL", "MILLI    •    G 19", brass, jet)
    # A pair of binding posts in a bolted phenolic wing on the left side.
    p = Plane(r, None, "top", (173.0, 263.0, 0.0))
    p.box(-3.0, 0, 10.86, 29.61, 64.19, 21.72, phenol, 3.41)
    for j in (-1, 1):
        u, v = -7.24, 14.78 * j
        binding(p, u, v, 21.73, redmat if j < 0 else black)
        p.disc(u, v, 30.47, 3.43, 2.38, hard, 0.32)
        p.disc(u, v, 33.73, 4.47, 8.61, redmat if j < 0 else black, 0.547)


def scale(r):
    wood = walnut()
    retouch(
        r,
        [
            ("mahogany", wood, 2.83),
            ("ruler", card, 0.344),
            ("wire", nickel, 0.014),
            ("bus", copper, 0.297),
            ("guide", hard, 0.692),
            ("end-1 end1", matte, 0.94),
        ],
    )
    p = face(r, "mahogany")
    p.box(0, -54, 0.032, 1071.0, 1.33, 0.174, brass, 0.082)
    p.box(0, 54, 0.043, 1071.0, 1.41, 0.173, brass, 0.081)
    for j in (-1, 1):
        p.line(-536.0, 57.09 * j, 536.0, 57.09 * j, 0.043, 0.586, jet)
        for v in (-51.09, 51.09):
            p.bolt(j * 538.0, v, -0.118, 2.94, brass, 0.253, "slot")
        plate(
            p,
            343.11 * j,
            40.0,
            0.066,
            137.5,
            18.04,
            "RATIO  ARM   /   A" if j > 0 else "RATIO  ARM   /   B",
            "SLIDE   CONTACT      •      1 000  mm",
            phenol,
            ivory,
        )
        p.box(544.76 * j, 0, -9.01, 7.18, 125.01, 18.23, phenol, 2.72)
        q = face(r, "end" + str(j))
        q.bolt(0, 0, 0.02, 2.61, hard, 0.36)
        q.line(-5.71, 8.31, 5.71, 8.31, 0.042, 0.563, brass)
    p = face(r, "mahogany", "front")
    plate(
        p,
        0,
        0,
        0.01,
        181.26,
        18.08,
        "METRE   BRIDGE    /    S19",
        "MILLI     •     ELECTRICAL   MEASUREMENTS",
        brass,
        jet,
    )
    for i in (-1, 1):
        for j in range(3):
            p.bolt(i * (149.0 + 183.5 * j), 0, -0.12, 2.31, brass, 0.312, "slot")
        p.line(i * 107.0, 0, i * 501.0, 0, 0.052, 0.582, bronze)
    q = face(r, "ruler")
    # Position is y + 500. Seen from the arm, the zero end is on the right.
    q.ruler(
        -500.0,
        500.0,
        13.34,
        0.063,
        step=1,
        major=10,
        mid=5,
        h=(-4.01, -5.83, -8.56),
        m=jet,
        width=0.179,
        labels=lambda j: str(100 - j // 10),
        size=3.72,
    )
    q.line(-500.0, 13.43, 500.0, 13.43, 0.063, 0.251, jet)
    q.line(-500.0, -3.63, 500.0, -3.63, 0.059, 0.217, oxide)
    for j in range(11):
        x = 500.0 - 100.0 * j
        q.line(x, -3.66, x, -6.41, 0.071, 0.38, wine)
        if j not in (0, 10):
            q.label(str(100 * j), x, -9.31, 0.081, 3.79, wine, True)
    for sg in (-1, 1):
        q.label("cm", 463.0 * sg, -8.86, 0.069, 4.03, jet, True)
        q.label("mm", 430.0 * sg, -8.86, 0.073, 3.29, wine, True)
        for i in range(4):
            q.bolt((490 - 122 * i) * sg, -9.16, -0.12, 1.61, hard, 0.173, "slot")
    q = face(r, "guide")
    q.line(-188.0, 2.71, 188.0, 2.71, 0.063, 0.634, oxide)
    q.line(-188.0, -2.71, 188.0, -2.71, 0.063, 0.634, oxide)
    for k in range(21):
        q.bolt(18.1 * (k - 10), 0, -0.19, 1.05, matte, 0.142)
    for k in range(9):
        q = face(r, "bus")
        q.bolt(-488.0 + 122.0 * k, 0.6, -0.19, 1.53, bronze, 0.174, "slot")
    for s in (-1, 1):
        n = "solder" + str(s)
        recolor(r, n, brass)
        q = face(r, n)
        q.box(0, -2.41, 0.134, 12.11, 4.76, 0.792, phenol, 0.333)
        q.bolt(0, -11.0, 0.013, 3.21, hard, 0.544, "slot")
        q.bolt(0, 11.06, 0.013, 3.19, bronze, 0.683, "slot")
        for j, v in enumerate((290.0, 320.0, 341.0)):
            n = f"clamp{v}/{s}"
            radius(r, n, 0.481)
            p = Plane(r, n)
            p.disc(0, 0, -6.76, 8.44, 4.27, phenol, 0.34)
            p.sleeve(0, 0, -3.14, 5.72, 7.18, 3.27, brass, 0.313, n=6)
            p.sleeve(0, 0, 3.71, 5.85, 7.74, 1.76, nickel, 0.27)
            q = Plane(r, f"cap{v}/{s}")
            c = redmat if j != 1 else black
            q.grip(0, 0, 0, 7.09, 6.04, c, 53, 0.322)
            q.sleeve(0, 0, 4.01, 2.1, 3.87, 0.46, hard, 0.125)
            q.disc(0, 0, 4.12, 2.04, 0.12, void, 0.048)


def jockey(r):
    retouch(
        r,
        [
            ("carriage", matte, 0.74),
            ("link", brass, 0.63),
            ("handle", phenol, 2.14),
            ("button", phenol, 0.58),
            ("flange", brass, 0.56),
            ("tube", silver, 0.316),
            ("neck", hard, 0.056),
            ("stud", gold, 0),
        ],
    )
    q = face(r, "handle", "front")
    q.label("M I L L I", 0, 11.43, 0.044, 2.37, ivory, True)
    q.line(-5.26, 7.96, 5.26, 7.96, 0.056, 0.622, brass)
    q.label("J", 0, 0.83, 0.061, 8.02, ivory, True)
    for j in range(4):
        q.line(-4.06, -14.31 + j * 1.82, 4.06, -14.31 + j * 1.82, 0.06, 0.73, bronze)
    q = face(r, "button")
    q.sleeve(0, 0, -0.032, 4.79, 6.12, 0.263, brass, 0.059)
    q.disc(0, 0, 0.039, 4.44, 0.404, smoke, 0.17)
    q = Plane(r, "flange")
    q.grip(0, 0, 0.128, 9.21, 3.01, brass, 64, 0.24)
    q.sleeve(0, 0, 3.46, 5.47, 6.86, 2.36, phenol, 0.213)
    q = Plane(r, "tube")
    q.sleeve(0, 0, -8.07, 4.48, 4.76, 0.883, oxide, 0.121)
    q.sleeve(0, 0, -10.28, 0.66, 3.19, 1.14, hard, 0.201)
    q.sleeve(0, 0, -10.56, 0.63, 1.93, 1.19, brass, 0.161)
    q = Plane(r, "carriage")
    for i in (-1, 1):
        q.box(0, i * 7.88, -6.68, 24.06, 2.34, 6.42, egray, 1.02)
        q.box(0, i * 6.45, -7.19, 22.16, 0.459, 4.13, bronze, 0.17)
        q.bolt(i * 8.41, 0.38, 4.5, 1.74, nickel, 0.233, "slot")
    q = face(r, "link")
    q.bolt(0.016, 6.82, 0, 1.86, hard, 0.323)
    q.line(0, -11.38, 0, 1.78, 0.039, 0.39, wine)
    # Sliding electrical pickup: phosphor bronze spring foot on the parallel copper bus.
    t = Plane(r, "link", origin=pos(r, "link") + [-9.0, 0.0, 0.0])
    t.box(0, 0, -4.986, 5.76, 4.35, 3.77, phenol, 0.536)
    t.sleeve(0, 0, -8.21, 1.76, 2.14, 4.61, brass, 0.195)
    t.disc(0, 0, -11.68, 1.65, 5.75, nickel, 0.184)
    t.disc(0, 0, -14.411, 1.812, 1.176, bronze, 0.314)
    q = Plane(r, "link", origin=pos(r, "link") + [-25.0, 0.0, 0.0])
    # The vernier index is carried by the saddle, clear of the live slide wire.
    q.sleeve(0, 0, 0, 5.13, 7.42, 6.76, brass, 0.39)
    q.sleeve(0, 0, 3.13, 5.09, 6.36, 1.12, phenol, 0.164)
    q.sleeve(0, 0, 3.59, 5.13, 5.78, 0.348, oxide, 0.07)
    q.box(0, 9.29, -0.011, 5.52, 6.48, 5.84, brass, 0.357)
    q.box(0, -7.31, -1.98, 4.11, 3.68, 2.82, brass, 0.327)
    q.box(0, -9.16, -6.51, 4.11, 2.41, 10.87, brass, 0.281)
    q.box(0, -11.61, -11.21, 13.47, 5.77, 0.851, ivory, 0.243)
    q.line(0, -14.43, 0, -8.72, -10.724, 0.261, wine)
    q.line(-0.77, -12.72, 0, -14.31, -10.721, 0.339, wine)
    q.line(0.77, -12.72, 0, -14.31, -10.721, 0.339, wine)
    # The spring is inside a sliding two-piece shroud, attached separately
    # to the guide and to the plunging barrel. Allow for float in both directions.
    q.sleeve(0, 0, 7.32, 5.21, 5.68, 8.06, nickel, 0.138)
    q.sleeve(0, 0, 10.74, 5.21, 5.78, 0.601, oxide, 0.119)
    p = Plane(r, "flange")
    p.sleeve(0, 0, -7.43, 6.32, 7.33, 10.16, brass, 0.23)
    p.sleeve(0, 0, -11.86, 7.21, 7.59, 0.821, oxide, 0.117)


def supply(r):
    # A battery-fed 1 V bridge source with two ratio arms. Binding foils, links
    # and the zero detector stay independent from the measured jockey contact.
    q = Plane(r, None, "top", (0, 0, 0))

    def post(u, v, h, c, tag=None):
        p = q.shift(u, v, h)
        binding(p, 0, 0, 0.0, c)
        p.disc(0, 0, 9.41, 3.29, 3.14, hard, 0.381)
        p.disc(0, 0, 13.18, 5.21, 7.82, c, 0.741)
        p.grip(0, 0, 14.77, 5.31, 3.91, c, 32, 0.266)
        if tag:
            p.label(tag, 0, -13.43, 0.067, 4.66, ivory, True)

    p = q.shift(0, 578.0)
    for i in (-1, 1):
        for j in (-1, 1):
            p.disc(i * 162.0, j * 62.0, 2.76, 10.81, 5.52, rubber, 0.981)
    p.box(0, 0, 37.74, 384.0, 164.0, 65.21, phenol, 4.01)
    p.box(0, 0, 31.29, 385.0, 164.42, 1.24, bronze, 0.452)
    p.box(0, 0, 69.47, 386.0, 165.51, 8.05, jet, 3.82)
    p.box(0, 0, 73.41, 377.02, 158.36, 2.58, egray, 1.22)
    p = p.shift(w=74.71)
    p.bolts(181.68, 71.04, 2.89, 0, m=hard, raised=0.691, drive="slot")
    plate(
        p,
        -95.47,
        56.32,
        0.076,
        132.42,
        24.03,
        "RESISTANCE    BRIDGE",
        "RATIO   ARMS     /     1 V    EXCITATION",
        brass,
        jet,
    )
    serial(p, 129.15, 57.16, 0.12, 56.27, 13.41, "RATIO    /    19-0126")
    p.box(0, -9.33, 0.247, 14.24, 119.31, 0.45, phenol, 0.211)
    for i in (-1, 1):
        u = 91.83 * i
        p.label(
            "R   /    STANDARD" if i > 0 else "X   /    TEST", u, 25.61, 0.117, 5.91, paper, True
        )
        p.box(u, -2.62, 0.436, 129.31, 33.71, 0.96, matte, 0.46)
        for j in range(5):
            x = u + (j - 2) * 25.72
            p.box(x, -2.68, 3.64, 23.83, 27.24, 6.24, brass, 1.48)
            p.bolt(x, 5.71, 6.87, 2.28, nickel, 0.329, "slot")
            p.bolt(x, -11.22, 6.87, 2.28, nickel, 0.329, "slot")
        for j in range(4):
            x = u + (j - 1.5) * 25.72
            p.disc(x, -2.66, 7.76, 5.96, 2.94, phenol, 0.471)
            p.disc(x, -2.66, 13.6, 4.47, 9.78, bronze, 0.398)
            p.disc(x, -2.66, 21.48, 7.62, 10.5, phenol, 1.61)
            p.grip(x, -2.66, 21.56, 7.76, 7.41, phenol, 46, 0.29)
            p.disc(x, -2.66, 26.44, 4.43, 1.02, ivory, 0.244)
            p.label(chr(65 + j), x, -2.66, 26.994, 4.54, jet, True)
        for j in range(3):
            x = i * (46.12 + j * 47.79)
            post(
                x,
                535.0,
                74.71,
                (redmat if i > 0 else black) if j != 1 else teal,
                ("A" if i > 0 else "B") if j == 0 else "G" if j == 1 else ("+" if i > 0 else "–"),
            )
        p.line(u - 31.34, -28.1, u + 31.34, -28.1, 0.058, 0.341, ivory)
    p.box(34.71, 55.54, 0.251, 83.0, 25.6, 0.63, phenol, 0.27)
    p.label("1.000 V     DC", 34.61, 56.0, 0.648, 6.31, ivory, True)
    p.disc(86.6, 55.3, 1.04, 4.67, 2.1, jet, 0.482)
    p.disc(86.6, 55.3, 2.04, 3.2, 2.63, glow, 1.17)
    p = p.shift(0, -82.0, -34.43, tilt=90)
    plate(
        p,
        0,
        0,
        0.384,
        179.38,
        29.36,
        "M I L L I    /    1 V   BRIDGE",
        "STANDARD    •    COMPARISON    •    SLIDE  WIRE",
        brass,
        jet,
    )
    for i in (-1, 1):
        p.bolt(174.57 * i, 12.06, 0.41, 2.99, hard, 0.169, "slot")
        p.bolt(174.57 * i, -12.06, 0.41, 2.99, hard, 0.169, "slot")
        for j in range(14):
            p.box(i * (102.33 + 4.46 * j), 1.31, 0.571, 1.79, 16.14, 0.86, void, 0.423)
    # The long conductors lie outside the reach corridor. The two front terminals
    # at the detector use a separate pair, routed under the board's front lip.
    for i in (-1, 1):
        for j, yy in enumerate((320.0, 341.0)):
            x = i * 518.0
            u = i * (46.12 + 95.58 * j)
            c = (black if i < 0 else redmat) if j else teal
            q.disc(x, yy, 50.81, 4.13, 7.65, c, 0.89)
            q.disc(x, yy, 55.54, 3.87, 3.32, c, 0.961)
            q.wire(
                [
                    (u, 535.0, 90.14),
                    (u, 534.0, 102.31),
                    (u + i * 27.0, 497.0, 115.31),
                    (u + i * 71.0, 466.0, 73.26),
                    (i * (282.0 + 23.0 * j), 441.0 + 29.0 * j, 18.86),
                    (i * (386.0 + 29.0 * j), 423.0 + 28.0 * j, 8.23),
                    (i * (452.0 + 34.0 * j), 398.0 + 27.0 * j, 25.45),
                    (i * (494.0 + 28.0 * j), 364.0 + 13.0 * j, 61.75),
                    (x, yy, 68.21),
                    (x, yy, 55.21),
                ],
                1.73,
                c,
            )
    q.disc(-518.0, 290.0, 50.72, 4.04, 7.88, redmat, 0.647)
    q.sleeve(-518.0, 290.0, 53.74, 3.61, 5.13, 1.52, brass, 0.211)
    q.wire(
        [
            (-270.24, 158.22, 36.44),
            (-272.0, 147.0, 42.0),
            (-282.0, 144.0, 40.0),
            (-298.0, 169.0, 22.0),
            (-322.0, 206.0, 9.47),
            (-351.0, 222.0, 6.47),
            (-421.0, 233.33, 4.26),
            (-467.8, 231.0, 5.41),
            (-514.0, 247.4, 22.0),
            (-517.0, 270.0, 61.0),
            (-518.0, 286.0, 62.0),
            (-518.0, 290.0, 53.0),
        ],
        1.62,
        wine,
    )
    # The second detector path enters the foil bus through a recessed front socket.
    p = face(r, "mahogany", "front")
    p.disc(-298.0, 0, 1.11, 6.91, 2.32, phenol, 0.394)
    p.disc(-298.0, 0, 4.93, 4.93, 6.52, black, 0.391)
    p.grip(-298.0, 0, 8.11, 4.48, 5.71, resin, 48, 0.298)
    q.wire(
        [
            (-270.24, 187.78, 36.16),
            (-274.0, 207.0, 40.11),
            (-281.0, 221.0, 11.73),
            (-290.0, 231.0, 6.81),
            (-298.0, 243.0, 10.76),
            (-298.0, 248.0, 11.0),
        ],
        1.63,
        cable,
    )
    # Bring the joined resistor centre to the red post of the null detector.
    q.wire(
        [
            (-518.0, 290.0, 52.0),
            (-534.0, 290.0, 52.0),
            (-567.0, 308.0, 41.81),
            (-574.0, 353.0, 14.11),
            (-546.0, 424.0, 6.0),
            (-472.0, 473.0, 6.75),
            (-343.0, 483.44, 9.57),
            (-279.0, 488.12, 15.83),
            (-221.17, 492.56, 47.18),
            (-160.0, 503.41, 118.42),
            (-121.0, 518.0, 127.9),
            (-94.0, 534.0, 112.45),
            (-93.91, 535.0, 94.15),
        ],
        1.551,
        wine,
    )
    for n in (-1, 1):
        u = 93.91 * n
        q.disc(u, 535.0, 92.53, 4.67, 5.13, teal, 0.52)
    q.wire(
        [
            (-93.91, 535.0, 91.12),
            (-77.0, 527.0, 99.86),
            (-54.0, 505.0, 103.0),
            (0.0, 484.0, 104.0),
            (59.0, 505.0, 106.0),
            (86.0, 529.0, 105.0),
            (93.91, 535.0, 94.42),
        ],
        1.72,
        teal,
    )


def metre(r):
    meter(r)
    scale(r)
    jockey(r)
    supply(r)
