"""Optical rail, dual aperture compartment, spring brake and analyzer."""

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


def compartment(r):
    # Separate A and B channels, with a common removable instrument cover.
    n = "s02-chamber"
    p = face(r, n)
    radius(r, n, 1.86)
    p.bolts(103.6, 75.27, 2.43)
    for i in (-1, 1):
        p.box(106 * i, 0, 6.4, 5.62, 139.0, 12.8, black, 0.67)
        p.box(106 * i, 0, 13.04, 4.1, 132, 0.58, steelblue, 0.21)
        for v in (-62, 62):
            p.bolt(106 * i, v, 13.31, 1.22)
        p.box(99 * i, 0, 1.2, 1.91, 118, 2.4, jet, 0.61)
        p.box(95 * i, -7, 0.428, 0.22, 109, 0.83, silver, 0.08)
        # Edge lettering and two reference stops on each rail.
        for side in (-1, 1):
            u = i * 56 + side * 19
            for y in (-41, 41):
                p.bolt(u, y, 5, 1.46, m=oxide, drive="cross")
        p.shift(i * 85, -2, 0.06, 90).ruler(
            -42, 42, 0, 0, step=2, major=5, mid=2, h=(1.04, 1.36, 1.94), m=hard, width=0.089
        )
    # Upright moulded bezels with parting seam and locks. The entire optical volume is open.
    q = face(r, "s02-flange421", "front")
    q.box(0, -8.2, 0.31, 215, 1.26, 0.62, matte, 0.17)
    q.box(0, 10.8, 0.115, 214, 0.53, 0.23, silver, 0.074)
    q.bolts(102.7, 8.1, 1.64, m=hard, drive="cross")
    q.label("M I L L I", 0, 5.05, 0.14, 4.55, jet, True)
    q.label("SOLID  •  2 CH", 0, -0.22, 0.133, 3.43, jet, fit=27.0)
    q.label("S02     /     T", 0, -4.41, 0.14, 2.37, pine, True)
    for k, u, label, color in [
        ("sample", 56, "SAMPLE", peach),
        ("reference", -56, "REFERENCE", azure),
    ]:
        m = 1 if u > 0 else -1
        q.box(u, 1.3, 0.14, 64, 13, 0.28, pine, 0.13)
        q.box(u - 27, 1.3, 0.32, 9.2, 10.96, 0.14, color, 0.06)
        q.label("A" if m == 1 else "B", u - 27, 1.31, 0.427, 6.99, paper, True)
        q.label(label, u + 3.0, 1.36, 0.33, 6.81, paper, True, fit=49)
        q.box(u, -11.82, 0.236, 58, 2.13, 0.52, rubber, 0.21)
        q.box(u, -11.82, 0.553, 38, 0.65, 0.235, oxide, 0.11)
        # Double knife-edge mask, mounting feet and the two spring cartridges.
        for j in (-1, 1):
            fixed = k + "/wall" + str(j)
            end = face(r, fixed)
            end.box(0, 0, 0.12, 76, 11.9, 0.27, matte, 0.115)
            plate(
                end,
                0,
                0.43,
                0.295,
                44,
                7.26,
                "A   /   SAMPLE" if m == 1 else "B   /   REFERENCE",
                surface=steelblue,
                ink=paper,
                riveted=False,
            )
            for i in (-31.0, 31.0):
                end.bolt(i, 0, 0.28, 1.88)
            window = face(r, k + "/window" + str(j), "front" if j == 1 else "rear")
            window.sleeve(0, 0, -1.09, 10.72, 14.45, 2.5, matte, 0.205)
            window.sleeve(0, 0, 0.34, 9.94, 13.56, 0.6, steelblue, 0.126)
            window.sleeve(0, 0, 0.726, 10.27, 11.66, 0.34, jet, 0.049)
            for dx in (-12.32, 12.32):
                window.box(dx, 0, 0.665, 1.8, 1.28, 0.095, void, 0.041)
            for dx in (-1, 1):
                p.disc(u + 19 * j, dx * 44.0, 5.2, 1.8, 0.3, steel, 0.061)
            side = "left" if j == -1 else "right"
            end = face(r, k + "/guide-" + side)
            for dy in (-4, 4):
                end.bolt(0, dy, 0.015, 1.26, hard, 0.16, "slot")
            base = face(r, k + "/base")
            for b in (-1, 1):
                base.bolt(j * 25.0, b * 10.0, 0.02, 1.98)
            # Small steel shoulder bolts are coaxial with each floating brass roller.
            for a in (-1, 1):
                t = k + f"/leaf{j}{a}"
                f = face(r, t, "right" if j == -1 else "left")
                f.disc(0, 0, 0.10, 0.811, 0.19, hard, 0.09, n=24)
                f.disc(0, 0, 0.243, 0.35, 0.095, void, 0, n=6)
        for a in (-1, 1):
            p.box(u + a * 12.6, 25.0, 6.98, 3.48, 1.12, 14.0, matte, 0.17)
            p.box(u + a * 12.6, 25.0, 0.61, 7, 6.8, 1.18, matte, 0.116)
        # Exposed carrier sides are deliberately clear of the glass, wedge and guides.
        radius(r, k + "/grip", 1.12)
        radius(r, k + "/upper", 0.49)
        radius(r, k + "/lower", 0.35)
        for j in ("front", "rear"):
            t = face(r, k + "/grip", j)
            t.box(0, -2.4, 0.064, 12.32, 10.98, 0.122, coal, 0.052)
            t.label("A" if m == 1 else "B", 0, -1.21, 0.143, 7.94, paper, True)
            t.label("SOLID", 0, -5.95, 0.141, 2.36, color, True)
            top = face(r, k + "/upper", j)
            top.label(
                "MILLI   /   02" + ("A" if m > 0 else "B"), 0, 0.18, 0.035, 2.27, paper, fit=19
            )
            top.line(-11.9, -2.77, 11.9, -2.77, 0.02, 0.33, color)
            for x in (-11.48, 11.48):
                top.disc(x, 0.38, 0.09, 0.704, 0.165, steel, 0.041)
    # Spectrometer coupling at rear of removable cassette.
    p.box(0, 98, 10.74, 187, 30, 35, ivor, 2.15)
    p.box(0, 81.7, 11, 183, 1.85, 32, steelblue, 0.48)
    p.box(0, 73.9, 13, 182, 13.92, 26, black, 1.42)
    p.box(0, 98, 28.69, 183, 27.17, 0.88, silver, 0.37)
    for u in (-55, 55):
        for k in range(-8, 9):
            p.box(u + k * 2.86, 98.9, 29.18, 1.45, 18, 0.117, jet, 0.05)
    plate(p, 0, 98, 29.16, 48, 17.9, "T  /  DUAL BEAM", "OPTICAL  COUPLER", pine)
    for sign in (-1, 1):
        for v in (89, 107):
            p.bolt(86 * sign, v, 29.15, 1.52)
        w = p.shift(56 * sign, 113, 11, tilt=-90)
        coax(w, 0, 0, 0, black, 0.96)
    fg = face(r, "s02-staging")
    radius(r, "s02-staging", 2.72)
    fg.bolts(94.7, 23, 1.69, 0, drive="cross")
    for i in (-1, 1):
        m = peach if i > 0 else azure
        fg.box(i * 69.0, -15.9, 0.034, 40.05, 0.76, 0.067, m, 0.01)
        fg.box(i * 69.0, 15.9, 0.034, 40.05, 0.76, 0.067, m, 0.01)
        fg.label("01" if i > 0 else "02", i * 69, -20.94, 0.086, 5.47, paper, True)
    plate(fg, 0, 0, 0, 45, 17.4, "LOAD", "Slide carriers", steelblue)


def pillar(r):
    # Reconstruct the circular bore and the open 75 degree brake pocket.
    for g in ("collar/", "slot/", "sleeve/"):
        hide(r, g)
    p = Plane(r, "seat", "top", [335, 0, 0])
    p.sleeve(0, 0, 31.0, 7.15, 12.7, 46, matte, 0.21)
    p.sleeve(0, 0, 61.7, 7.3, 12.7, 15.4, matte, 0.115, n=80, a=37.5, span=285.0)
    p.sleeve(0, 0, 72.8, 7.15, 12.7, 6.8, black, 0.19)
    p.sleeve(0, 0, 75.86, 7.15, 12.34, 0.72, hard, 0.103)
    p.sleeve(0, 0, 76.07, 7.15, 9.04, 0.42, steelblue, 0.079)
    for z in (2.0, 3.25, 7.2, 8.4, 52.4, 70.6):
        p.torus(0, 0, z, 12.65, 0.12, silver if z == 52.4 else jet)
    # Etched reference around a quarter of the cylinder, flush against the sleeve.
    t = Plane(r, "seat", "front", (335, 0, 0))

    def mark(a, z, msg, sz, ink=paper):
        w = p.shift(0, 0, 0, a, 90)
        w.label(msg, 0, z, 12.739, sz, ink, True)

    for i, c in enumerate("MILLI"):
        mark((i - 2) * 10, 34, c, 3.58)
    for i, c in enumerate("PH 76"):
        mark((i - 2) * 8, 30, c, 2.98)
    for angle in (-66, 63):
        d = p.shift(0, 0, 0, angle, 90)
        d.line(0, 10, 0, 51, 12.72, 0.19)
        for j in range(9):
            d.line(-0.61, 10 + 5 * j, 0.61, 10 + 5 * j, 12.73, 0.122)
    # Bolted retaining cleat and slotted circular foot.
    p.sleeve(0, 0, 2.8, 12.68, 17.99, 5.6, black, 0.35)
    p.sleeve(0, 0, 5.32, 12.68, 15.72, 1.23, matte, 0.12)
    for u in (-1, 1):
        p.box(u * 23.32, 0, 2.18, 20.64, 18.84, 4.32, black, 1.24)
        p.sleeve(u * 25.6, 0, 4.67, 2.84, 5.3, 0.65, steelblue, 0.17)
        p.bolt(u * 25.6, 0, 4.82, 3.85, hard, 2.85)
    # Retain the exact gripping radius including the crest of every knurl.
    hideone(r, "lock/knob")
    h = Plane(r, "lock/knob", "right")
    h.disc(0, 0, 0, 7.51, 12.18, pine, 0.63)
    h.grip(0, 0, -0.21, 7.85, 10.62, sea, n=46, depth=0.267)
    h.sleeve(0, 0, 5.89, 5.61, 7.32, 0.42, steelblue, 0.101)
    h.disc(0, 0, 6.016, 5.43, 0.17, matte, 0.064)
    h.bolt(0, 0, 6.13, 2.43, hard, 0.51)
    h.line(0, 2.9, 0, 5.248, 6.16, 0.49)
    hideone(r, "lock/stud")
    p = Plane(r, "lock/stud", "right")
    p.disc(0, 0, 0, 2.529, 15.8, hard, 0.08)
    thread(p, 0, 0, -7.9, 2.85, 15.8, 0.795, steel, 0.35)
    # Post reference mirror with a dark bevel, two spanner slots and protected Ag.
    recolor(r, "mirror/window", mirror)
    t = face(r, "mirror/window", "right")
    t.sleeve(0, 0, -0.375, 10.48, 11.9, 1.37, black, 0.082)
    t.sleeve(0, 0, 0.409, 10.06, 11.64, 0.24, matte, 0.045)
    for i in (-10.99, 10.99):
        t.box(i, 0, 0.56, 1.16, 0.76, 0.1, jet, 0.04)
    t = face(r, "mirror/back", "left")
    t.disc(0, 0, 0.199, 10.64, 0.54, black, 0.193)
    t.bolt(0, 0, 0.5, 2.81, hard, 0.61)
    t = face(r, "bracket/base")
    for u in (-14, -4):
        t.bolt(u, 0, 0.008, 1.81)
    t = face(r, "bracket/base", "front")
    t.label("1/2 in    •    ADJ", -0.32, 0, 0.026, 2.31, paper, fit=36.0)
    radius(r, "bracket/edge", 0.91)
    s = face(r, "bracket/edge", "top")
    s.label("Z", 0, 0.07, 0.02, 7.51, paper, True)
    for x in (-6.0, 6.0):
        s.line(x, -4, x, 4, 0.014, 0.59, amber)
    # The tapped bearing is carried by a fork bolted to the unslotted lower sleeve.
    # The middle of the inspection window remains open, including the floating shoe.
    q = Plane(r, "seat", "right", [335.0, 0.0, 62.10])
    for i in (-1, 1):
        q.box(3.69 * i, -8.6, 15.25, 3.98, 4.88, 12.1, black, 0.67)
        q.box(3.69 * i, -4.7, 18.87, 3.81, 6.56, 4.9, black, 0.44)
        q.bolt(3.69 * i, -8.65, 21.33, 1.42, hard, 0.24)
    q.sleeve(0, 0, 18.71, 2.885, 6.23, 4.96, black, 0.4)
    q.sleeve(0, 0, 18.71, 2.858, 3.983, 5.16, brass, 0.13)
    q.sleeve(0, 0, 21.33, 2.864, 3.611, 0.42, hard, 0.061)
    q.bolt(0, -13.9, 12.67, 1.39, hard, 0.32)
    # A slot scale and seam on non-gripped faces of the side handle.
    for side in ("front", "rear"):
        f = face(r, "bracket/edge", side)
        f.label("Z", 0, 6.6, 0.036, 6.9, paper, True)
        f.line(-5.6, 2.64, 5.6, 2.64, 0.047, 0.364, amber)
        f.label("LOCK", 0, -0.27, 0.042, 2.71, paper, True)
        f.label("S03", 0, -3.50, 0.042, 2.5, silver)
        for x in (-4.15, 4.15):
            f.disc(x, -9.76, 0.036, 1.04, 0.057, jet, 0.011, n=6)
