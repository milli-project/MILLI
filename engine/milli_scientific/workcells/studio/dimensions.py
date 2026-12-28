"""Mechanical inspection bench. Fixtures, metalwork and graduations are in millimetres."""

from math import sin, cos, radians, pi, degrees, asin
import numpy as np
from .atelier import al, amber, black, steel, void, ivory, paper, coal, cable, led, mat, rubber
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
    pcb,
    epoxy,
    alloy,
    lacquer,
)
from .machining import Plane, face, half, radius, pos, hide, hideone, recolor, regular
from .tooling import serial, plate, coax, collar
from .cards import CARDS
from .microscopic import wheel
from .equipment import stone
from .edition import variable, show

enamel = lacquer("Hammertone blue / gauging", "22445A", 0.36, 0.387)
casing = lacquer("Graphite / instrument", "333D44", 0.46, 0.357)
satin = alloy("Matte chrome / graduations", "C5C6C7", 0.439, 0, 0.184)
shadow = mat("Blackened vanadium", "191B1C", 0.57, 0.385, 48)
indian = mat("Marking red oxide", "B83928", 0.4, 0.421, 7)
tint = mat("Dial white / ceramic", "F2F1E5", 0.05, 0.39, 36)
sapphire = crystal("Low reflection dial lens", "FCFEFD", 1, 0, 1.37, 0.033)


def retouch(r, group):
    for line, m, e in group:
        for n in line.split():
            if m is not None:
                recolor(r, n, m)
            if e:
                radius(r, n, e)


def tap(p, u, v, w, r=1.3):
    p.disc(u, v, w + 0.015, r * 1.15, 0.074, hard, 0.02)
    p.disc(u, v, w + 0.056, r * 0.97, 0.047, shadow, 0.02)
    p.disc(u, v, w + 0.083, r * 0.81, 0.027, void, 0.01)


def inspection(r, name, ref):
    a, b, h = half(r, name)[[1, 0, 2]]
    q = Plane(r, name)
    radius(r, name, 2.7)
    recolor(r, name, stone)
    q.box(0, 0, 1.85 - h, 2 * a + 0.76, 2 * b + 0.78, 2.96, shadow, 1.18)
    q.box(0, 0, 3.62 - h, 2 * a + 0.21, 2 * b + 0.24, 0.639, silver, 0.28)
    q.bolts(a - 7, b - 7, 1.91, h, raised=0.11)
    p = face(r, name, "front")
    plate(p, -a + 42, 0.87, 0.028, 62, 9.25, ref, None, matte, paper, True)
    p.label("M I L L I     /     D I M", a - 23.4, 0.64, 0.1, 2.81, paper, True)


def micrometer(r):
    cfg = r.ep["layout"]["assembly"]
    inspection(r, "inspection/table", "COMPARATOR     /     OM 25")
    retouch(
        r,
        [
            ("fixture/base", casing, 1.34),
            ("yoke", enamel, 2.91),
            ("anvil/arm spindle/arm", enamel, 1.7),
            ("frame/lock", enamel, 0.78),
            ("bushing", hard, 0.28),
            ("sleeve", satin, 0.14),
            ("fixed/face live/face", nickel, 0.045),
            ("rest", bronze, 0.43),
            ("pedestal", casing, 0.84),
            ("frame/pivot", silver, 0.25),
            ("frame/lever", hard, 0.59),
            ("wheel/core", gold, 0.14),
            ("ratchet/cap", nickel, 0.28),
            ("ratchet/shoulder", matte, 0.19),
        ],
    )
    base = Plane(r, "fixture/base")
    base.box(0, 0, -7.58, 63, 46, 2.84, matte, 0.93)
    base.bolts(27, 18, 1.82, -6.19)
    base.bolts(19.61, 11.71, 1.97, 9)
    for side in (-1, 1):
        u = base.shift(0, side * 10.3, 9)
        u.box(0, 0, 0.79, 37, 9.73, 2.8, steelblue, 0.72)
        u.box(0, side * 1.22, 2.02, 34, 9.75, 1.72, shadow, 0.57)
    foot = face(r, "fixture/base", "front")
    foot.box(0, 0.61, 0.27, 36, 9.33, 0.54, jet, 0.13)
    foot.label("608 ZZ     /     OD", 0, 0.49, 0.58, 2.82, paper, True)
    foot.bolts(15.62, 2.78, 0.74, 0.51, raised=0.09, drive="slot")
    # Curved casting shoulders, stops and manufacturer-independent scale plate.
    q = face(r, "yoke", "front")
    q.box(0, 0.23, 0.022, 33.5, 10.87, 0.387, enamel, 0.16)
    q.box(0, 0.23, 0.211, 30.78, 9.67, 0.227, shadow, 0.076)
    q.label("0 – 25 mm", 0, 1.91, 0.352, 2.79, paper, True)
    q.label("0.01 mm", 0, -1.63, 0.352, 2.07, paper)
    q.bolts(13.91, 3.31, 0.69, 0.32, drive="slot", raised=0.056)
    for n in ["anvil/arm", "spindle/arm"]:
        p = face(r, n, "front")
        p.disc(0, -6.16, 0.14, 3.28, 0.76, enamel, 0.32)
        p.bolt(0, -6.16, 0.48, 1.43, hard, 0.19, "slot")
    p = face(r, "frame/pivot", "front")
    p.bolt(0, 0, 0, 2.27, oxide, 0.28, "slot")
    q = face(r, "frame/lock", "right")
    q.sleeve(0, 0, -1.04, 7.45, 7.71, 1.21, satin, 0.08)
    q.sleeve(0, 0, 0.09, 5.99, 6.87, 0.86, steelblue, 0.09)
    q = face(r, "bushing", "right")
    for n in range(2):
        q.sleeve(0, 0, -0.53 - 0.43 * n, 6.4, 6.55, 0.15, shadow, 0.03)
    # A machined shield with the 8 mm bore seated behind the 608 sector lands.
    x, y, z = r.ep["layout"]["public"]["origin"]
    R = cfg["radius"]
    skew = radians(cfg["skew"])
    bore = Plane(r, "outer/0", "front", (x, y + 11 - R, z + R - 11)).shift(tilt=0, bank=0)
    if abs(skew) > 1e-9:
        from mathutils import Matrix

        bore = Plane(r, "outer/0", origin=bore.origin, axes=Matrix.Rotation(skew, 3, "Z") @ bore.R)
    # Each functional sector has a solid conservative back face. Recess
    # the non-contact shield relief within ±3.5 mm, retaining both chamfers,
    # width of land and the 128 outer subdivisions of the solver race.
    hide(r, "outer/")
    bore.lathe(
        0,
        0,
        0,
        [
            (9.24, -3.5),
            (R - 0.3, -3.5),
            (R, -3.2),
            (R, 3.2),
            (R - 0.3, 3.5),
            (9.24, 3.5),
            (9.13, 3.39),
            (9.13, -3.39),
        ],
        hard,
        128,
        0.014,
        a=22.5,
        name="608 outside land",
    )
    bore.sleeve(0, 0, 0, 4.0, 5.77, 6.97, nickel, 0.19)
    bore.sleeve(0, 0, 0, 5.74, 9.23, 5.48, oxide, 0.11)
    for s in (-1, 1):
        p = bore.shift(bank=0 if s > 0 else 180)
        p.sleeve(0, 0, 2.81, 5.76, 9.54, 0.41, shadow, 0.055)
        p.sleeve(0, 0, 3.13, 5.84, 9.18, 0.53, silver, 0.069)
        p.sleeve(0, 0, 3.41, 6.15, 6.52, 0.095, hard, 0.025)
        p.sleeve(0, 0, 3.35, 8.58, 8.86, 0.182, oxide, 0.038)
        p.sleeve(0, 0, 3.38, 8.81, 9.23, 0.137, hard, 0.05)
        for word, start in [("6 0 8 Z Z", 113), ("M I L L I", -68)]:
            for j, t in enumerate(word):
                if t == " ":
                    continue
                a = start - 5.46 * j
                p.label(
                    t,
                    7.64 * cos(radians(a)),
                    7.64 * sin(radians(a)),
                    3.414,
                    1.37,
                    jet,
                    True,
                    a - 90,
                )
    # Datum on the stationary barrel. 0.50 mm per revolution, 50 divisions.
    # The unloaded dial advances with the screw. Contact compliance is recorded separately.
    g = float(cfg["gap"])
    barrel = Plane(r, "sleeve", "right")
    barrel.sleeve(0, 0, 0, 6.22, 6.269, 9.93, satin, 0.005, n=128)
    delta = 5.4 - g

    def tangent(p, theta):
        return p.shift(a=theta + 90, tilt=90)

    tangent(barrel, 180).line(0, -5.03, 0, 5.122, 6.281, 0.087, jet, 0.018)
    for i in range(25, 45):
        z = delta + (i - 44) * 0.5
        if z > 5.12:
            continue
        left = 1 if i % 2 else -1
        for j in range(6):
            tangent(barrel, 180 + left * (0.99 + 2 * j)).line(
                -0.122, z, 0.122, z, 6.28, 0.075, jet, 0.016
            )
        if i in (30, 40):
            tangent(barrel, 155).label(i // 2, 0, z, 6.286, 1.08, jet, True, 90)
    # Rebuild within the measured stem and grip envelopes. Leave the pawl fully articulated.
    hideone(r, "body/thimble")
    t = Plane(r, "body/thimble", "right")
    t.lathe(
        0,
        0,
        0,
        [
            (6.31, -14.65),
            (7.08, -14.65),
            (7.27, -14.55),
            (8.60, -11.36),
            (8.65, -11.17),
            (8.65, -0.86),
            (8.08, -0.59),
            (8.08, 14.36),
            (7.92, 14.62),
            (1.8, 14.62),
            (1.8, -10.92),
            (6.31, -10.92),
        ],
        satin,
        144,
        0.039,
    )
    t.grip(0, 0, 6.69, 8.649, 13.24, hard, 105, 0.272)
    for z in (-0.41, 6.75, 13.48):
        t.sleeve(0, 0, z, 8.0, 8.64, 0.319, oxide, 0.05)
    t.sleeve(0, 0, -1.35, 8.56, 8.672, 0.24, jet, 0.035)
    offset = 360 * g / 0.5
    for i in range(50):
        p = tangent(t, 180 + offset - 7.2 * i)
        p.line(
            0, -11.09, 0, -7.32 if i % 5 == 0 else -8.54, 8.664, 0.117 if i % 5 == 0 else 0.089, jet
        )
        # Continuation on the shallow bevel.
        w = p.shift(0, -14.49, 7.296, tilt=22.63)
        w.line(0, 0.09, 0, 3.47, 0, 0.121 if i % 5 == 0 else 0.086, jet, 0.025)
        if i % 5 == 0:
            p.label(i, 0, -5.41, 8.683, 2.04, jet, False, 90)
    t.sleeve(0, 0, 14.41, 7.85, 8.61, 0.37, hard, 0.093)
    hide(r, "guard/")
    p = Plane(r, "ratchet/shoulder", "right")
    p.sleeve(0, 0, -3.825, 7.25, 8.62, 5.35, hard, 0.18, n=136)
    p.sleeve(0, 0, -2.67, 8.51, 8.64, 0.302, steelblue, 0.057)
    p.sleeve(0, 0, -1.46, 8.51, 8.65, 0.245, oxide, 0.056)
    p.sleeve(0, 0, 0.25, 6.88, 7.15, 0.42, brass, 0.075)
    hideone(r, "ratchet/drive")
    t = Plane(r, "ratchet/drive", "right")
    t.disc(0, 0, 0, 6.56, 15.80, pine, 0.41)
    t.grip(0, 0, -0.19, 7, 14.69, pine, 73, 0.357)
    for z in (-6.78, 6.4):
        t.sleeve(0, 0, z, 6.31, 7.00, 0.618, sea, 0.08)
    p = face(r, "ratchet/cap", "right")
    p.bolt(0, 0, 0, 2.57, oxide, 0.22, "slot")
    p.sleeve(0, 0, -0.085, 3.18, 3.84, 0.182, satin, 0.052)
    p = face(r, "ratchet/spring")
    p.bolt(0, 0, 0, 0.84, oxide, 0.123, "slot")
    for v in range(3):
        p.sleeve(0, 0, -0.19 - v * 0.256, 1.23, 1.38, 0.095, oxide, 0.02)
    q = face(r, "inspection/table")
    serial(q, -59, 26, 0.039, 42.22, 9.82, "S12    /    608")
    for i in (-1, 1):
        for j in range(4):
            tap(q, 60.1 + i * 12.5, 8.77 + (j - 1) * 12.5, 0.028)
    q.label("RATCHET    /    0.50 mm", -4, -36.9, 0.061, 3.05, paper, True)
    q.label("25", -21.05, 38.72, 0.047, 2.62, paper)
    q.line(-16.87, 38.72, 31.2, 38.72, 0.051, 0.22, paper)


def round_dial(p, rad, nums, legend, zero=90, inverted=False, col=jet):
    m = col
    e = rad / 25
    p.graduation(
        0,
        0,
        0.047,
        rad,
        100,
        zero,
        -360,
        10,
        5,
        (1.66 * e, 2.52 * e, 3.36 * e),
        0.176 * e,
        m,
        nums,
        18.91 * e,
        4.19 * e,
    )
    p.sleeve(0, 0, 0.046, rad + 0.137, rad + 0.322, 0.022, m, 0, n=164)
    p.sleeve(0, 0, 0.046, rad - 3.48 * e, rad - 3.351 * e, 0.024, m, 0, n=164)
    p.label("M I L L I", 0, 10.2 * e, 0.061, 3.35 * e, m, True)
    p.label(legend, 0, 6.76 * e, 0.059, 2.1 * e, m)
    p.sleeve(0, 0, 0.06, 2.54 * e, 2.67 * e, 0.033, m, 0)
    if inverted:
        for j in range(5, 100, 5):
            a = radians(zero - j * 3.6)
            p.label(str(100 - j), 14.8 * e * cos(a), 14.8 * e * sin(a), 0.069, 1.79 * e, peach)


def turns(r, p):
    # Separate 10:1 totalizer driven from the actual measured needle angle.
    # Its painted pointer on a clear dial film has no contact geometry.
    q = p.shift(0.0, -9.64, 0.076)
    q.sleeve(0, 0, 0.009, 6.46, 6.72, 0.048, oxide, 0.01)
    q.disc(0, 0, 0.015, 6.48, 0.032, ivor, 0.01)
    q.graduation(
        0,
        0,
        0.058,
        6.19,
        20,
        90,
        -360,
        2,
        1,
        (0.28, 0.4, 0.76),
        0.094,
        jet,
        lambda i: str(i // 2),
        4.24,
        1.77,
    )
    q.label("mm", 0, -2.01, 0.06, 1.47, jet)
    q.disc(0, 0, 0.175, 0.876, 0.222, brass, 0.1)
    o = q.strokes([(0, -1.65, 0, 3.73, 0.36), (0, 3.71, 0, 5.04, 0.191)], 0.136, indian)
    o["assembly"] = "graphic"
    o["turn_counter"] = "dial_mm"
    from mathutils import Quaternion

    start = o.rotation_quaternion.copy()
    o["index_zero"] = list(start)
    variable(
        r,
        o,
        "rotation_quaternion",
        [list(start @ Quaternion((0, 0, 1), -m["dial_mm"] * pi / 5)) for m in r.readings],
    )


def ruler_card(r):
    # No drawn replacement for the real drills. The original polygon bores and
    # 1.6 mm runner remain open; only the etched copper and silk are added.
    h = r.ep["layout"]["assembly"]["coupon_gauge_mm"]
    for n in r.byname:
        if n.startswith(("pcb/land", "drill/")):
            recolor(r, n, epoxy)
    p = Plane(r, "pcb/land0", "top", origin=(330, -27, 43.07 + h))
    # Origin at left short edge, v=0 through the centre of 32 mm strip.
    holes = [
        (34.65, 8.3, 0.5),
        (34.65, 9.3, 0.5),
        (34.7, -1.7, 0.8),
        (34.7, 0.3, 0.8),
        (34.7, 3.53, 0.65),
        (34.7, 4.8, 0.65),
        (34.7, -7.365, 1),
        (34.7, -4.825, 1),
        (4.49812, -3.68126, 0.3),
        (4.49812, -2.17504, 0.35),
        (4.49812, 6.81402, 0.76),
        (4.49812, 8.31262, 0.8),
        (4.49812, 9.82392, 1),
        (4.49812, -0.68152, 0.4),
        (4.49812, 3.81682, 0.6),
        (4.49812, 0.82216, 0.45),
        (4.49812, 5.31796, 0.7),
        (4.49812, 2.31822, 0.5),
    ]
    # Drill chart uses the PCB's 114 mm ordinate at its centre.
    for u, v, di in holes:
        p.sleeve(u, v, 0.008, di * 0.5 + 0.019, di * 0.5 + 0.17, 0.02, gold, 0.004, n=24)
        if u < 10:
            p.label(f"{di:g}", u + 1.57, v, 0.028, 1.17, paper)
    p.ruler(
        0.81,
        99.81,
        14.93,
        0.02,
        1,
        10,
        5,
        (-1.11, -1.91, -2.81),
        paper,
        0.128,
        lambda i: str(i) if i else None,
        1.92,
    )
    p.line(0.77, 14.97, 99.91, 14.97, 0.034, 0.16, paper)
    for j in range(6):
        u = 40.7 + 7.1 * j
        for i in range(5):
            p.box(u - 2 + i, 6.76, 0.017, 0.46, 2.02, 0.028, gold, 0.006)
            p.box(u - 2 + i, 2.29, 0.017, 0.46, 2.02, 0.028, gold, 0.006)
        p.strokes(
            [
                (u - 2.72, 1.23, u - 2.72, 7.78, 0.144),
                (u + 2.69, 1.23, u + 2.69, 7.78, 0.144),
                (u - 2.74, 4.44, u + 2.71, 4.44, 0.095),
            ],
            0.031,
            paper,
        )
        p.disc(u - 2.11, 8.39, 0.028, 0.265, 0.024, paper, 0)
        p.label("U" + str(j + 1), u, -0.37, 0.037, 1.42, paper, True)
    for j in range(24):
        u = 37.79 + 1.81 * j
        p.box(u, -12.81, 0.027, 1.22, 4.74, 0.047, gold, 0.052)
        p.line(u, -10.64, u - 1.12, -8.25, 0.023, 0.22, pine)
    for i in (-1, 1):
        p.line(11.7, 7.89 * i, 26.3, 7.89 * i, 0.021, 0.197, paper)
        p.line(19 + 7.3 * i, -7.95, 19 + 7.3 * i, 7.95, 0.021, 0.197, paper)
    p.label("FLAT   /   10", 19, -9.4, 0.032, 1.8, paper, True)
    p.label("mm", 6.1, -10.5, 0.04, 2.32, paper)
    p.label("RF   ·   100", 16, -13.49, 0.047, 2.43, paper, True)
    p.label("CC BY   /   J. BOEHMER", 45.3, -3.37, 0.041, 1.49, paper)
    p.label("P C B     R U L E R", 65.21, -4.22, 0.038, 2.98, paper, True)
    # The vertical edge at v=-16 is the cut FR4, the printing remains on the top.
    p.box(50, -16.008, -0.5 * h, 99.963, 0.014, h - 0.056, pcb, 0.005)
    p.box(0.011, 0, -0.5 * h, 0.029, 31.94, h - 0.06, pcb, 0.006)


def thickness(r):
    inspection(r, "plate", "BENCH     /     TH 10")
    retouch(
        r,
        [
            ("arc bridge lower throat/-1 throat/1", enamel, 1.85),
            ("grip handle", casing, 2.57),
            ("vise", steelblue, 1.52),
            ("runner/-1 runner/1", casing, 0.81),
            ("slideway/-1 slideway/1", hard, 0.22),
            ("seat", silver, 0.36),
            ("upper/face", ceram, 0.11),
            ("case", casing, 1.53),
            ("bezel", shadow, 0.29),
            ("dial", tint, 0.09),
            ("pointer", jet, 0.051),
            ("pivot/ear-1 pivot/ear1", casing, 1.23),
            ("fork/-1 fork/1", silver, 0.22),
            ("shaft", nickel, 0.068),
            ("pull", satin, 0.97),
            ("lever/key clip/tab", pine, 0.93),
            ("clip/guide", steelblue, 0.62),
            ("clip/foot", satin, 0.53),
            ("clip/end-1 clip/end1", casing, 0.93),
        ],
    )
    q = face(r, "dial", "front")
    round_dial(q, 25.41, lambda i: str(i), "0.01 mm    /    10")
    turns(r, q)
    q.sleeve(0, 0, -0.536, 26.37, 28.56, 2.09, jet, 0.178)
    q.sleeve(0, 0, 0.425, 25.97, 27.14, 0.724, nickel, 0.122)
    q.sleeve(0, 0, 1.28, 26.21, 29.97, 4.29, shadow, 0.457, n=136)
    q.grip(0, 0, 0.812, 30.099, 3.31, matte, 134, 0.29)
    q.sleeve(0, 0, 3.447, 26.32, 29.42, 0.386, steelblue, 0.081)
    q.sleeve(0, 0, 3.544, 26.63, 26.99, 0.239, hard, 0.042)
    q.disc(0, 0, 2.89, 26.43, 0.588, sapphire, 0.21, n=128)
    for s in (-1, 1):
        t = q.shift(a=s * 14.4)
        t.box(0, 28.01, 3.85, 2.07, 2.77, 0.57, wine, 0.322)
        t.line(0, 25.96, 0, 27.32, 3.77, 0.45, wine, 0.24)
        t.line(-0.81, 27.09, 0.0, 25.97, 3.82, 0.31, wine, 0.146)
        t.line(0.81, 27.09, 0, 25.97, 3.82, 0.31, wine, 0.146)
    p = face(r, "needle/axis", "front")
    p.disc(0, 0, 0.084, 1.016, 0.299, shadow, 0.161)
    p.disc(0, 0, 0.222, 0.44, 0.207, brass, 0.082)
    t = Plane(r, "pointer", "front")
    t.box(0, -12.63, 0.012, 1.21, 4.36, 0.37, jet, 0.109)
    p = Plane(r, "case", "front")
    p.sleeve(0, 0, 9.48, 28.56, 29.21, 2.09, steelblue, 0.193)
    p.sleeve(0, 0, -9.14, 28.56, 29.154, 0.709, silver, 0.155)
    p.sleeve(0, 0, -9.97, 28.57, 29.18, 0.713, matte, 0.171)
    for n in range(5):
        p.sleeve(0, 0, -7.2 + n * 2.85, 28.55, 28.948, 0.69, casing, 0.103)
    p = face(r, "case", "rear")
    p.disc(0, 0, 0.414, 23.56, 1.09, matte, 0.4)
    for i in (22, 111, 233, 312):
        p.bolt(25 * cos(radians(i)), 25 * sin(radians(i)), 0, 1.69, silver, 0.322, "slot")
    plate(p, -8.25, 0, 1.023, 12.34, 12.11, "TH", "10", ivor, jet, False)
    p = face(r, "pivot", "front")
    p.bolt(0, 0, 0, 2.36, oxide, 0.29, "slot")
    p = face(r, "stop-nut")
    p.bolt(0, 0, 0, 2.97, hard, 0.387, "slot")
    p = Plane(r, "shoulder")
    p.sleeve(0, 0, 0.11, 8.44, 8.62, 0.56, oxide, 0.05)
    p = Plane(r, "shaft", "top", (328, 0, 48.72))
    p.sleeve(0, 0, 0, 2.214, 2.96, 3.41, hard, 0.177)
    p.sleeve(0, 0, -1.21, 2.91, 3.35, 0.404, oxide, 0.07)
    p = Plane(r, "seat")
    p.sleeve(0, 0, -0.18, 4.96, 5.57, 2.91, hard, 0.226)
    p.sleeve(0, 0, 0.91, 5.21, 5.64, 0.34, steelblue, 0.1)
    for sign in (-1, 1):
        p = Plane(r, "fork/" + str(sign), "front" if sign < 0 else "rear")
        p.bolt(0, 0, 1.58, 1.61, oxide, 0.127, "slot")
        p = face(r, "slideway/" + str(sign))
        for j in (-67, -30, 0, 30, 67):
            p.bolt(j, 0, 0, 1.35, oxide, 0.01, "slot")
        p = face(r, "runner/" + str(sign), "front" if sign < 0 else "rear")
        for j in (-56, 0, 56):
            p.bolt(j, -1, 0, 2.23, hard, 0.39)
        p.box(0, 8.75, 0, 148.2, 1.4, 0.13, jet, 0.05)
    p = face(r, "arc", "front")
    p.bolt(0, -6, 0, 2.07, hard, 0.23, "slot")
    p.bolt(0, 6, 0, 2.07, hard, 0.23, "slot")
    # On the machined grip the channels replace the nine raised front strips.
    if r.ep.get("visual_profile") != "science-reference-v2":
        p = face(r, "grip", "front")
        for j in range(9):
            p.line(-3.33, -11.91 + 2.83 * j, 3.33, -11.91 + 2.83 * j, 0.033, 0.59, shadow, 0.17)
    # The contact pad is narrower than the actuator. Give the two fork tines a
    # common drilled hub and carry the forged shank through to that pad.
    p = Plane(r, "lever/key", "xyz")
    u = p.shift(0, -8.36, -0.73, tilt=-10.17)
    u.box(0, 0, 0, 7.46, 12.93, 2.22, hard, 0.46)
    for a in (-1, 1):
        u.line(2.06 * a, -5.12, 2.06 * a, 4.47, 1.116, 0.46, oxide, 0.031)
    q = Plane(r, "pull", "front", origin=pos(r, "pivot"))
    q.sleeve(0, 0, 0, 3.29, 5.45, 15.45, oxide, 0.47)
    q.box(0.85, 0, 0, 11.06, 4.21, 13.3, silver, 0.74, 10.3)
    q.sleeve(0, 0, 7.83, 3.27, 5.15, 0.67, hard, 0.11)
    q.sleeve(0, 0, -7.83, 3.27, 5.15, 0.67, hard, 0.11)
    p = face(r, "lever/key", "front")
    p.label("LIFT", 0, 0, 0.04, 1.64, paper, True)
    p = Plane(r, "clip/tab")
    p.box(0, 0, -11.24, 16.06, 18.07, 1.67, matte, 0.48)
    p.label("IN", 0, 0, 13.032, 4.1, paper, True)
    p.strokes([(-4.92, 0, -2.61, 2.25, 0.43), (-4.92, 0, -2.61, -2.25, 0.43)], 13.045, paper)
    p = face(r, "clip/tab", "front")
    p.label("PCB", 0, 3.3, 0.057, 3.6, paper, True)
    p.label("01", 0, -3.05, 0.042, 2.67, paper)
    p = face(r, "clip/guide")
    for x in (-19.5, -9.53):
        for y in (-9.35, 9.35):
            p.bolt(x, y, 0, 1.61, silver, 0.67)
    for a in (-1, 1):
        q = Plane(r, "clip/end" + str(a))
        q.box(0, -5.87 * a, 3.97, 17.41, 8.94, 3.93, casing, 0.69)
        q.box(0, -5.87 * a, -3.42, 17.42, 8.89, 3.51, silver, 0.57)
        q.box(0, -5.39 * a, 0.15, 16.85, 4.86, 10.76, shadow, 0.83)
        q.box(0, 4.42 * a, -1.97, 17.87, 5.24, 4.34, steelblue, 0.49)
        q.box(0, 4.82 * a, -3.97, 16.44, 4.54, 0.327, satin, 0.106)
        for x in (-5, 5):
            q.bolt(x, 0, 6, 1.31, hard, 0.34)
    p = Plane(r, "clip/guide")
    for x in (12, 21):
        p.box(x, 0, -4.05, 3.22, 21.56, 6.43, casing, 0.65)
    p.box(-14.67, 1, -1.56, 13, 23, 0.7, silver, 0.26)
    p.box(-14.67, 1, -6.14, 13, 23, 0.98, silver, 0.32)
    ruler_card(r)
    p = face(r, "plate")
    p.label("M E C H A N I C A L     /     T H I C K N E S S", -78, -48, 0.051, 3.94, paper, True)
    p.ruler(
        3.4, 128.4, -45, 0.039, 1, 10, 5, (1.64, 3.2, 5.41), paper, 0.187, lambda i: str(i), 2.64
    )
    for j in (-110, -76, -42):
        tap(p, j, 43, 0.014, 1.85)
    serial(p, 92, 50, 0.041, 62, 12.5, "S13    /    10 mm")


def coating_console(r):
    # The meter is in probe-seating mode. The transducer model supplies a
    # contact switch, not an uncalibrated magnetic thickness estimate.
    p = Plane(r, None, "top", (716, -79, 0), -8.5)
    tpe = mat("Gauge · bumper", "233847", 0.12, 0.57, 51)
    screen = mat("Reflective STN", "BDD0AE", 0.06, 0.39, 0, 0.23)
    shell = lacquer("Blue instrument housing", "145694", 0.212, 0.39)
    oxide_ink = mat("Liquid crystal / dark", "152825", 0.05, 0.39)
    p.box(0, 0, 16.52, 86.74, 157.83, 32.48, tpe, 9.43)
    p.box(0, 0, 4.22, 73.7, 140.1, 8.44, rubber, 3.54)
    p.box(0, -1.28, 19.23, 87.77, 156.43, 2.27, jet, 0.96)
    p.box(0, 1.16, 26.1, 85.91, 158.01, 15.87, shell, 7.3)
    for side in (-1, 1):
        p.box(side * 41.7, 7.41, 22.08, 7.21, 103.4, 24.65, tpe, 3.44)
        for j in range(11):
            p.box(side * 44.78, -37 + j * 6.19, 22.31, 1.83, 2.35, 13.21, matte, 0.84)
    p.box(0, 0.0, 32.56, 77.63, 149.19, 6.54, matte, 3.04)
    p.box(0, -0.47, 35.91, 75.62, 144.73, 0.58, jet, 0.23)
    p.box(0, 28.74, 36.11, 68.34, 64.31, 1.26, tpe, 0.54)
    p.box(0, 28.61, 36.76, 65.85, 62.78, 0.54, black, 0.23)
    p.box(0, 28.61, 37.04, 61.24, 56.44, 0.62, screen, 0.29)
    p.label("M I L L I", 0, 66, 36.29, 5.37, paper, True)
    p.label("F     /     PROBE", -12.67, 50.35, 37.424, 4.05, oxide_ink, True)
    p.line(-27.49, 45.83, 27.46, 45.83, 37.416, 0.31, oxide_ink)
    p.line(-27.49, 15.27, 27.46, 15.27, 37.416, 0.31, oxide_ink)
    p.label("SEATING   CHECK", 0, 9.76, 37.421, 4.36, oxide_ink, True)
    p.box(22, 50.34, 37.414, 10.52, 4.12, 0.052, oxide_ink, 0)
    p.box(27.91, 50.34, 37.418, 1.42, 1.91, 0.051, oxide_ink, 0)
    for j in range(3):
        p.box(18 + j * 3.35, 50.33, 37.48, 0.58, 3.12, 0.046, screen, 0)
    contact = [m["tip"] > 0.17 for m in r.readings]
    for state, value in [(True, "CONTACT"), (False, "LIFTED")]:
        ob = p.label(value, 0, 30.1, 37.446, 9.49, oxide_ink, True, fit=54.39)
        ob["tip_switch"] = int(state)
        show(r, ob, [q == state for q in contact])
    p.box(0, 28.61, 37.94, 64.71, 60.34, 0.78, sapphire, 0.281)
    for j, (x, y, name) in enumerate(
        [
            (-21, -18.25, "ZERO"),
            (0, -18.25, "MODE"),
            (21, -18.25, "CAL"),
            (-21, -38, "–"),
            (0, -38, "OK"),
            (21, -38, "+"),
        ]
    ):
        p.box(x, y, 36.8, 17.21, 13.74, 2.9, black, 1.11)
        p.box(x, y, 38.13, 15.53, 12.13, 3.08, sea if j == 4 else tpe, 1.5)
        p.label(name, x, y, 39.73, 4.16 if j < 3 else 6.42, paper, True)
    p.label("COATING GAUGE", 0, -60.11, 36.44, 5.71, paper, True)
    p.label("EXTERNAL     /     F", 0, -66.3, 36.44, 3.44, silver)
    up = p.shift(0, 79.19, 18.94, tilt=-90)
    coax(up, 0, 0, 0, black, 0.94)
    up.disc(0, 0, 14.77, 4.82, 15.05, hard, 0.51)
    up.grip(0, 0, 10.73, 6.03, 7.81, steelblue, 56, 0.35)
    up.disc(0, 0, 29.47, 3.84, 16.33, cable, 0.57)
    for z in [25.33, 27.73, 30.14, 32.44, 34.74]:
        up.sleeve(0, 0, z, 3.77, 4.17, 0.97, tpe, 0.18)
    # Screen-side feeder goes to the fixed strain relief. The moving section
    # between the support and transducer is the audited flex path.
    head = p.shift(0, 116.68, 18.94).origin
    first = p.shift(0, 148.63, 18.94).origin
    q = Plane(r, None, "xyz", (0, 0, 0))
    q.wire(
        [
            head,
            first,
            (881, -53, 9.83),
            (853, -12, 3.28),
            (794, -9, 3.47),
            (653, -54, 3.71),
            (562, -76, 6.58),
            (530, -76, 33.39),
            (526, -76, 90.51),
            (516, -76, 113.99),
            (511, -76, 114),
        ],
        1.99,
        cable,
    )
    p = Plane(r, "mast/cleat", "rear")
    p.disc(0, 0, 11.77, 3.96, 4.87, hard, 0.48)
    p.disc(0, 0, 14.36, 3.45, 3.58, black, 0.31)
    p = Plane(r, "mast/cleat", "front")
    p.box(0, -3.4, 5.82, 12.5, 8.47, 7.34, matte, 1.21)
    p.disc(0, -3.15, 9.5, 3.69, 2.16, nickel, 0.27)
    p.disc(0, -3.15, 10.47, 2.55, 1.88, black, 0.26)


def coating(r):
    retouch(
        r,
        [
            ("bench/pad", casing, 3.79),
            ("carrier", matte, 0.24),
            ("steel", silver, 0.057),
            ("foil", film, 0.033),
            ("foil/flag", peach, 0.048),
            ("foil/bar", steelblue, 0.42),
            ("probe/grip", matte, 1.53),
            ("probe/top", shadow, 0.74),
            ("probe/guide", nickel, 0.33),
            ("probe/cap", azure, 0.323),
            ("probe/tip", silver, 0.27),
            ("probe/pole", shadow, 0.117),
            ("park mast/foot dock/foot", casing, 1.24),
            ("stow", satin, 0.69),
            ("mast", hard, 0.49),
            ("mast/cleat", resin, 1.34),
        ],
    )
    for n in r.byname:
        if n.startswith("sheet/"):
            recolor(r, n, silver)
        elif n.startswith("fastener/"):
            radius(r, n, 0.13)
            q = face(r, n)
            q.disc(0, 0, 0.017, 1.31, 0.055, shadow, 0.016, n=6)
        elif n.startswith("clip/"):
            radius(r, n, 0.67)
            q = face(r, n)
            q.line(-8.2, 0, 8.2, 0, 0.022, 0.42, hard)
        elif n.startswith("shoe/"):
            recolor(r, n, hard)
    q = face(r, "steel")
    # Laser etch lies outside the contact footprint and the foil.
    q.label("Fe", -52.11, 78.9, 0.02, 8.42, jet, True)
    q.label("SUBSTRATE", -52.11, 69.5, 0.02, 3.42, jet, True)
    q.label("REF", 43.9, 78.9, 0.02, 7.93, jet, True)
    q.label("120   µm", 43.9, 69.5, 0.02, 3.6, jet, True)
    q.strokes([(u, -83, u, -53, 0.17) for u in [-54.91, 54.91]], 0.012, oxide)
    q.line(-81, -87, 85, -87, 0.014, 0.239, jet)
    q.ruler(-80, 80, -87, 0.016, 1, 10, 5, (-2.16, -3.34, -5.46), jet, 0.15, lambda i: i - 80, 3.45)
    for x, y in ((-54.9, -3.0), (41.0, -3.0)):
        for j in (-1, 1):
            for k in (-1, 1):
                a = x + 40.35 * j
                b = y + 39.15 * k
                q.strokes([(a, b, a - 7.7 * j, b, 0.23), (a, b, a, b - 7.7 * k, 0.23)], 0.022, jet)
    p = face(r, "foil/flag")
    p.label("120 µm    /    F 01", 0, 0, 0.023, 3.6, jet, True, 90)
    p = face(r, "foil/bar")
    for x in (-28.4, 28.4):
        p.bolt(x, 0, 0, 1.21, hard, 0.17, "cross")
    p = face(r, "bench/pad", "front")
    plate(p, -14, 0, 0.014, 108.57, 12.6, "PROBE    /    ZERO REFERENCE", None, matte, paper)
    p.label("S14", 98.38, 0, 0.053, 4.56, paper, True)
    p = face(r, "dock/foot")
    p.sleeve(0, 0, -3.46, 24.61, 25.08, 0.56, nickel, 0.122)
    for i in range(3):
        a = radians(30 + i * 120)
        p.bolt(19.7 * cos(a), 19.7 * sin(a), 0, 1.76, oxide, 0.27)
    p = Plane(r, "stow")
    p.sleeve(0, 0, -6.42, 12.88, 13.49, 1.72, steelblue, 0.25)
    p = face(r, "park")
    p.sleeve(0, 0, -4.35, 18.89, 19.17, 0.43, sea, 0.13)
    p.sleeve(0, 0, 0.037, 5.57, 17.23, 0.128, matte, 0.04)
    p.sleeve(0, 0, 0.117, 6.62, 7.49, 0.069, silver, 0.021)
    p.label("PARK", 0, -12.04, 0.166, 2.79, paper, True)
    for h in (5, -5):
        p.bolt(h, 10.15, 0.095, 1.14, hard, 0.15, "slot")
    p = face(r, "mast/foot")
    p.sleeve(0, 0, 0.05, 6.01, 7.13, 0.92, nickel, 0.24)
    for a in (-10, 10):
        p.bolt(a, 0, 0, 1.67, hard, 0.21)
    p = face(r, "mast/cleat")
    for x in (-3.77, 3.77):
        p.bolt(x, 0, 0, 1.79, hard, 0.11)
    q = face(r, "probe/grip", "front")
    q.label("M I L L I", 0, 7.13, 0.015, 1.98, paper, True)
    q.label("F", 0, 0.13, 0.016, 5.42, paper, True)
    q.label("45", 0, -6.5, 0.019, 2.43, silver)
    q.line(-4.92, 4.51, 4.92, 4.51, 0.013, 0.27, peach, 0.017)
    q.line(-4.92, -9.86, 4.92, -9.86, 0.013, 0.4, ivor, 0.017)
    p = Plane(r, "probe/top")
    p.sleeve(0, 0, 0.19, 6.41, 6.523, 0.63, azure, 0.048)
    p.disc(0, 0, 2.24, 5.24, 0.13, resin, 0.058)
    p.bolt(0, 0, 2.29, 2.1, hard, 0.073, "slot")
    p = Plane(r, "probe/guide")
    for z in (-1.33, 1.33):
        p.sleeve(0, 0, z, 4.95, 5.057, 0.23, steelblue, 0.043)
    p.sleeve(0, 0, -2.058, 3.16, 4.63, 0.245, shadow, 0.052)
    p = Plane(r, "probe/tip")
    p.disc(0, 0, 2.49, 2.71, 2.43, hard, 0.126)
    for j in range(3):
        p.sleeve(0, 0, 1.67 + 0.3 * j, 2.42, 2.91, 0.172, oxide, 0.04)
    p.sleeve(0, 0, 0.56, 4.04, 4.183, 0.36, steelblue, 0.08)
    p = Plane(r, "probe/strain", "rear")
    for j in range(3):
        p.sleeve(0, 0, 2.35 - j * 1.42, 1.9, 2.28, 0.52, cable, 0.122)
    coating_console(r)


def gauge_height(r):
    from . import heightface

    retouch(
        r,
        [
            ("granite", stone, 2.46),
            ("cast/sole", casing, 5.33),
            ("base", oxide, 3.04),
            ("cap", enamel, 2.28),
            ("column/-1 column/1", nickel, 0.46),
            ("head/cast", enamel, 5.02),
            ("head/back", casing, 1.73),
            ("head/strap-1 head/strap1", satin, 1.11),
            ("head/jib", oxide, 1.21),
            ("head/stem", silver, 0.63),
            ("head/clamp", enamel, 1.39),
            ("beam", hard, 0.65),
            ("tip/guide", oxide, 0.67),
            ("tip/flank", nickel, 0.24),
            ("tip/sole", hard, 0.052),
            ("base/lug base/arm", satin, 1.28),
            ("base/post", matte, 0.76),
            ("grip", pine, 1.51),
            ("reset/block", casing, 4.26),
            ("reset/press", sea, 1.94),
            ("key/up key/down", nickel, 0.21),
        ],
    )
    for n in ("sole/0", "sole/1", "sole/2"):
        recolor(r, n, hard)
    p = Plane(r, "granite")
    p.box(0, 0, -8.97, 458.5, 436.4, 2.91, shadow, 1.22)
    p.box(0, 0, -6.95, 457.94, 435.98, 0.69, satin, 0.25)
    p = face(r, "granite", "front")
    plate(p, -137, 1.53, 0.062, 118, 12.5, "SURFACE PLATE    /    458  ×  436", None, matte, paper)
    p.label("M I L L I     /     L E N G T H", 167.65, 0.67, 0.107, 4.67, paper, True)
    p = face(r, "granite")
    serial(p, 158.83, 163.2, 0.062, 82.16, 16.48, "S15    /    HEIGHT")
    p.label("STEP    /    15  –  16", -22.78, -146.4, 0.059, 5.39, paper, True)
    p.line(-63.1, -139, 20.22, -139, 0.043, 0.24, paper)
    p.label("Z", 109, -156, 0.144, 7.3, al, True)
    p.label("0", -165, -156, 0.144, 7.3, al, True)
    # Measured plate is the NIST geometry in the episode. Keep the actual facets
    # and tread edges, adding only a material and marks on the granite.
    if "NIST/print" in r.byname:
        recolor(r, "NIST/print", alloy("Machined step artefact", "BFC2C4", 0.359, 0.0, 0.29))
    wheel(r, "rack", "HEIGHT")
    q = face(r, "reset/block", "front")
    plate(q, 0, 6.6, 0.02, 39.42, 18.21, "ZERO", "UP  +  DOWN", steelblue, paper)
    q.box(0, -25.76, 0.023, 40.12, 0.83, 0.21, hard, 0.082)
    for u in (-14, 14):
        q.bolt(u, -16, 0, 1.27, oxide, 0.32)
    p = face(r, "reset/block")
    p.box(0, 0, 0.37, 41.46, 53.64, 0.76, steelblue, 0.33)
    p.box(0, 0, 0.75, 28.06, 38.87, 0.46, matte, 0.20)
    p.bolts(14.98, 21.63, 1.43, 0.76)
    for j, n in enumerate(("key/up", "key/down")):
        sign = 2 * j - 1
        p.sleeve(0, 8 * sign, 1.03, 3.68, 5.11, 1.27, hard, 0.15)
        p.disc(0, 8 * sign, 1.2, 3.77, 0.117, shadow, 0.033)
        p.label("DN" if j else "UP", -16, 8 * sign, 0.84, 3.1, paper, True)
        u = Plane(r, n)
        u.disc(0, 0, -2.77, 2.37, 2.37, steel, 0.142)
    u = face(r, "reset/press", "front")
    u.label("ZERO", 0, 1.9, 0.03, 3.46, paper, True)
    u.line(-6.21, -2.74, 6.21, -2.74, 0.034, 0.43, peach)
    u = face(r, "reset/press")
    u.label("0", 0, 0.26, 0.034, 8.45, paper, True)
    u = face(r, "grip")
    u.label("Y", 0, 0, 0.04, 6.52, paper, True)
    u.strokes(
        [
            (-7.46, 0, -4.92, 2.31, 0.49),
            (-7.46, 0, -4.92, -2.31, 0.49),
            (7.46, 0, 4.92, 2.31, 0.49),
            (7.46, 0, 4.92, -2.31, 0.49),
        ],
        0.043,
        paper,
    )
    u = face(r, "grip", "front")
    u.label("SLIDE", 0, 1.86, 0.037, 3.46, paper, True)
    u.line(-6, -2.44, 6, -2.44, 0.047, 0.38, peach)
    for n in ("base/lug", "base/arm"):
        q = face(r, n)
        a, b = half(r, n)[[1, 0]] - 4.94
        for i in (-1, 1):
            q.bolt(i * a * 0.68, 0 if n == "base/arm" else i * b * 0.8, 0, 2.06, oxide, 0.49)
    p = Plane(r, "base/post")
    for j in (-1, 1):
        p.sleeve(0, 0, 15.4 * j, 8.29, 8.88, 2.05, silver, 0.24)
    q = face(r, "base", "right")
    q.box(0, 0.01, 0.13, 122.66, 9.13, 0.61, matte, 0.22)
    q.label("D U A L      /      3 0 0    m m", 0, 0, 0.486, 4.38, paper, True)
    for i in (-1, 1):
        q.bolt(i * 55.3, 0, 0.41, 1.96, oxide, 0.34, "slot")
    q = face(r, "base")
    q.bolts(38.93, 60.3, 2.32, 0, raised=0.38)
    p = face(r, "cast/sole")
    p.bolts(25.48, 49.66, 2.7, 0, raised=0.88)
    p = face(r, "cast/sole", "front")
    p.box(0, 0, 0.073, 47.72, 11.94, 0.67, matte, 0.32)
    p.label("H G     /     300", 0, 0.03, 0.457, 3.93, paper, True)
    # Column bushings, support collars and cap retention.
    for sign in (-1, 1):
        n = "column/" + str(sign)
        p = Plane(r, n)
        for z in [-201.52, 200]:
            p.sleeve(0, 0, z, 7.512, 11.09, 6.81, oxide, 0.66)
            p.sleeve(0, 0, z + 0.46, 10.92, 11.16, 0.84, hard, 0.14)
        p = face(r, "cap")
        p.bolt(0, sign * 16.5, 0, 4.12, steelblue, 0.86)
        p = face(r, "cap", "right")
        p.bolt(sign * 25.41, 0, 0, 2.19, oxide, 0.27)
        p = face(r, "head/strap" + str(sign), "front" if sign < 0 else "rear")
        for j in (-1, 1):
            p.bolt(0, 17.13 * j, 0.01, 2.31, steelblue, 0.56)
            p.line(-5, 12.18 * j, 5.6, 12.18 * j, 0.013, 0.38, jet)
    p = face(r, "cap", "right")
    p.label("M I L L I", 0, 0.0, 0.04, 5.38, paper, True)
    p = face(r, "head/cast", "right")
    p.bolts(46.5, 25.27, 1.85, m=hard, raised=0.29)
    p.label("HEIGHT      /     0.01 mm", 25.96, -0.13, 0.056, 3.05, paper, True)
    p.label("Z   –   300", 24.8, -25.06, 0.062, 3.11, paper, True)
    for sign in (-1, 1):
        for j in (-1, 1):
            p = Plane(
                r, "head/cast", "top", origin=pos(r, "head/cast") + [sign * 16.5, 22.0, 21.8 * j]
            )
            p.sleeve(0, 0, 0, 7.581, 10.47, 9.9, steelblue, 0.44)
            p.sleeve(0, 0, 3.68 * j, 7.57, 10.55, 1.3, hard, 0.23)
    p = face(r, "head/back", "left")
    p.bolts(37.33, 18.38, 2.18, m=hard, raised=0.34)
    plate(p, 0, 0, 0.04, 52.34, 17.65, "CARRIAGE", "UP     /     DOWN", matte, paper)
    p = face(r, "head/jib", "right")
    p.bolt(-4.45, 0, 0.1, 2.61, oxide, 0.5, "slot")
    p = face(r, "head/clamp", "right")
    p.bolt(0, 0, 0, 3.42, hard, 0.38)
    p = face(r, "tip/guide", "right")
    p.bolt(0, 3.32, 0.024, 1.61, hard, 0.36, "slot")
    p = face(r, "tip/flank")
    p.disc(0, 3.6, 0.71, 1.46, 1.57, oxide, 0.11)
    p = face(r, "beam")
    p.line(0, -21.31, 0, 19.76, 0.041, 0.22, oxide)
    for y in (-19, 16):
        p.bolt(0, y, 0, 1.44, steelblue, 0.11)
    heightface.fit(r)


def metrology(r):
    return {"S12": micrometer, "S13": thickness, "S14": coating, "S15": gauge_height}[r.key](r)
