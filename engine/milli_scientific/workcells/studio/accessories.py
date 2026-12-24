"""Spare parts and service hardware, outside the manipulation targets, in bench mm."""

from math import pi, sin, cos, radians
import numpy as np
from .atelier import (
    mat,
    label,
    al,
    black,
    steel,
    cable,
    coal,
    amber,
    tape,
    paper,
    led,
    rubber,
    void,
    ivory,
    buff,
)
from .equipment import coatings
from .surfaces import (
    jet,
    resin,
    silver,
    brass,
    ivor,
    sea,
    steelblue,
    pine,
    hard,
    epoxy,
    ceram,
    peach,
    matte,
    optic,
    bronze,
    azure,
    oxide,
    nickel,
    slide,
    indigo,
)
from .machining import Plane, regular
from .tooling import serial, plate, coax
from .readers import side
from .cards import lab


def bin_tray(d, w, h, finish=ivor):
    d.box(0, 0, 2.36, w, h, 4.72, finish, 2.28)
    d.box(0, 0, 4.94, w - 4.8, h - 4.8, 0.91, matte, 0.41)
    d.box(0, 0, 5.691, w - 8.4, h - 8.4, 0.64, rubber, 0.27)
    for j in (-1, 1):
        d.box(j * (w * 0.5 - 1.75), 0, 8.86, 3.5, h - 0.62, 12.22, finish, 1.69)
        d.box(0, j * (h * 0.5 - 1.75), 8.66, w - 4.42, 3.5, 12.46, finish, 1.64)
    return d.shift(0, 0, 6.056)


def optics_kit(r):
    i = r.key
    if i == "S02":
        spot = (407.0, -354.0, 0)
        turn = -7.41
    elif i == "S03":
        spot = (637.0, -348.0, 0)
        turn = 6.72
    elif i == "S04":
        spot = (429.0, -361.0, 0)
        turn = -8.43
    else:
        spot = (682.0, 0.0, 0)
        turn = -5.73
    base = Plane(r, None, "top", spot, turn)
    d = bin_tray(base, 195, 128, steelblue)
    for u in (-56.0, -6.0, 43.0):
        q = d.shift(u - 4.0, 22, 0, 13.2 + u)
        q.disc(0, 0, 2.7, 22.1, 5.38, black, 0.53)
        q.sleeve(0, 0, 6.45, 18.9, 22.04, 6.83, jet, 0.25)
        q.grip(0, 0, 7.15, 22.56, 4.48, matte, 93, 0.297)
        if i == "S03":
            q.disc(0, 0, 6.96, 18.5, 3.19, rubber, 0.69)
            q.sleeve(0, 0, 9.21, 11.97, 17.67, 1.62, black, 0.33)
            q.disc(0, 0, 8.88, 11.83, 0.9, hard, 0.25)
            q.bolt(0, 0, 9.3, 4.39, m=oxide, raised=1.6)
        else:
            q.disc(0, 0, 6.67, 18.96, 3.1, coatings[{-56.0: 2, -6.0: 0, 43.0: 1}[u]], 0.23)
            q.sleeve(0, 0, 9.07, 16.83, 19.13, 2.31, black, 0.19)
            for a in (-17.9, 17.9):
                q.box(a, 0, 10.32, 1.51, 0.86, 0.22, void, 0.08)
        q.sleeve(0, 0, 10.03, 19.45, 21.5, 0.57, steelblue, 0.18)
        for j, k in enumerate("MILLI"):
            a = (j - 2) * 0.107
            q.label(k, 20.24 * sin(a), 20.24 * cos(a), 10.36, 1.9, paper, True, -a * 180 / pi)
        q.label("M4" if i == "S03" else "Ø 36", 0, -20.12, 10.32, 1.83, paper, True)
    # Key set: separate, polished and black oxide L keys with authentic hex section.
    q = d.shift(-30.0, -29.0, 0, -2.45)
    for j in range(3):
        m = (hard, oxide, steelblue)[j]
        R = 2.04 - 0.47 * j
        v = j * 8.11 - 7.35
        pts = []
        for a in np.linspace(-pi / 2, 0, 9):
            pts.append([34.0 - j * 13 + 6 * cos(a), v + 6 + 6 * sin(a), R])
        q.wire(
            [(-48 + 3 * j, v, R), (-6, v, R)] + pts + [(40 - j * 13, v + 28.0 - j * 5.71, R)],
            R,
            m,
            "Allen key",
        )
    for xi in (58.7, 74.9):
        for yi in (-40.34, -23.9):
            d.disc(xi, yi, 3.66, 5.37, 7.31, steelblue, 0.525)
            d.grip(xi, yi, 5.31, 5.58, 3.8, black, 31, 0.24)
            d.sleeve(xi, yi, 7.41, 1.83, 5.24, 0.73, hard, 0.21)
            d.disc(xi, yi, 7.59, 1.83, 0.52, void, 0.07, n=6)
    g = d.shift(0, -64.1, 1.0, tilt=90)
    plate(
        g,
        0,
        0,
        0.042,
        87,
        9.75,
        "OPTICAL FLATS" if i != "S03" else "POST ADAPTERS",
        surface=al,
        ink=jet,
    )


def dualbeam(r):
    # Fibre coupler on the rear-right shelf and two separately strain-relieved routes to A and B.
    t = Plane(r, None, "top", (784.0, -365.0, 0))
    for u in (-98.0, 98.0):
        for v in (-65.0, 65.0):
            t.disc(u, v, 3.5, 11, 6.99, rubber, 1.66)
    t.box(0, 0, 59.4, 247, 165, 105, ivor, 6.0)
    t.box(0, 0, 59.33, 248.25, 160, 1.85, steelblue, 0.87)
    t.box(0, -79.51, 59.4, 246, 12.3, 104.32, matte, 3.71)
    t.box(0, -85.31, 59.43, 235, 3.16, 95, ivor, 1.44)
    q = t.shift(0, -86.94, 59.4, tilt=90)
    q.box(0, 32.27, 0.39, 231, 20.0, 0.79, pine, 0.32)
    q.label("M I L L I", -82, 32.2, 0.853, 10, paper, True)
    q.label(
        "DUAL  TRANSMISSION    /    FIBRE  INTERFACE",
        23.02,
        32.21,
        0.851,
        6.33,
        paper,
        True,
        fit=156,
    )
    q.bolts(111.0, 42.0, 1.84, raised=0.49, drive="cross")
    q.box(-48.5, -6.05, 0.51, 127, 47.9, 1.26, resin, 0.51)
    for x, n in ((-79.0, "REFERENCE"), (-18.0, "SAMPLE")):
        # Collared optical patch port; spoked locking nut and bent light guide.
        q.disc(x, -5.0, 1.72, 13.36, 2.8, jet, 0.83)
        q.disc(x, -5.0, 4.0, 12.12, 3.68, hard, 0.51, n=8)
        q.disc(x, -5.0, 10.64, 8.04, 13.67, black, 0.61)
        q.grip(x, -5.0, 12.43, 8.48, 7.01, matte, n=55)
        q.disc(x, -5.0, 18.21, 5.26, 5.2, steel, 0.38)
        q.disc(x, -5.0, 26.0, 4.04, 11.8, rubber, 0.61)
        for i in range(3):
            q.disc(x, -5.0, 22.0 + i * 3.33, 4.41, 0.84, steelblue, 0.31)
        q.label(n, x, 12.81, 1.29, 4.91, paper, True)
        q.label("B" if x == -79 else "A", x, -23.61, 1.28, 5.04, amber, True)
    q.label("FIBRE   /   SHUTTER", -48, -37, 0.042, 4.07, jet, True)
    q.disc(81.0, -4.0, 2.33, 20.0, 5.32, steelblue, 0.45)
    q.disc(81.0, -4.0, 12.13, 18.0, 18.86, black, 0.96)
    q.grip(81.0, -4.0, 13.63, 18.72, 14.11, matte, 84, 0.47)
    q.disc(81.0, -4.0, 22.25, 15.92, 1.9, silver, 0.35)
    q.line(81.0, 4.61, 81.0, 12.0, 23.27, 1.48, jet)
    q.graduation(81, -4, 0.22, 24, 12, 210, -240, 3, 1, (1.5, 2.45, 3.52), 0.23, jet, caps=True)
    q.label("ATTENUATION", 81.0, -35.25, 0.118, 4.82, jet, True)
    for j, n in enumerate(("SOURCE", "SAMPLE", "REF.")):
        q.disc(31.7, 7.0 - 11.82 * j, 0.74, 2.67, 1.72, matte, 0.36)
        q.disc(31.7, 7.0 - 11.82 * j, 1.75, 1.62, 0.98, led if not j else sea, 0.34)
        q.label(n, 43.48, 7.0 - 11.82 * j, 0.1, 3.52, jet, True)
    for u in range(-90, 91, 6):
        t.box(u, 23, 112.021, 2.87, 61, 0.245, jet, 0.11)
    serial(t, 80, -43, 111.98, 55, 18, "S02  /  DUAL")
    u = Plane(r, None, "xyz", (0, 0, 0))
    # Centres in mm, in the calibrated bench frame.
    for x, begin, end, dy in ((1, -56, -347, 0), (-1, 56, -286, 64)):
        u.wire(
            [
                (621.5, begin, 18.0),
                (644.0, begin, 18.0),
                (670.0 + dy, begin - 28, 12.0),
                (690.0 + dy, begin - 75, 3.29),
                (680.0 + dy, begin - 117, 3.23),
                (634.0, end + 116, 3.23),
                (597.0, end + 61, 3.22),
                (601.0, end + 21, 11.27),
                (628.0, end, 41.2),
                (665.4, end, 54.42),
            ],
            2.74,
            cable,
            "Optical guide",
        )


def supply(r):
    # A small mains controller in the low light bay.
    p = Plane(r, None, "top", (767, -352, 0), -4.1)
    for u in (-76, 76):
        for v in (-51.0, 51.0):
            p.disc(u, v, 3.9, 9.6, 7.79, rubber, 1.17)
    p.box(0, 0, 48.4, 188, 146, 81.25, resin, 5.7)
    p.box(0, -73.2, 48.2, 188, 11.4, 81, black, 4.91)
    p.box(0, -79.2, 48.3, 178.5, 1.87, 71.2, steelblue, 0.88)
    f = p.shift(0, -80.16, 48.3, tilt=90)
    f.box(0, 24.45, 0.08, 174, 16.57, 0.176, matte, 0.083)
    f.label("DIODE  DRIVER    /    650 nm", -15.0, 24.28, 0.27, 7.81, paper, True)
    f.label("L D", 70.0, 24.33, 0.26, 8.55, amber, True)
    f.bolts(83.2, 30.37, 1.98)
    for u in (-30, 0, 29):
        f.disc(u, -2.81, 1, 3.22, 1.94, void, 0.31)
        f.disc(u, -2.81, 2.16, 2.0, 1.53, led if u == 0 else sea, 0.63)
    for x, n in ((-30, "ILK"), (0, "LASER"), (29, "LIM")):
        f.label(n, x, -13.14, 0.14, 4.14, paper, True)
    f.label("CURRENT  CONTROL", 0, -25.86, 0.11, 5.81, paper)
    f.disc(61.3, -6.12, 7.43, 14.7, 14.84, matte, 1.04)
    f.grip(61.3, -6.12, 7.23, 15.12, 13.68, black, n=54)
    f.disc(61.3, -6.12, 15.44, 12.93, 2.0, silver, 0.81)
    f.line(55.3, -1.22, 52.51, 3.54, 16.55, 0.81, jet)
    f.graduation(
        61.3, -6.12, 0.14, 19.0, 27, 214, -240, 3, 1, (0.71, 1.42, 2.9), 0.21, paper, caps=True
    )
    f.disc(-61.0, -5.0, 1.23, 11.34, 2.41, jet, 0.33)
    f.disc(-61.0, -5.0, 5.51, 8.71, 8.77, silver, 0.37, n=8)
    f.disc(-61.0, -5.0, 11.14, 6.21, 2.47, steel, 0.56)
    f.box(-61, -5, 12.54, 9.45, 1.82, 0.32, void, 0.139, theta=26.0)
    f.label("ENABLE", -61, -23, 0.12, 4.77, paper, True)
    for j in range(-12, 13):
        p.box(6.17 * j, 16.0, 89.07, 2.6, 67, 0.21, void, 0.104)
    serial(p, -53, -46, 89.09, 53, 13, "LD / 04")
    back = p.shift(0, 73, 48.0, tilt=-90)
    for x in (-52.0, 52.0):
        coax(back, x, 0, 0.016, matte, 0.92)
        a = back.shift(x, 0, 22.1).origin
        b = back.shift(x, 0, 43.3).origin
        g = Plane(r, None, "xyz", (0.0, 0.0, 0.0))
        if x < 0:
            g.wire(
                [
                    a,
                    b,
                    (908.0, -266.0, 20.73),
                    (894.0, -218.0, 2.41),
                    (819.0, -191.0, 2.41),
                    (725.0, -206.0, 2.41),
                    (564.0, -195.0, 2.41),
                    (443.0, -169.0, 2.41),
                    (366.0, -165.0, 2.41),
                    (294.0, -179.0, 2.41),
                    (205.0, -152.0, 2.41),
                    (164.0, -82.0, 2.41),
                    (163.0, -37.0, 12.4),
                    (171.0, -24.0, 64.3),
                    (193.0, -24.0, 82.0),
                    (210.48, -24.0, 82.0),
                ],
                2.21,
                cable,
                "Source current lead",
            )
            continue
        g.wire(
            [
                a,
                b,
                (902.0, a.y, 23.7),
                (908.0, a.y - 46.0, 2.78),
                (862.0, a.y - 117.0, 2.77),
                (855.0, a.y - 155.0, 2.77),
                (890.0, a.y - 191.0, 2.77),
                (927.0, a.y - 204.0, 3.4),
                (951.0, a.y - 222.0, 28.3),
            ],
            2.4,
            cable,
        )


def accessories(r):
    if r.key in ("S12", "S13", "S14", "S15"):
        from .reference_sets import standards

        return standards(r)
    if r.key in ("S02", "S03", "S04", "S06"):
        optics_kit(r)
        if r.key == "S02":
            dualbeam(r)
        if r.key == "S04":
            supply(r)
        if r.key == "S03":
            return_scope(r)


def return_scope(r):
    # Place the return sight on its own stand, on the line of the nominal setup angle.
    setting = r.ep["layout"]["assembly"]
    az = float(setting["azimuth"])
    a = radians(az)
    X, Y, Z = 335.0 + 593.0 * sin(a), -593.0 * cos(a), 104.0 + setting["nominal_rise"]
    q = Plane(r, None, "top", (X, Y, 0.0), az)
    q.box(0, 0, 3.61, 51, 78, 7.21, black, 1.47)
    q.box(0, 0, 8.08, 46, 49, 4.62, matte, 0.78)
    q.disc(0, 0, 11.4, 17.77, 4.56, steelblue, 0.41)
    q.disc(0, 0, 34.0, 12.7, 42, matte, 0.51)
    q.disc(0, 0, 52.0, 13.1, 9, hard, 0.31)
    q.disc(0, 0, (Z - 20 + 56) / 2, 6.35, Z - 20 - 56, hard, 0.27)
    for sign in (-1, 1):
        q.bolt(0, sign * 31.87, 7.26, 3.63, hard, 2.1)
        q.bolt(sign * 17, 0, 10.41, 2.28)
    q.box(0, 0, Z - 21.1, 21, 28.36, 6.25, black, 0.93)
    u = q.shift(0, 0, Z, -90, 90)
    u.disc(0, 0, -4, 20.61, 39.0, steelblue, 0.77)
    u.box(0, 0, -14.3, 44, 43.1, 17, black, 3.12)
    u.disc(0, 0, 13.62, 19.83, 15.84, matte, 0.57)
    u.grip(0, 0, 12.88, 21.32, 8.83, black, 78, 0.38)
    u.disc(0, 0, 21.63, 18.22, 1.36, hard, 0.35)
    u.sleeve(0, 0, 23.78, 13.67, 18.71, 3.27, black, 0.21)
    u.disc(0, 0, 22.68, 13.93, 0.86, optic, 0.22)
    u.sleeve(0, 0, 24.21, 12.11, 14.02, 1.77, steelblue, 0.26)
    for w in (-14.4, 14.4):
        u.box(w, 0, 25.44, 1.49, 0.88, 0.09, void, 0.041)
    d = u.shift(0, 21.6, -14.0, tilt=-90)
    plate(
        d, 0, 0, 0, 34.0, 13.04, "RETURN", "f   /   62 mm", surface=silver, ink=jet, riveted=False
    )
    t = u.shift(19.98, 0, -13.0, bank=90)
    coax(t, 0, 0, 2.15, matte, 0.59)
    # Rear service route clears the tops of both reference stacks.
    b = Plane(r, None, "xyz", (0, 0, 0))
    t0 = t.shift(0, 0, 16.29).origin
    t1 = t.shift(0, 0, 41.2).origin
    b.wire(
        [
            t0,
            t1,
            (t1.x - 55, t1.y - 3, 85),
            (209, -618, 41),
            (176, -609, 2.18),
            (121, -580, 2.18),
            (82, -568, 2.18),
            (-120, -560, 2.18),
            (-271, -570, 2.18),
            (-329, -580, 2.18),
            (-365, -578, -5.14),
            (-402, -574, -27.4),
            (-424, -573, -56.63),
            (-437, -570, -125),
        ],
        1.98,
        cable,
        "Return sight lead",
    )
