"""Eddy-current probe trainer. A moving shoe pair scans flush fastener rows.
The display reports measured contact, not an electromagnetic flaw signal.
"""

from math import sin, cos, pi
from .machining import Plane, face, regular, recolor, radius
from .structure import base, navy, slate, saffron, sol, stop, etched, trunk, foam
from .tooling import plate, serial, coax
from .atelier import paper, al, black, rubber, mat, void
from .surfaces import (
    resin,
    hard,
    brass,
    bronze,
    steelblue,
    jet,
    matte,
    indigo,
    oxide,
    silver,
    nickel,
    phos,
    sea,
    alloy,
    crystal,
)
from .edition import show, variable

scrub = alloy("Dull aluminium / face milled", "A1A7A9", 0.352, 0, 0.42)
dural = alloy("Set rivet / light burnish", "736F65", 0.289, 1, 0.37)
shoe = mat("PTFE / wear layer", "E4DBC6", 0.009, 0.459, 49)
rail = mat("Probe housing / dark resin", "202635", 0.12, 0.395, 87)
screen = mat("ECT / field display", "111F25", 0.031, 0.283, 0, 0.102)
white = mat("ECT / high contrast", "E2F9FC", 0.035, 0.28, 0, 1.68)
yellow = mat("ECT / marker", "FACA4B", 0.032, 0.31, 0, 1.4)
cover = crystal("Sunlight / antiglare", "C0E2E9", 0.95, 0, 1.405, 0.137)


def countersink(p):
    # The solver uses a relieved 8 mm square opening around the round head.
    # Render the four recess corners below the bearing plane, with 14 um
    # radial clearance on the visible head. No shoe runs on this relief.
    verts = []
    faces = []
    N = 128
    for i in range(N):
        u, v = cos(i * 2 * pi / N), sin(i * 2 * pi / N)
        limit = 3.9996 / max(abs(u), abs(v))
        for R, z in ((3.994, -6.984), (limit, -6.984), (limit, -0.005), (3.994, -0.005)):
            verts.append((0.1 * R * u, 0.1 * R * v, 0.1 * z))
        for a in range(4):
            b = (a + 1) % 4
            I = 4 * i
            J = 4 * ((i + 1) % N)
            faces.append((I + a, J + a, J + b, I + b))
    p.attach(regular("Flush corner inlays", verts, faces, scrub), "Flush corner inlays")


def coupon(r):
    p = base(r, "mat", "ECT")
    radius(r, "backer", 1.35)
    recolor(r, "backer", slate)
    for n in r.byname:
        if n.startswith(("flat-", "runout")) or (
            n.startswith("flush") and n.count("/") == 2 and not n.endswith("/stem")
        ):
            radius(r, n, 0.0018, 2)
            recolor(r, n, scrub)
    p = Plane(r, "backer", "top", (343, 0, 26))
    for j in range(2):
        q = p.shift(v=70 * j)
        tone = stop if not j else navy
        for i, y in enumerate(range(-90, 91, 30)):
            n = f"flush{j}/{i}"
            recolor(r, n, dural)
            radius(r, n, 0.089)
            a = face(r, n)
            countersink(q.shift(-y))
            a.sleeve(0, 0, 0.002, 3.51, 3.657, 0.005, oxide, 0.001, n=80)
            a.disc(0, 0, 0.002, 0.24, 0.006, steelblue, 0.001, n=32)
            a.sleeve(0, 0, 0.003, 0.234, 0.336, 0.004, oxide, 0.001, n=48)
            q.line(-y, -21.8, -y, -25.9, 0.012, 0.22, tone)
            q.label(f"{i + 1:02d}", -y, -29.22, 0.014, 3.85, etched, True)
        for s in (-1, 1):
            q.line(s * 102, -25, s * 102, -21, 0.012, 0.42, tone)
            q.line(s * 102, 21, s * 102, 25, 0.012, 0.42, tone)
            q.line(s * 102, -4, s * 102, 4, 0.013, 0.36, tone)
            q.line(s * 102, -0.08, s * 99, -0.08, 0.014, 0.36, tone)
            q.line(s * 102, -0.08, s * 105, -0.08, 0.014, 0.36, tone)
            q.label("IN" if s > 0 else "OUT", 106 * s, -28, 0.014, 3.88, tone, True)
            q.box(s * 143, -29, 0.015, 14.6, 10.6, 0.024, tone, 0.011)
            q.label("A" if not j else "B", s * 143, -29, 0.036, 8.84, paper, True)
        q.line(-102, 23.1, 102, 23.1, 0.016, 0.19, etched)
        for u in range(-100, 101, 5):
            q.line(
                u,
                23.1,
                u,
                23.1 + (4 if u % 30 == 0 else 2.6 if u % 10 == 0 else 1.4),
                0.014,
                0.18,
                etched,
            )
            if u % 30 == 0:
                q.label(str(-u), u, 29.47, 0.021, 3.39, etched, True)
        for a in (-1, 1):
            q.line(-116, 23.21, -111.26, 23.21 + a * 1.96, 0.016, 0.42, tone)
        q.line(-116, 23.21, -101, 23.21, 0.016, 0.44, tone)
        q.label("Y   /   mm", 126, 24.28, 0.024, 3.61, etched, True)
    q = face(r, "flat-A")
    q.label("FLUSH    /    ECT     07", 81.23, -14.43, 0.021, 5.07, etched, True)
    q.label("P   30   mm     |     204   mm", 6.26, -14.43, 0.022, 4.28, etched)
    q.label("M I L L I    /    N D T", -79, -14.43, 0.021, 4.49, etched, True)
    for s in (-1, 1):
        for v in (-54, 6, 105):
            p.bolt(151.33 * s, v, -0.03, 2.17, steelblue, 0.22)
    # Front strip, clear of both sweep tracks and the probe nest.
    a = Plane(r, "mat", "top", (225, 6, 7))
    plate(
        a,
        0,
        0,
        0,
        146,
        23,
        "SURFACE   INSPECTION",
        "M I L L I       /       SLIDING   PROBE       •       S23",
        trunk,
    )
    serial(a, 122.5, 0, 0, 58, 18, "23-071  •  EC   /   A")
    q = face(r, "holder")
    recolor(r, "holder", trunk)
    radius(r, "holder", 2.08)
    for s in (-1, 1):
        q.line(-12, 26 * s, 12, 26 * s, 0.013, 0.39, sol)
        q.line(-12, 26 * s, -12, 21 * s, 0.013, 0.388, sol)
        q.line(12, 26 * s, 12, 21 * s, 0.013, 0.388, sol)
        q.label("TX" if s < 0 else "RX", 0, 23.64 * s, 0.012, 3.48, paper, True)
    face(r, "holder", "front").label("E C T    /    2 8", 0, 0, 0.02, 4.29, paper, True)


def carriage(r):
    recolor(r, "grip", rail)
    radius(r, "grip", 0.62)
    recolor(r, "separator", silver)
    radius(r, "separator", 0.09)
    p = face(r, "grip")
    for s in (-1, 1):
        # The outboard cap lands have clearance from both finger pads.
        n = "transmit" if s < 0 else "receive"
        k = n + "/cap"
        radius(r, k, 0.76)
        recolor(r, k, navy)
        q = face(r, k)
        q.box(0, 0, 0.041, 22.67, 7.32, 0.089, slate, 0.044)
        for x in (-9, 9):
            q.bolt(x, 0, 0.07, 0.92, hard, 0.113)
        q.label("TX" if s < 0 else "RX", 0, 0.14, 0.132, 4.15, sol if s < 0 else paper, True)
        # Micro-machined guard, thin copper winding and two spring dowels.
        a = face(r, n + "/shoe")
        radius(r, n + "/shoe", 0.137)
        recolor(r, n + "/shoe", shoe)
        recolor(r, n + "/coil", bronze)
        radius(r, n + "/coil", 0.026, 3)
        a.sleeve(0, 0, 0.134, 4.663, 4.781, 0.272, brass, 0.042, n=64)
        a.disc(0, 0, 0.287, 4.52, 0.136, jet, 0.065)
        for sign in (-1, 1):
            a.disc(6.49 * sign, 0, 0.146, 1.921, 0.296, slate, 0.061)
            a.disc(6.49 * sign, 0, 0.78, 1.361, 1.303, nickel, 0.062)
            a.sleeve(6.49 * sign, 0, 0.249, 1.417, 1.682, 0.166, brass, 0.055, n=40)
            q = face(r, k, "left" if sign < 0 else "right")
            q.line(-3.36, 7.58, 3.36, 7.58, 0.016, 0.372, sol if s < 0 else paper)
            q.label("TX" if s < 0 else "RX", 0, -5.41, 0.017, 3.67, paper, True)
        p.line(-10.65, s * 9.53, 10.65, s * 9.53, 0.021, 0.311, sol)
        p.label("ECT    28" if s < 0 else "M I L L I", 0, s * 5.88, 0.016, 3.11, paper, True)
    q = face(r, "transmit/cap", "front")
    q.box(0, 0, 0.037, 22.08, 18.46, 0.075, rail, 0.032)
    q.label("T X", 0, 2.34, 0.082, 5.37, paper, True)
    q.label("E C   /   2 8", 0, -2.26, 0.082, 2.36, paper)
    q.line(6.49, 6.2, -6.49, 6.2, 0.092, 0.486, sol)
    q.line(-6.49, 6.2, -4.39, 7.3, 0.092, 0.486, sol)
    q.line(-6.49, 6.2, -4.39, 5.1, 0.092, 0.486, sol)
    q.bolts(9.24, 7.33, 0.742, 0.065, m=oxide, raised=0.154)
    q.line(-4.76, -5.49, 4.76, -5.49, 0.099, 0.334, sol)
    recolor(r, "exit", steelblue)
    radius(r, "exit", 0.27)
    q = Plane(r, "exit", "rear")
    q.grip(0, 0, 0, 4.868, 2.35, hard, 41, 0.133)
    q.sleeve(0, 0, 2.06, 4.706, 4.841, 0.35, black, 0.072)
    q = Plane(r, "boot", "rear")
    recolor(r, "boot", rubber)
    radius(r, "boot", 0.32)
    for j in range(6):
        q.sleeve(0, 0, -5.81 + j * 2.026, 3.381, 4.022 - 0.072 * j, 1.05, rubber, 0.209, n=42)
    q.disc(0, 0, 7.31, 2.761, 1.41, rubber, 0.397)
    q.disc(0, 0, 8.08, 1.98, 0.71, indigo, 0.19)
    # No printing, cladding or added thickness on the 25.4 mm gripping surfaces.


def display(r, q):
    # Position and loading only. No generated electromagnetic test response.
    p = q.shift(-21, 0, 3.16)
    p.box(0, 0, -0.68, 153, 98, 2.21, trunk, 1.03)
    p.box(0, 0, 0.67, 147.91, 92.79, 1.1, screen, 0.506)
    p.box(0, 0, 2.038, 149, 93.62, 0.82, cover, 0.386)
    z = 1.271
    p.label("E C T    /    S C A N", -46.4, 39.86, z, 5.96, white, True)
    p.label("CONTACT", 28.86, 39.86, z, 5.56, phos, True)
    p.line(-68.97, 34.84, 68.97, 34.84, z, 0.39, white)
    # Three lines of text from the logged frame, with an individually addressed
    # character for each place. All values checked again after reopening.
    for title, x, k, color in (("TX", -35.85, "left", phos), ("RX", 35.85, "right", yellow)):
        p.label(title, x - 24.22, 21.15, z, 7.26, color, True)
        p.label("N", x + 24.42, 20.95, z, 6.33, white, True)
        p.line(x - 29.69, 10.93, x + 29.69, 10.93, z, 0.413, color)
    p.line(0, 29, 0, 14, z, 0.32, white)
    p.label("POS.   Y", -45.36, -2.04, z, 7.34, white, True)
    p.label("mm", 50, -1.36, z, 7.57, white)
    for k, x, y, size, pitch, col, fmt in (
        ("left", -35.36, 21.19, 15.63, 8.88, phos, ".2f"),
        ("right", 36.34, 21.19, 15.63, 8.88, yellow, ".2f"),
        ("y", 6, -1.07, 15.22, 9.6, white, "+06.1f"),
    ):
        rows = [format(d[k], fmt) for d in r.readings]
        n = len(rows[0])
        assert all(len(s) == n for s in rows), (k, set(map(len, rows)))
        for j in range(n):
            for c in sorted({s[j] for s in rows}):
                a = p.label(c, x + pitch * (j - (n - 1) * 0.5), y, z, size, col, True)
                a["ect_key"] = k
                a["ect_index"] = j
                a["ect_char"] = c
                show(r, a, [s[j] == c for s in rows])
    p.line(-61.2, -24.1, 61.2, -24.1, z, 0.44, white)
    for n in range(-9, 10):
        x = -6 * n
        if n % 3 == 0:
            p.sleeve(x, -24.1, z + 0.038, 1.297, 2.224, 0.053, yellow, 0.018, n=28)
            p.label(str(4 + n // 3), x, -31.8, z, 5.63, white, True)
        else:
            p.line(x, -23.9, x, -26.14, z, 0.377, white)
    for s in (-1, 1):
        p.line(61.2 * s, -20.94, 61.2 * s, -27.86, z, 0.55, phos)
        p.label("IN" if s > 0 else "OUT", 61.84 * s, -38.33, z, 4.43, phos, True)
    p.label("204    mm", -1, -39.33, z, 4.81, white)
    c = p.shift(0, -16.66, z + 0.071, 180).disc(0, 0, 0, 3.06, 0.111, phos, 0.021, n=3)
    c["assembly"] = "graphic"
    c["ect_origin"] = list(c.location)
    c["ect_scale"] = [-0.06, 0, 0]
    variable(
        r, c, "location", [list(c.location + p.basis.col[0] * (-0.06 * d["y"])) for d in r.readings]
    )
    show(r, c, [abs(d["y"]) <= 102.0 for d in r.readings])


def instrument(r):
    # Rugged field case, fold-out buffers, keypad and dedicated single probe input.
    p = Plane(r, None, "front", (651, -30, 79.5))
    for side in (-1, 1):
        for z in (-24, -99):
            p.box(side * 93, -73.1, z, 36, 12.8, 27, rubber, 4.22)
    p.box(0, 0, -61.6, 246, 134, 120.2, saffron, 12.81)
    p.box(0, 0, -86.73, 247.4, 135.68, 9.61, trunk, 4.34)
    p.box(0, 0, -81.67, 246.93, 134.73, 1.77, slate, 0.87)
    p.box(0, 0, -5.3, 243.5, 133.57, 12.36, saffron, 6.04)
    for sign in (-1, 1):
        p.box(sign * 118, 0, -60.88, 19, 139.1, 128.73, trunk, 8.06)
        for k in range(7):
            p.box(sign * 119, 0, -25.84 - 7.84 * k, 18.97, 140.6, 3.4, rubber, 1.62)
        a = p.shift(sign * 127.1, 0, -61, bank=sign * 90)
        a.disc(0, 0, 0.92, 16.64, 2.74, resin, 1.364)
        a.sleeve(0, 0, 2.36, 7.76, 14.56, 2.08, slate, 0.86)
        a.bolt(0, 0, 2.13, 5.04, oxide, 0.733)
    p.box(0, 0, 1.55, 217.44, 124.53, 1.79, rail, 0.775)
    q = p.shift(w=2.46)
    q.bolts(101.67, 54.87, 1.991, m=oxide, raised=0.28, drive="cross")
    q.label("M I L L I", -75.3, 54.21, 0.094, 7.36, paper, True)
    q.label("E C T      /      SCAN   MONITOR", -5.4, 54.36, 0.092, 5.89, paper, True)
    q.label("E C   2 8", 74.99, 54.54, 0.091, 5.28, sol, True)
    q.label("D U A L     S H O E      /      2 8    mm", -36, -54.4, 0.079, 4.45, al, True)
    display(r, q)
    for j, name in enumerate(("ZERO", "REF", "GAIN", "POS", "HOLD", "SAVE")):
        x = 69.27 + 18.79 * (j % 2)
        y = 37.61 - 12.37 * (j // 2)
        q.box(x, y, 0.7, 17.66, 11.53, 1.34, void, 0.65)
        q.box(x, y, 1.88, 15.7, 9.3, 2.84, sea if j == 1 else resin, 1.374)
        q.label(name, x, y, 3.37, 4.12, paper, True)
    a = q.shift(78.55, -11.32)
    a.disc(0, 0, 0.57, 14.53, 1.28, matte, 0.613)
    a.sleeve(0, 0, 1.08, 12.88, 13.68, 0.58, silver, 0.233)
    a.disc(0, 0, 5.8, 11.88, 10.7, rubber, 2.44)
    a.grip(0, 0, 7.5, 12.31, 6.43, trunk, 67, 0.53)
    a.disc(0, 0, 11.21, 10.87, 1.18, slate, 0.56)
    a.label("ENTER", 0, 0, 11.88, 4.51, paper, True)
    a.line(-15.48, 1.43, -12.93, 1.43, 1.01, 0.52, al)
    a.line(13.19, 1.43, 15.7, 1.43, 1.01, 0.52, al)
    a.line(14.49, 0.12, 14.49, 2.68, 1.01, 0.52, al)
    q.line(61, -29.7, 96.3, -29.7, 0.061, 0.38, al)
    q.label("PROBE", 67.54, -42.34, 0.067, 4.59, paper, True)
    coax(q, 87.7, -42.3, 0.04, indigo, 0.99)
    # Short jumper runs from the strain relief to the counterbalanced mast.
    p = Plane(r, None, "top", (0, 0, 0))
    p.wire(
        [
            (177, 491, 93),
            (177, 500, 94),
            (172.1, 521, 87),
            (160.4, 542, 66),
            (139, 565, 43.55),
            (122, 583, 37.22),
            (117.7, 604, 37.2),
            (117.7, 625, 37.2),
        ],
        0.9,
        indigo,
        "ECT   /   return",
    )
    recolor(r, "cable-stay", rubber)
    radius(r, "cable-stay", 1.18)
    q = p.shift(177, 491, 7)
    q.disc(0, 0, 2.28, 16.88, 4.61, matte, 0.88)
    q.disc(0, 0, 5.87, 10.12, 3.66, hard, 0.47)
    q.grip(0, 0, 10.67, 8.081, 8.82, slate, 49, 0.31)
    q.sleeve(0, 0, 79.16, 4.766, 8.01, 2.08, saffron, 0.316)
    q.disc(0, 0, 86.22, 2.46, 0.71, indigo, 0.291)
    for i in range(4):
        q.shift(a=i * 90).bolt(13.33, 0, 4.53, 1.57, oxide, 0.354)
    q = p.shift(30, 716, 146.52)
    serial(q, -48, 8.45, 0, 63.48, 14.99, "MILLI     •     EC 28    /   23.04")
    for i in range(14):
        q.box(52, 5.2 + i * 3.02, 0.035, 45.4, 1.58, 0.09, etched, 0.043)
    # Battery instrument. There is no hidden mains lead.


def fieldkit(r):
    p = Plane(r, None, "top", (453, -416, 0), turn=-6)
    p.box(0, 0, 16.5, 211, 151, 33, trunk, 6.527)
    p.box(0, 0, 30.3, 208, 148, 7.11, slate, 3.471)
    p.box(0, 0, 33.49, 200, 141, 5.87, foam, 2.7)
    for s in (-1, 1):
        p.box(63 * s, -76.11, 20.17, 32.5, 7, 23, trunk, 2.45)
        p.box(63 * s, -80.48, 22, 26.71, 3.78, 12.48, saffron, 1.34)
        p.box(s * 53, 75.44, 23.78, 41.95, 5.81, 13.62, black, 2.62)
    for j in range(3):
        q = p.shift(0, 45 - j * 34, 36.425)
        q.box(0, 0, 0.355, 179, 31, 0.71, void, 0.251)
        q.box(0, 0, 2.733, 175, 27, 4.784, scrub, 1.137)
        for i in range(5):
            u = (2 - i) * 26
            q.disc(u, 0, 5.122, 4.29, 0.218, steelblue, 0.089)
            q.disc(u, 0, 5.217, 4.03, 0.179, dural, 0.081)
            q.disc(u, 0, 5.31, 0.21, 0.019, etched, 0.008, n=24)
            q.line(u, -8.16, u, -11.58, 5.15, 0.22, stop)
        q.label("P  26", 74.5, 0, 5.144, 4.61, jet, True)
        q.label("REF " + str(j + 1), -74.62, 0.045, 5.144, 4.47, jet, True)
    plate(
        p,
        -19.34,
        -52.17,
        36.43,
        121,
        19,
        "E C T    /    PLATES",
        "26    mm    PITCH    •    TRAINING   SET",
        navy,
    )
    serial(p, 61.75, -52.87, 36.43, 34, 12, "R  /  03")


def eddy(r):
    coupon(r)
    carriage(r)
    instrument(r)
    fieldkit(r)
