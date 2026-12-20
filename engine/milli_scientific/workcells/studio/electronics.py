"""Passive electronics benches in solver millimetres. No external fabrication dependencies."""

from math import sin, cos, radians, degrees, atan2, pi
import numpy as np
from .machining import Plane, face, pos, half, radius, recolor, hide, hideone, regular
from .atelier import (
    al,
    black,
    steel,
    coal,
    paper,
    cable,
    ivory,
    led,
    amber,
    rubber,
    void,
    mat,
    coat,
)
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
    epoxy,
    pcb,
    alloy,
    lacquer,
)
from .tooling import plate, serial, numeric, coax, collar
from .dimensions import retouch, tap, sapphire, shadow
from .edition import show
from .readers import side
from .accessories import bin_tray

egray = lacquer("Meter ABS / slate", "353D45", 0.04, 0.39)
teal = lacquer("Spatter coat / ESD", "0C4D46", 0.16, 0.409)
boot = mat("Yellow moulded holster", "E0A226", 0.04, 0.568, 52)
redmat = mat("Probe red · PVC", "B91F19", 0.06, 0.42, 45)
ceramic = mat("MLCC / tan", "BB8F62", 0.035, 0.39)
solder = alloy("Lead-free solder", "C8C8C2", 0.336)
enamel = coat(mat("Vinyl enamel mask", "116649", 0.18, 0.34, 32), 0.27, 0.19)
dark = coat(mat("4 layer mask · evergreen", "0D4838", 0.13, 0.34, 34), 0.24, 0.25)
enameled = coat(mat("ENIG under resist", "206749", 0.42, 0.33, 34), 0.44, 0.19)
copper = alloy("Machined copper", "BF7947", 0.244)
smoke = mat("Carbon / keys", "24282B", 0.08, 0.43, 33)


def board_edge(r, n, coating=dark):
    p = face(r, n)
    w, d, h = half(r, n)[[1, 0, 2]]
    recolor(r, n, coating)
    radius(r, n, 0.125)
    for s in (-1, 1):
        p.box(0, d * s, -h, 2 * w - 0.09, 0.025, 2 * h - 0.15, pcb, 0.009)
        p.box(w * s, 0, -h, 0.025, 2 * d - 0.09, 2 * h - 0.15, pcb, 0.009)
        for z in (-h * 0.42, -h * 1.58):
            p.box(0, (d + 0.012) * s, z, 2 * w - 0.114, 0.025, 0.032, bronze, 0.009)
            p.box((w + 0.012) * s, 0, z, 0.025, 2 * d - 0.167, 0.032, bronze, 0.009)
    return p


def silk(q, x, y, w, d, ref=None, col=paper):
    q.strokes(
        [
            (x - w / 2, y - d / 2, x + w / 2, y - d / 2, 0.17),
            (x + w / 2, y - d / 2, x + w / 2, y + d / 2, 0.17),
            (x + w / 2, y + d / 2, x - w / 2, y + d / 2, 0.17),
            (x - w / 2, y + d / 2, x - w / 2, y - d / 2, 0.17),
        ],
        0.024,
        col,
        0.014,
    )
    if ref:
        q.label(ref, x, y + d / 2 + 1.51, 0.04, 1.51, col, True)


def track(q, pts, width=0.269, m=enameled, z=0.016):
    q.strokes([(x, y, u, v, width) for (x, y), (u, v) in zip(pts, pts[1:])], z, m, 0.016)


def vias(q, pts, d=0.58):
    for x, y in pts:
        q.sleeve(x, y, 0.021, d * 0.48, d * 0.91, 0.027, gold, 0.006, n=18)
        q.disc(x, y, 0.013, d * 0.494, 0.023, jet, 0.005, n=16)


def chip(q, x, y, code="103", name=None, tilt=0, size=1):
    p = q.shift(x, y, 0, a=tilt)
    f = size
    for j in (-1, 1):
        p.box(j * 1.41 * f, 0, 0.09, 0.99 * f, 1.79 * f, 0.18, solder, 0.087)
        p.box(j * 1.34 * f, 0, 0.39 * f, 0.5 * f, 1.56 * f, 0.77 * f, nickel, 0.091)
    p.box(0, 0, 0.404 * f, 2.22 * f, 1.55 * f, 0.68 * f, black if code else ceramic, 0.068)
    if code:
        p.label(code, 0, 0, 0.764 * f, 0.912 * f, paper, True, fit=1.95 * f)
    if name:
        p.label(name, 0, -2.02 * f, 0.042, 1.22 * f, paper)


def dip(q, x, y, words, ref="U1", n=8, pitch=1.27):
    p = q.shift(x, y)
    d = n * pitch
    silk(p, 0, 0, 9.3, d + 0.42, ref)
    p.box(0, 0, 1.12, 5.27, d - 0.21, 1.63, resin, 0.28)
    p.box(0, 0, 1.74, 4.92, d - 0.54, 0.61, smoke, 0.25)
    p.disc(-1.62, d / 2 - 1.22, 2.019, 0.46, 0.071, black, 0.03)
    p.disc(-4.9, d * 0.5 - 0.58, 0.036, 0.36, 0.044, paper, 0.011)
    for s in (-1, 1):
        for i in range(n):
            v = (i - (n - 1) * 0.5) * pitch
            p.box(s * 3.69, v, 0.131, 1.44, 0.75, 0.24, solder, 0.104)
            p.box(s * 3.48, v, 0.594, 0.409, 0.49, 1.023, hard, 0.117)
            p.box(s * 2.92, v, 1.029, 1.35, 0.5, 0.258, nickel, 0.094)
    for j, t in enumerate(words):
        p.label(t, -0.94 + 1.47 * j, 0, 2.061, 1.172, silver, False, 90, fit=d - 2.11)


def binding(q, x, y, z, color, tag=None, scale=1.0):
    p = q.shift(x, y, z)
    f = scale
    p.disc(0, 0, 0.23 * f, 7.86 * f, 0.57 * f, jet, 0.12)
    p.disc(0, 0, 2.98 * f, 7.27 * f, 5.97 * f, color, 0.71)
    p.sleeve(0, 0, 6.83 * f, 2.5 * f, 6.67 * f, 3.1 * f, color, 0.41)
    p.sleeve(0, 0, 6.77 * f, 1.97 * f, 2.74 * f, 3.18 * f, brass, 0.21)
    p.disc(0, 0, 6.18 * f, 1.98 * f, 0.57 * f, void, 0.12)
    p.grip(0, 0, 5.19 * f, 7.3 * f, 3.79 * f, color, 46, 0.31 * f)
    if tag:
        p.label(tag, 0, -11.04 * f, 0.061, 3.56 * f, paper, True)


def plateboard(r, n, ref, warn):
    h, d, z = half(r, n)[[1, 0, 2]]
    q = face(r, n)
    radius(r, n, min(3.56, z * 0.73))
    recolor(r, n, smoke)
    for i in (-1, 1):
        q.line(-h + 8.6, i * (d - 5.21), h - 8.6, i * (d - 5.21), 0.038, 0.53, oxide)
        q.line(i * (h - 5.21), -d + 8.21, i * (h - 5.21), d - 8.21, 0.038, 0.53, oxide)
    q.bolts(h - 10.33, d - 10.48, 1.87, 0, m=hard, drive="cross", raised=0.21)
    plate(q, -h + 65, -d + 24.32, 0.05, 89.33, 19.74, ref, warn, steelblue, paper)
    q.label("M I L L I", h - 44, -d + 23.43, 0.074, 6.02, silver, True)
    return q


def smallkey(p, u, v, w, dx, dy, txt, c=matte, ink=paper):
    p.box(u, v, w + 0.38, dx + 1.35, dy + 1.17, 1.17, jet, 0.46)
    p.box(u, v, w + 1.26, dx, dy, 2.63, c, 1.23)
    p.label(txt, u, v, w + 2.673, dy * 0.43, ink, True, fit=dx * 0.91)


def dialknob(p, x, y, z, r, d, dot=True, color=matte):
    p.disc(x, y, z + 0.17, r + 0.64, 0.511, jet, 0.17)
    p.disc(x, y, z + d * 0.51, r * 0.943, d, color, min(0.8, d * 0.24))
    p.grip(x, y, z + d * 0.49, r, d * 0.85, color, 47, 0.375)
    p.disc(x, y, z + d, r * 0.848, 0.818, resin, 0.26)
    if dot:
        p.line(x, y + r * 0.47, x, y + r * 0.82, z + d + 0.44, 0.52, paper, 0.078)


def indicator(p, x, y, z, r, ref, m=led):
    p.disc(x, y, z + 0.052, r * 1.4, 0.26, void, 0.091)
    p.disc(x, y, z + 0.172, r, 0.664, m, 0.224)
    p.label(ref, x, y - r - 2.59, z + 0.08, 2.58, paper, True)


def continuity_board(r):
    top = plateboard(r, "ESD", "TWO POINT    /    DMM", "CONTINUITY      •      LOW VOLTAGE")
    for i in (-1, 1):
        for j in (-1, 1):
            n = f"screw{i}{j}"
            p = face(r, n)
            radius(r, n, 0.14)
            p.bolt(0, 0, -0.094, 2.45, hard, 0.19, "cross")
            p.sleeve(0, 0, -1.3, 2.64, 4.08, 0.51, oxide, 0.083)
            n = f"riser{i}{j}"
            p = Plane(r, n)
            p.disc(0, 0, 0, 4.96, 7.11, brass, 0.22, n=6)
    p = face(r, "cradle")
    radius(r, "cradle", 1.74)
    p.bolts(138, 64, 1.8, 0, raised=0.25)
    p = board_edge(r, "mask")
    for j in (-1, 1):
        p.line(-117.88, 57.6 * j, 117.88, 57.6 * j, 0.034, 0.39, paper)
        p.line(-125.86, 39.65 * j, -125.86, 50.7 * j, 0.029, 0.184, paper)
    p.label("M I L L I", -103, 46.73, 0.041, 6.81, paper, True)
    p.label("PAD MATRIX    /    3 × 5", -103, 39.76, 0.048, 2.68, paper)
    p.label("S16     REV. B", 108, 46.8, 0.054, 3.54, paper, True)
    p.label("CONTINUITY TEST   /   4 mm", 105.4, 40.9, 0.056, 2.63, paper)
    p.label("PASSIVE      /      30 TEST POINTS", 0, -51.7, 0.057, 4.6, paper, True)
    p.label("TWO PROBE", 0.04, -43, 0.073, 3.78, paper)
    p.strokes([(x, -51.23, x * 3.21, -51.23, 0.34) for x in (-37, 37)], 0.019, paper)
    for idx, tag in enumerate(("positive", "common")):
        a, b = ((-95.0, -2.0), (95.0, -10.0))[idx]
        side = 1 - 2 * idx
        s = p.shift(a, b)
        for n in range(15):
            k = tag + "/pad" + str(n)
            recolor(r, k, gold)
            u = 3.3 * (1 - n % 3)
            v = 3.3 * (n // 3 - 2)
            # Each 2 mm ENIG land is the measured target. Mask openings sit
            # outside these edges, and there is no fictitious success indication.
            s.sleeve(u, v, 0.011, 1.019, 1.199, 0.018, jet, 0.002, n=44)
            if abs(u) > 1:
                # Fan-out from the outside row.
                sg = 1 if u > 0 else -1
                track(
                    s,
                    [
                        (u + 0.96 * sg, v),
                        (sg * 7.58, v),
                        (sg * (10.38 + 1.52 * (n // 3)), v - 2.84),
                        (sg * (13.1 + 1.55 * n // 3), v - 2.84),
                    ],
                    0.294,
                )
            else:
                track(
                    s, [(0, v), (0, v + 1.58), (5 * side, v + 1.58), (9.75 * side, v + 5.14)], 0.255
                )
        for sign in (-1, 1):
            k = tag + "/fiducial" + str(sign)
            recolor(r, k, nickel)
            s.sleeve(-14 * sign, 14, 0.014, 1.61, 2.29, 0.018, jet, 0.005, n=44)
            s.sleeve(-14 * sign, 14, 0.016, 2.53, 2.67, 0.022, paper, 0.005, n=56)
        # Contacts are addressed by row and column, never highlighted by outcome.
        silk(s, 0, 0, 11.25, 18.21)
        for j, t in enumerate("ABCDE"):
            s.label(t, -7.04, -6.6 + 3.3 * j, 0.036, 1.58, paper, True)
        for j in range(3):
            s.label(str(3 - j), 3.3 * (j - 1), 10.59, 0.03, 1.58, paper, True)
        s.label("TP +" if not idx else "COM", 0, 15.72, 0.047, 3.18, paper, True)
        s.label("Ø 2.0", 0, -13.48, 0.047, 2.27, paper, True)
        s.label("P1" if not idx else "P2", 0, -18.01, 0.047, 3.61, paper, True)
        for sign in (-1, 1):
            vias(s, [(sign * (13.1 + 1.55 * j), 3.3 * (j - 2) - 2.84) for j in range(5)], 0.5)
        for j in range(5):
            v = b + 3.3 * (j - 2) - 2.84
            start = a + (13.1 + 1.55 * j) * side
            end = (26 - 1.69 * j) * side
            track(
                p,
                [
                    (start, v),
                    (start + side * 5.46, v),
                    (start + side * 10.93, v + 5.47),
                    (-55.74 * side + 2.02 * j, v + 5.47),
                    (end, v + 35.2),
                    (end, 26.47),
                ],
                0.43,
            )
        # Printed scale and registration pads are offset from the hand approach.
        silk(p, a, -36.97, 35.61, 7.5)
        for j in range(12):
            x = a + 2.54 * (j - 5.5)
            p.box(x, -36.97, 0.037, 1.26, 4.13, 0.052, gold, 0.013)
        p.label("J" + str(idx + 2), a - 20, -37.13, 0.047, 1.97, paper, True)
        for j in range(4):
            t = a + side * (28.81 + 6.61 * j)
            track(
                p,
                [(t, -23.4), (t, -17.21), (t + side * 3.13, -14.08), (t + side * 3.13, -8.93)],
                0.431,
            )
            chip(p, t, -25.49, ["000", "102", "472", "100"][j], "R" + str(1 + idx * 4 + j))
            chip(p, t, 25.92, None, "C" + str(1 + idx * 4 + j), 90)
            vias(p, [(t, -31.64), (t + side * 3.13, -13.7)])
        u = -36.11 * side
        dip(p, u, 29.7, ["1A", "SWITCH"], "U" + str(idx + 1), 6)
        for j in range(7):
            y = 24.23 - j * 3.53
            x = -56.28 * side
            p.box(x, y, 0.23, 3.73, 1.39, 0.46, solder, 0.163)
            p.box(x, y, 0.4, 3.25, 1.14, 0.5, gold, 0.145)
            track(p, [(x, y), (x + side * 4.66, y), (x + side * 8.84, y + 4.18)], 0.286)
        p.label(("SOURCE" if idx == 0 else "RETURN"), -54 * side, 39.54, 0.03, 3, paper, True)
        for j in range(9):
            x = side * (41.9 + 2.59 * j)
            p.box(x, -58.19, 0.047, 1.31, 5.49, 0.066, gold, 0.023)
            p.line(x, -55.48, x, -52.14, 0.021, 0.24, enameled)
    # Four-terminal low-value shunt. Its stamped strap and sense screws
    # occupy the top of the fixed, insulated block.
    retouch(r, [("shunt", egray, 1.21), ("socket", indigo, 1.33)])
    p = face(r, "shunt")
    for sign in (-1, 1):
        p.box(12.18 * sign, 0.05, 0.65, 7.73, 25.51, 1.41, copper, 0.41)
        for x in (-8.63, 8.63):
            p.bolt(12.21 * sign, x, 1.37, 2.57, hard, 0.75)
    p.box(0, 0, 1.46, 25, 7.72, 0.657, hard, 0.22)
    p.label("R004", 0, 0.0, 1.841, 2.13, jet, True)
    p.label("SHUNT", 0, -9.83, 0.062, 2.69, paper, True)
    q = face(r, "socket")
    q.box(0, 0, 0.058, 52.32, 11.16, 0.32, shadow, 0.13)
    for x in (-23, -14, -5, 5, 14, 23):
        q.box(x, 0, 0.318, 7.23, 9.82, 0.57, azure, 0.24)
        q.bolt(x, 0, 0.659, 2.46, hard, 0.29, "slot")
    q = face(r, "socket", "front")
    for x in (-23, -14, -5, 5, 14, 23):
        q.box(x, 1.7, 0.119, 5.82, 6.03, 0.526, jet, 0.146)
        q.disc(x, 1.83, 0.4, 1.96, 0.185, brass, 0.096)
        q.disc(x, 1.83, 0.482, 1.41, 0.138, void, 0.06)


def dmm_panel(r):
    retouch(
        r,
        [
            ("meter/base", boot, 4.42),
            ("meter/shell", egray, 4.83),
            ("meter/switch", shadow, 0.63),
            ("meter/pointer", resin, 1.93),
            ("meter/case", egray, 2.91),
        ],
    )
    show(
        r, r.byname["meter/decimal"], [min(m["correct0"], m["correct1"]) > 0.06 for m in r.readings]
    )
    numeric(r, "DIGITAL  MULTIMETER", "Ω", "CONTINUITY", teal)
    lcd = face(r, "meter/window")
    lcd.label("CONT", -34.73, 13.416, 0.056, 2.59, egray, True)
    lcd.label("Ω", 37.98, 13.226, 0.049, 3.33, egray, True)
    for rad in (1.02, 1.72, 2.42):
        lcd.sleeve(
            -29.33, 13.401, 0.061, rad - 0.28, rad, 0.046, egray, 0.018, n=9, a=-35.8, span=71.6
        )
    p = Plane(r, "meter/base")
    p.box(0, 0, 3.51, 158.33, 120.3, 2.16, smoke, 1.02)
    p.box(0, -0.13, 10.79, 134.12, 116.04, 16.15, boot, 6.69)
    p.box(0, 0.24, 14.42, 121.45, 112.04, 18.74, boot, 6.49)
    for k in (-1, 1):
        p.box(65.35 * k, -0.03, 7.28, 15, 114.67, 14.46, boot, 5.17)
        for j in range(8):
            p.box(72.84 * k, -30.23 + j * 8.45, 8.01, 1.22, 4.67, 8.18, egray, 0.61)
        p.box(0, k * 54.51, 17.19, 108.33, 7.4, 14.81, boot, 3.22)
    # Fixed switching section and the seven-segment module share one outer housing.
    # The canvas is the recorded segment geometry. No independent readout is painted.
    q = Plane(r, "meter/shell")
    q.box(0, 25.16, 0.53, 110.48, 98.24, 17.16, egray, 4.54)
    q.box(0, 51.47, 4.26, 98.02, 54.61, 9.01, matte, 3.95)
    q.box(0, 22.3, 9.32, 106.52, 2.52, 1.56, shadow, 0.54)
    t = face(r, "meter/case")
    t.box(0, 0, 2.16, 83.92, 32.27, 0.684, sapphire, 0.323)
    q = face(r, "meter/shell")
    q.disc(0, 0, 0.043, 22.37, 0.136, shadow, 0.047)
    q.sleeve(0, 0, 0.155, 19.72, 20.22, 0.14, al, 0.061)
    q.sleeve(0, 0, 0.164, 18.48, 19.26, 0.19, boot, 0.04, n=46, a=74.33, span=31.34)
    # Real pointer points along the longitudinal dimension. The measured circuit
    # is an isolated, passive continuity load.
    for i, (angle, mark) in enumerate(
        [(183, "OFF"), (151, "V~"), (122, "V"), (90, "Ω"), (57, "nF"), (29, "Hz"), (-4, "mV")]
    ):
        a = radians(angle)
        c = cos(a)
        s = sin(a)
        q.line(
            18.66 * c,
            18.66 * s,
            20.65 * c,
            20.65 * s,
            0.317,
            0.59,
            boot if i == 3 else paper,
            0.086,
        )
        if i != 3:
            q.label(mark, c * 24.61, s * 23.39, 0.188, 3.07, paper, True)
    q.label("Ω", 0, 21.82, 0.291, 4.4, boot, True)
    q.label(")))", 5.22, 21.61, 0.291, 2.88, boot, True)
    q.label("SELECT", 0, -20.96, 0.25, 2.59, paper, True)
    p = Plane(r, "meter/switch")
    p.grip(0, 0, 0.22, 18.19, 5.34, matte, 68, 0.56)
    p.disc(0, 0, 3.31, 15.16, 0.863, black, 0.312)
    p = face(r, "meter/pointer")
    p.box(0, 0, 0.126, 7.23, 26.19, 0.97, jet, 0.39)
    p.strokes(
        [(-2.06, 8.41, 0, 12.22, 0.824), (2.06, 8.41, 0, 12.22, 0.824), (0, 6.73, 0, 11.86, 0.93)],
        0.68,
        boot,
        0.056,
    )
    for j in range(4):
        p.line(-2.39, -8.45 + j * 2.51, 2.39, -8.45 + j * 2.51, 0.69, 0.604, resin, 0.38)
    for i, (sign, color) in enumerate(((-1, redmat), (1, black))):
        j = "jack" + str(i)
        u = "plug" + str(i)
        x = sign * 38
        radius(r, j, 0.39)
        radius(r, u, 0.45)
        recolor(r, j, color)
        recolor(r, u, color)
        q.sleeve(x, 0, 0.16, 7.0, 8.62, 0.48, paper, 0.098)
        q.label("V   Ω" if i == 0 else "COM", x, -12.58, 0.135, 3.62, paper, True)
        q.label("+" if i == 0 else "–", x + sign * 11.3, 0.04, 0.176, 5.36, paper, True)
        k = Plane(r, j)
        k.sleeve(0, 0, 1.62, 5.33, 7.24, 0.71, color, 0.17)
        k.sleeve(0, 0, 2.69, 4.81, 5.92, 1.33, shadow, 0.13)
        p = Plane(r, u)
        p.sleeve(0, 0, -4.29, 4.37, 5.57, 1.69, color, 0.344)
        p.grip(0, 0, 1.89, 4.71, 6.57, color, 38, 0.21)
        p.disc(0, 0, 7.91, 4.51, 5.51, color, 0.74)
        p.shift(0, 0, 8.84, bank=90 * sign).disc(0, 0, 5.92, 3.73, 12.47, color, 0.56)
        cap = p.shift(0, 0, 8.84, bank=90 * sign)
        for z in (7.71, 9.24, 10.83, 12.44):
            cap.sleeve(0, 0, z, 2.18, 3.96 - 0.06 * (z - 8), 0.84, color, 0.18)
        # Round plug to the strain relief at the stationary support post.
        cord = wine if i == 0 else cable
        out = Plane(r, None, "top", (461, 0, 0))
        out.wire(
            [
                (sign * 48.39, 0, 58.84),
                (sign * 60.15, 0, 58.84),
                (sign * 79.73, -1.26, 46.07),
                (sign * 101.44, 4.12, 23.68),
                (sign * 128.04, 29.52, 10.8),
                (sign * 152.56, 52.34, 14.19),
                (sign * 175.11, 51.63, 36.47),
                (sign * 186.48, 51.52, 91.19),
                (sign * 188, 49.51, 118.35),
                (sign * 188, 45.77, 122),
            ],
            1.58,
            cord,
        )
        p = Plane(r, "tie/" + str(i))
        radius(r, "tie/top" + str(i), 1.08)
        p.sleeve(0, 0, -53.91, 4.45, 9.23, 6.19, steelblue, 0.62)
        p.sleeve(0, 0, -49.33, 4.48, 6.96, 3.0, hard, 0.39)
        p.sleeve(0, 0, 54.55, 4.33, 6, 3.47, cord, 0.47)
        p = face(r, "tie/top" + str(i))
        for j in (-1, 1):
            p.bolt(4.21 * j, 0, 0, 1.44, hard, 0.27)
        p.box(0, 0, 0.31, 5.33, 13.17, 1.87, color, 0.64)
        p = face(r, "tie/top" + str(i), "front")
        p.sleeve(0, 1.62, 0.34, 1.22, 2.59, 2.64, cord, 0.273)
    smallkey(q, -37.84, 15.32, 0.02, 16.01, 7.32, "HOLD", smoke)
    smallkey(q, 37.84, 15.32, 0.02, 16.01, 7.32, "REL", smoke)
    p = face(r, "meter/base", "front")
    p.box(0, 1.69, 0.08, 54.63, 6.74, 0.44, jet, 0.15)
    p.label("M I L L I     /     DM 16", 0, 1.69, 0.326, 2.36, paper, True)
    p = face(r, "meter/base")
    for sign in (-1, 1):
        for j in (-1, 1):
            p.bolt(74.6 * sign, 48.77 * j, -0.13, 2.1, matte, 0.15)


def dmm_probe(r, n, sg, color):
    path = lambda leaf: n + "/" + leaf
    retouch(
        r,
        [
            (path("tray"), matte, 1.94),
            (path("grip"), color, 1.57),
            (path("cap"), rubber, 0.89),
            (path("band"), shadow, 0.6),
            (path("boot"), color, 0.64),
            (path("finger-guard"), color, 0.63),
            (path("insulation"), color, 0.48),
            (path("safety"), rubber, 0.24),
            (path("side"), hard, 0.042),
            (path("point"), nickel, 0.019),
        ],
    )
    b = Plane(r, path("tray"))
    b.bolts(23.44, 23.41, 2.24, 4, raised=0.52)
    b.box(0, 0, 4.29, 26.13, 17.61, 0.68, rubber, 0.23)
    b.disc(0, 0, 4.74, 6.11, 0.44, egray, 0.17)
    b.disc(0, 0, 4.99, 3.02, 0.263, void, 0.061)
    for j in (-1, 1):
        q = face(r, path("tower" + str(j)), "front" if j == -1 else "rear")
        q.box(0, -1.21, 0.022, 20.41, 22.18, 0.67, egray, 0.27)
        q.label("V  Ω" if sg < 0 else "COM", 0, -0.67, 0.423, 4.38, paper, True)
        q.box(0, 5.4, 0.39, 14.12, 0.691, 0.047, color if sg < 0 else ivory, 0.01)
        q.bolt(0, -13.36, 0.04, 1.54, hard, 0.21, "slot")
    # The cradle keeps the true central passage clear during pickup and stow.
    hide(r, path("rest/"))
    q = Plane(r, path("tray"), origin=pos(r, path("tray")) + [0, 0, 43.0])
    q.sleeve(0, 0, 0, 7.1, 16.0, 4.0, matte, 0.46, n=96)
    q.sleeve(0, 0, 0.33, 15.89, 16.04, 0.78, color, 0.11)
    q.sleeve(0, 0, 1.92, 13.43, 15.22, 0.211, oxide, 0.09)
    p = Plane(r, path("finger-guard"))
    p.sleeve(0, 0, 0.37, 11.74, 12.01, 0.79, smoke, 0.091)
    p.sleeve(0, 0, 2.43, 8.34, 10.43, 0.36, color, 0.064)
    p = face(r, path("grip"), "front")
    p.label("M I L L I", 0, 13.36, 0.038, 2.21, paper, True)
    p.label("+" if sg < 0 else "–", 0, 4.62, 0.044, 8.27, paper, True)
    p.label("V  Ω" if sg < 0 else "COM", 0, -3.07, 0.041, 3.38, paper, True)
    p.line(-5.08, 9.93, 5.08, 9.93, 0.025, 0.38, ivory)
    for i in range(4):
        p.line(-4.5, -15.12 + 1.91 * i, 4.5, -15.12 + 1.91 * i, 0.021, 0.49, smoke, 0.036)
    p = Plane(r, path("insulation"))
    p.sleeve(0, 0, 6.77, 5.43, 5.59, 1.21, smoke, 0.25)
    p.sleeve(0, 0, -7.93, 5.4, 5.56, 0.98, jet, 0.18)
    p.sleeve(0, 0, -9.43, 5.26, 5.59, 0.54, color, 0.07)
    p.disc(0, 0, 10.39, 3.46, 2.48, hard, 0.13)
    p = Plane(r, path("boot"))
    for j in range(5):
        p.sleeve(0, 0, -4.33 + 1.92 * j, 4.67, 4.94, 0.76, shadow, 0.16)
    p = Plane(r, path("relief"), "rear")
    for j in range(3):
        p.sleeve(0, 0, -0.29 + j * 1.54, 2.04, 2.24, 0.71, color, 0.18)
    for j in (-1, 1):
        q = face(r, path("grip"), "right" if j == -1 else "left")
        q.label("CONT.", 0, 0.22, 0.016, 2.8, ivory, True, 90)


def parts_cabinet(r, origin, turn, rows):
    """A freestanding component organiser with removable bins and insert labels."""
    p = Plane(r, None, "top", origin, turn)
    for i in (-1, 1):
        for j in (-1, 1):
            p.disc(113.8 * i, 62.37 * j, 1.74, 8.14, 3.48, rubber, 0.82)
    p.box(0, 0, 64.21, 286.21, 156.1, 121.48, egray, 3.47)
    p.box(0, 0, 125.42, 287.34, 157.04, 4.62, smoke, 2.07)
    p.box(0, 0, 127.66, 271.33, 139.42, 0.682, teal, 0.33)
    for j in (-1, 1):
        p.box(j * 141.6, 0, 62.92, 4.02, 155.6, 118.29, teal, 1.91)
        for u in (-57.4, 57.4):
            p.box(144.16 * j, u, 63.21, 2.08, 4.87, 102.33, smoke, 0.91)
    q = p.shift(0, -78.07, 65, tilt=90)
    q.box(0, 0, 0.243, 277.6, 114.81, 0.94, void, 0.39)
    for j in range(3):
        for i in range(4):
            s = q.shift(68.39 * (i - 1.5), 37.45 * (1 - j), 0.61 + (0.19 * (i + 3 * j) % 1.57))
            s.box(0, 0, 3.13, 66.68, 36.07, 6.31, steelblue, 1.94)
            s.box(0, 0, 6.24, 64.9, 34.18, 1.24, oxide, 0.589)
            s.box(0, -9.16, 8.96, 38.64, 3.36, 6.43, teal, 1.58)
            s.box(0, -10.91, 12.15, 39.27, 6.08, 2.24, teal, 1.07)
            s.box(0, 4.16, 7.91, 59.13, 20.37, 3.49, smoke, 1.44)
            s.box(0.31, 4.16, 9.78, 55.69, 17.37, 0.48, ivory, 0.21)
            s.box(-20.16, 4.31, 10.04, 11.18, 14.68, 0.128, (teal, indigo, wine)[j], 0.064)
            s.label("ABC"[j] + str(i + 1), -20.19, 4.24, 10.21, 5.22, paper, True)
            s.label(rows[j][i], 6.04, 6.89, 10.078, 4.26, jet, True, fit=37.9)
            s.label(
                "LAB   /   " + r.key + "      •      BIN  %02d" % (j * 4 + i + 1),
                6.13,
                1.29,
                10.084,
                2.21,
                matte,
                fit=38.52,
            )
            s.box(0, 4.16, 10.36, 55.51, 17.32, 0.281, sapphire, 0.13)
    for j in (-1, 1):
        p.box(j * 139.8, 0, 128.28, 4.64, 153, 5.85, smoke, 1.92)


def meter_kit(r):
    parts_cabinet(
        r,
        (790.0, -378.0, 0),
        -6.18,
        [
            ("0   /   1R", "10R   /   47R", "1K   /   10K", "100K   /   1M"),
            ("10 pF", "1 nF", "100 nF", "1 µF"),
            ("TEST  PINS", "FERRULE", "FUSE   5×20", "JUMPER"),
        ],
    )
    tray = Plane(r, None, "top", (581.0, -398.0, 0), 4.9)
    q = bin_tray(tray, 229.0, 157.0, teal)
    for x in (-84.29, 39.68, 86.16):
        q.box(x, 0, 3.63, 2.51, 148.3, 7.26, egray, 0.97)
    # Spring contact pins and insulated plug adapters lie in grooved foam.
    for j in range(5):
        t = q.shift(-96.48, -54.38 + 24.17 * j, 1.67, a=89.7 + (j % 3) * 4.266, tilt=90)
        t.disc(0, 0, 0, 1.46, 13.48, gold, 0.12)
        t.disc(0, 0, 7.38, 0.67, 3.98, hard, 0.064)
        t.disc(0, 0, -5.61, 1.61, 0.91, brass, 0.094)
        t.disc(0, 0, -7.58, 0.79, 2.74, gold, 0.128)
        t.disc(0, 0, 9.54, 1.073, 0.63, nickel, 0.13)
    for i, m in enumerate((redmat, black)):
        for j in (-1, 1):
            x = 62.63 if j == -1 else 99.94
            t = q.shift(x, -28.36 + 63.5 * i, 6.59, tilt=90)
            t.disc(0, 0, -4.82, 5.78, 23.83, m, 0.692)
            t.sleeve(0, 0, -16.34, 2.02, 5.14, 4.86, m, 0.278)
            t.sleeve(0, 0, -17.62, 1.97, 3.12, 2.79, brass, 0.19)
            t.grip(0, 0, -5.72, 6.41, 14.67, m, 32, 0.19)
            t.sleeve(0, 0, 6.28, 3.73, 6.84, 2.32, m, 0.46)
            t.disc(0, 0, 15.14, 1.76, 17.21, nickel, 0.36)
            t.disc(0, 0, 15.59, 1.99, 10.21, gold, 0.68)
            for k in range(4):
                t.shift(0, 0, 0, a=k * 90).box(0, 1.99, 15.53, 0.22, 0.08, 8.11, jet, 0.039)
    # Two perforated sections of embossed carrier tape, no hidden wiring on the test board.
    for i in range(3):
        p = q.shift(-22.11, 47.11 - 48.8 * i, 0.038, a=[-2.71, 4.8, -1.46][i])
        p.box(0, 0, 0.55, 105.74, 23.82, 1.1, smoke, 0.421)
        for k in (-1, 1):
            for j in range(26):
                p.disc(4.0 * (j - 12.5), k * 9.88, 1.11, 0.731, 0.061, void, 0.014, n=14)
        for j in range(7):
            x = 13.99 * (j - 3)
            p.box(x, 0, 1.35, 12.1, 14.92, 0.692, jet, 0.33)
            p.box(x, 0, 1.69, 10.96, 13.76, 0.201, black, 0.093)
            if j < 2 and i == 1:
                continue
            if i == 2:
                for k in (-1, 1):
                    chip(p.shift(x, k * 3.28, 1.802), 0, 0, "1001" if k < 0 else "0000", size=1.38)
            else:
                p.box(x, 0, 2.68, 5.54, 9.46, 1.78, egray, 0.233)
                for sg in (-1, 1):
                    for l in range(7):
                        p.box(x + sg * 3.22, (l - 3) * 1.195, 2.51, 1.83, 0.42, 1.14, hard, 0.175)
                p.label(("LM324" if i else "HC14"), x, 0, 3.584, 1.78, paper, False, 90)
        p.box(0, 0, 3.82, 105.54, 16.54, 0.064, sapphire, 0.028)
    serial(q, -22.3, -69.47, 0.122, 41.71, 8.34, "S16-D   03189")


def tester(r):
    meter_kit(r)
    continuity_board(r)
    dmm_panel(r)
    dmm_probe(r, "positive", -1, redmat)
    dmm_probe(r, "common", 1, smoke)
