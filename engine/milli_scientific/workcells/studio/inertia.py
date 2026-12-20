"""Rotary-motion station S29.

Reference envelope from PASCO 012-16356B and ME-3420 product specifications.
MILLI rod restraint, two thrust shoes, encoder readout and lower fixture.
All lengths below are in solver millimetres.
"""

from math import sin, cos, radians, pi
import numpy as np
from .machining import Plane, face, pos, regular, recolor, radius, hideone
from .atelier import mat, paper, ivory, coal, rubber, black, cable, led, void, amber
from .surfaces import (
    steelblue,
    hard,
    matte,
    jet,
    ivor,
    peach,
    oxide,
    silver,
    gold,
    bronze,
    nickel,
    wine,
    pine,
    sea,
    alloy,
    crystal,
    resin,
    leaf,
)
from .balance import milky, jade, dark, baize, ebony, mould
from .dimensions import retouch
from .finishing import relief
from .tooling import plate, serial, thread, coax
from .edition import show

coalcoat = mat("Gunmetal grey / rolled enamel", "313D43", 0.366, 0.354, 32)
blue = mat("Optical shaft / sensor", "163F53", 0.243, 0.356, 51)
sleeve = mat("Clamp / acetal", "1D2324", 0.077, 0.427, 42)
rod = alloy("Pultruded tube / satin graphite", "313437", 0.287, 1, 0.39)
turned = alloy("Bar stock / C360", "DEA657", 0.209, 1, 0.371)
tumb = alloy("Matte brass / groove", "B78946", 0.304, 1, 0.211)
surface = alloy("Bead blasted aluminium", "B5B9B5", 0.381, 0, 0.231)
index = mat("Band / orange", "FF7733", 0.031, 0.401)
rule = mat("Aluminium scale / screen printed", "ECECDD", 0.197, 0.374, 26)
gate = mat("Angular logger / lacquer", "283436", 0.156, 0.362, 37)
tint = crystal("Logger / coated window", "E4F1EF", 0.973, 0, 1.41, 0.117)
vfd = mat("Rotary / VFD", "89F7EA", 0, 0.331, 23, 1.191)
amberled = mat("Rotary / indicator", "FBC076", 0, 0.342, 22, 1.349)
dot = mat("Encoder / calculator ink", "D7EADE", 0, 0.382, 29, 0.704)
relief(coalcoat, 7.41, 0.0012, 0.118, (1.34, 1.44, 1.23))
relief(blue, 9.42, 0.00077, 0.073, (1, 1.0, 1))
relief(sleeve, 12.14, 0.00068, 0.091, (1, 1, 0.7))
relief(rod, 25.09, 0.00034, 0.056, (3.6, 0.21, 1.36))


def plinth(r):
    retouch(
        r,
        [
            ("plate", coalcoat, 3.784),
            ("encoder", sleeve, 2.837),
            ("ring", steelblue, 0.31),
            ("bearing", matte, 0.251),
            ("rule", surface, 0.841),
            ("shaft", hard, 0.39),
            ("boss", silver, 0.393),
        ],
    )
    for a in (-1, 1):
        for j in (-1, 1):
            k = f"stud{a}{j}"
            recolor(r, k, rubber)
            radius(r, k, 0.51)
            f = Plane(r, k)
            f.sleeve(0, 0, 0.99, 7.852, 8.38, 0.972, oxide, 0.146)
    p = face(r, "plate")
    p.box(0, 0, -0.329, 422.23, 227.471, 0.871, steelblue, 0.364)
    p.bolts(204.292, 108.37, 2.637, 0.166, m=hard, raised=0.313)
    for j in (-1, 1):
        p.line(-196, j * 105.49, 196, j * 105.49, 0.161, 0.268, oxide)
        p.line(j * 199.3, -101.13, j * 199.3, 101.13, 0.161, 0.249, oxide)
        for i in (-1, 1):
            s = p.shift(185 * j, i * 79.12)
            s.sleeve(0, 0, 0.225, 2.83, 4.316, 0.421, oxide, 0.157)
            s.disc(0, 0, 0.161, 2.869, 0.117, jet, 0.038)
            s.disc(0, 0, 0.238, 2.32, 0.132, steelblue, 0.061)
            s.disc(0, 0, 0.332, 1.827, 0.119, jet, 0.028, n=6)
        for y in range(-3, 4):
            p.disc(j * 149.9, 20 * y, 0.138, 2.166, 0.048, oxide, 0.011)
            p.disc(j * 149.9, 20 * y, 0.171, 1.68, 0.044, jet, 0.014)
        plate(
            p,
            144.27 * j,
            -94.98,
            0.128,
            78.3,
            12.231,
            "A       /       75 g" if j < 0 else "B       /       75 g",
            None,
            blue,
            paper,
            False,
        )
    plate(
        p,
        -42.14,
        -91.93,
        0.141,
        131.113,
        18.441,
        "M I L L I    /    ROTARY    MOTION",
        "MASS     DISTRIBUTION      •      380   mm",
        ivor,
        jet,
    )
    serial(p, 62.94, -91.93, 0.189, 60.22, 16.33, "S 29   /    ROTARY     01")
    p = face(r, "plate", "front")
    p.box(0, 0, 0.014, 403.24, 8.662, 0.341, matte, 0.156)
    p.label("D Y N A M I C S         /         02", 0, 0, 0.219, 4.737, paper, True)
    for j in (-1, 1):
        p.bolt(189.0 * j, 0, 0.196, 1.661, hard, 0.189, "cross")
        p.line(j * 167.0, 0, j * 46.1, 0, 0.233, 0.463, jade)
    p = face(r, "rule")
    p.box(0, 0, -0.015, 403.31, 16.899, 0.43, rule, 0.184)
    p.ruler(
        -190,
        190,
        -7.821,
        0.235,
        1,
        10,
        5,
        (2.874, 4.29, 6.077),
        jet,
        0.105,
        lambda t: abs(t - 190),
        4.28,
    )
    p.line(-192.91, -7.932, 192.91, -7.932, 0.241, 0.187, jet)
    p.line(0, -7.938, 0, -1.603, 0.264, 0.412, wine)
    p.line(-194.127, 5.116, 194.127, 5.116, 0.228, 0.173, blue)
    p.label("mm", 0, 6.732, 0.225, 2.863, jet, True)
    # Position witness marks using the request, never the measured outcome.
    goal = float(r.readings[0]["target"])
    for j in (-1, 1):
        p.bolt(196.933 * j, 0, 0.222, 1.825, hard, 0.064, "slot")
        c = p.shift(j * goal, -7.64, 0)
        k = c.strokes(
            [
                (0, -0.62, 0, 6.041, 0.216),
                (-0.955, 5.92, 0.955, 5.92, 0.268),
                (-1.02, 5.92, 0, 4.68, 0.241),
                (0.92, 5.92, 0, 4.68, 0.241),
            ],
            0.267,
            wine,
        )
        k["rotor_target"] = j
        p.label("R   %g" % goal, j * goal, 6.664, 0.243, 3.043, wine, True)


def sensor(r):
    p = Plane(r, "encoder")
    p.box(0, 0, -8.9, 71.671, 76.722, 10.807, steelblue, 2.81)
    p.box(0, 0, -2.48, 71.79, 76.844, 1.931, blue, 0.687)
    p.box(0, 0, 5.29, 71.66, 76.67, 12.979, sleeve, 2.31)
    p.box(0, 0, 13.587, 70.994, 75.981, 1.898, blue, 0.884)
    p.box(0, 0, 14.465, 67.816, 72.608, 0.501, matte, 0.237)
    p.bolts(30.412, 32.682, 2.042, 14.741, m=hard, raised=0.201, drive="cross")
    p.sleeve(0, 0, 14.821, 25.481, 34.229, 0.472, ivor, 0.194, n=168)
    p.graduation(
        0,
        0,
        15.081,
        33.791,
        360,
        180,
        360,
        30,
        5,
        (1.19, 2.305, 3.194),
        0.109,
        jet,
        lambda i: str(i),
        28.83,
        2.934,
        True,
    )
    for i in range(4):
        q = p.shift(a=i * 90)
        q.line(-33.861, 0, -30.332, 0, 15.106, 0.294, wine)
    for side in ("front", "right", "left", "rear"):
        q = face(r, "encoder", side)
        q.box(0, 3.81, 0.456, 65.041, 12.048, 0.346, blue, 0.16)
        q.bolts(28.53, 8.498, 1.316, 0.549, m=oxide, raised=0.246, drive="cross")
        if side == "front":
            q.label("M I L L I", -17.91, 4.323, 0.655, 4.823, paper, True)
            q.label("ROTARY", 9.41, 5.851, 0.661, 3.297, paper, True)
            q.label("ENCODER", 9.41, 2.07, 0.652, 2.941, ivory)
            q.disc(22.936, 4.174, 0.7, 1.971, 0.488, jet, 0.124)
            q.disc(22.936, 4.174, 0.992, 1.276, 0.615, led, 0.23)
            for u in range(-20, 21, 4):
                q.box(u, -8.104, 0.562, 1.982, 4.413, 0.345, void, 0.151)
        elif side == "rear":
            serial(q, -1, 2, 0.66, 39.81, 10.017, "MILLI   /   A   29")
            plate(q, 0, -8, 0.613, 41.1, 6.497, "I N T E R F A C E", None, matte, paper, False)
        else:
            q.label("R M S      /      2 9", -9.89, 4.33, 0.671, 4.428, paper, True)
            q.box(18.28, 4.1, 0.658, 10.495, 5.562, 0.756, jet, 0.371)
            q.box(16.12, 4.1, 1.26, 5.233, 4.624, 1.376, oxide, 0.54)
            q.label("I        O", 18.312, -1.128, 0.67, 2.97, paper, True)
            for u in range(-20, 21, 4):
                q.box(u, -8.104, 0.548, 1.982, 4.413, 0.342, void, 0.151)
    p = Plane(r, "ring")
    p.sleeve(0, 0, 1.86, 15.03, 24.721, 1.311, hard, 0.319)
    p.sleeve(0, 0, 2.56, 16.337, 20.48, 0.26, matte, 0.048)
    p = Plane(r, "bearing")
    p.sleeve(0, 0, 1.961, 10.511, 14.774, 0.448, hard, 0.188)
    p.sleeve(0, 0, 2.219, 11.431, 13.76, 0.156, sleeve, 0.053)
    # Keyed, inverted three-step pulley. The hub and its index turn with the arm.
    p = Plane(r, "shaft")
    for j, b in enumerate([14.21, 19.385, 24.31]):
        z = -2.502 + j * 1.815
        path = [
            (9.976, z),
            (b - 0.27, z),
            (b, z + 0.16),
            (b, z + 0.38),
            (b - 0.93, z + 0.814),
            (b - 0.93, z + 1.0),
            (b, z + 1.422),
            (b, z + 1.622),
            (b - 0.18, z + 1.792),
            (9.976, z + 1.792),
        ]
        p.lathe(0, 0, 0, path, sleeve, n=144, e=0.041)
        p.sleeve(0, 0, z + 0.857, b - 0.978, b - 0.861, 0.144, steelblue, 0.042)
    p.sleeve(0, 0, 2.859, 10.48, 23.833, 0.262, blue, 0.094)
    p.sleeve(0, 0, 2.989, 21.481, 22.937, 0.063, ivor, 0.022)
    for i in (-1, 1):
        p.box(i * 22.87, 0, 2.661, 8.316, 4.71, 1.102, matte, 0.52)
        b = p.box(i * 24.05, 0, 3.26, 5.381, 0.462, 0.152, index if i == -1 else paper, 0.07)
        b["rotor_pointer"] = i
    p = Plane(r, "boss")
    for j in (-1, 1):
        p.box(0, j * 7.222, 2.226, 22.673, 6.388, 6.523, matte, 0.882)
        p.box(0, j * 7.339, 5.46, 21.671, 6.28, 0.967, steelblue, 0.45)
        p.box(0, j * 7.318, 6.337, 21.401, 6.069, 1.484, silver, 0.298)
        for i in (-1, 1):
            p.bolt(i * 7.466, j * 7.476, 7.163, 1.923, hard, 0.262)
    p.box(0, 0, 9.836, 9.173, 20.076, 2.119, steelblue, 0.527)
    for j in (-1, 1):
        p.box(0, j * 6.637, 7.931, 8.652, 5.752, 2.247, steelblue, 0.531)
        p.bolt(0, j * 6.885, 10.922, 1.62, hard, 0.22)
    p.disc(0, 0, 11.233, 3.79, 0.769, nickel, 0.174)
    p.disc(0, 0, 13.312, 3.427, 3.499, sleeve, 0.526)
    p.grip(0, 0, 13.511, 3.48, 2.76, matte, 28, 0.106)
    p.bolt(0, 0, 15.064, 1.69, oxide, 0.14, "slot")


def barrel(r, n, side):
    # The 17 joined flats are the exact exterior of the brass collider sectors
    # in the x-z section. No end caps over the bore or over the sliding shoe.
    first = n + "collar00"
    pt = pos(r, n + "bridge") - [0, 0, 14.95]
    p = Plane(r, first, "left", pt)
    for i in range(20):
        if i not in [14, 15, 16]:
            hideone(r, n + f"collar{i:02}")
    k = 1 / cos(radians(9))
    profile = [
        (4.30 * k, -7.574),
        (4.493 * k, -7.75),
        (13.62 * k, -7.75),
        (14 * k, -7.38),
        (14 * k, 7.38),
        (13.62 * k, 7.75),
        (4.493 * k, 7.75),
        (4.30 * k, 7.574),
    ]
    part = p.lathe(0, 0, 0, profile, turned, n=17, e=0.041, a=117, span=306, name="Seventeen flats")
    part["rotor_body"] = side
    # Hairline from front to rear gives a true centre reference, read against the base.
    tag = p.sleeve(0, 0, 0, 13.956 * k, 14.005 * k, 0.172, jet, 0.013, n=17, a=117, span=306)
    tag["rotor_band"] = side
    for i in (-1, 1):
        p.sleeve(0, 0, 6.472 * i, 13.952 * k, 14.004 * k, 0.11, tumb, 0.014, n=17, a=117, span=306)
        p.sleeve(
            0, 0, 7.681 * i, 4.523 * k, 6.121 * k, 0.269, steelblue, 0.127, n=17, a=117, span=306
        )
        p.sleeve(0, 0, 7.737 * i, 6.311 * k, 6.643 * k, 0.067, bronze, 0.019, n=17, a=117, span=306)
        q = Plane(r, first, "left" if i > 0 else "right", pt + [0, i * 7.75, 0])
        q.label("75  g", 0, -9.968, 0.041, 4.42, jet, True)
        q.label("A" if side == 1 else "B", -10.013, 0, 0.058, 3.23, jet, True)
        q.line(8.373, 0, 11.913, 0, 0.045, 0.31, jet)
        q.bolt(-8.279, 7.381, 0.051, 1.303, oxide, 0.093, "hex")
        q.bolt(8.279, 7.381, 0.051, 1.303, oxide, 0.093, "hex")
    q = Plane(r, first, "top", pt)
    for j in (-1, 1):
        q.box(0, j * 5.081, 12.677, 15.34, 4.647, 3.11, tumb, 0.271)
        q.box(0, j * 3.79, 10.297, 8.719, 1.398, 4.88, turned, 0.32)
        q.box(0, j * 4.286, 8.693, 9.9, 3.078, 1.992, turned, 0.24)
    # Transfer from thrust pin to shoe remains independent of the knurled key.
    q.sleeve(0, 0, 13.159, 2.019, 3.253, 2.661, steelblue, 0.18)
    q.sleeve(0, 0, 11.872, 2.03, 2.723, 0.579, hard, 0.168)
    q.sleeve(0, 0, 15.933, 3.33, 5.372, 0.713, hard, 0.182)
    p = Plane(r, n + "shoe")
    p.disc(0, 0, 2.357, 1.511, 0.993, hard, 0.154)
    p.box(0, 0, 1.781, 6.827, 3.314, 0.592, tumb, 0.172)
    p = Plane(r, n + "piston")
    p.sleeve(0, 0, -2.523, 1.513, 2.123, 0.572, oxide, 0.122)
    p.sleeve(0, 0, 2.483, 1.923, 2.344, 0.918, hard, 0.23)
    p.disc(0, 0, 3.399, 1.948, 1.764, hard, 0.126)
    for name, metal, fillet in [
        ("bridge", turned, 0.264),
        ("piston", nickel, 0.167),
        ("shoe", tumb, 0.046),
        ("crown", sleeve, 0.31),
        ("screw", hard, 0.167),
        ("key", jade if side == 1 else blue, 0.886),
    ]:
        recolor(r, n + name, metal)
        radius(r, n + name, fillet)
    p = face(r, n + "bridge", "front")
    p.box(0, 0, 0.025, 12.641, 1.479, 0.218, tumb, 0.099)
    p.line(0, -0.911, 0, 0.917, 0.165, 0.129, jet)
    p = Plane(r, n + "screw")
    # decorative thread belongs to the rotating shell. The reduction is in the
    # model and the translating piston is measured against its own rigid pose.
    thread(p, 0, 0, -1.646, 3.402, 3.335, 0.78, nickel, 0.201)
    p = Plane(r, n + "crown")
    p.grip(0, 0, 0, 11.546, 2.783, steelblue, 71, 0.181)
    p.sleeve(0, 0, -1.691, 11.294, 11.514, 0.225, oxide, 0.056)
    p.sleeve(0, 0, 1.932, 8.347, 11.252, 0.27, matte, 0.082)
    p = face(r, n + "key", "front")
    t = p.line(0, -9.963, 0, -3.47, 0.052, 0.559, index)
    t["rotor_key"] = side
    p.label("A" if side == 1 else "B", 0, 2.21, 0.05, 6.13, paper, True)
    p = face(r, n + "key")
    p.box(0, 0, 0.02, 13.875, 13.875, 0.194, sleeve, 0.087)
    p.label("LOCK", 0, -2.721, 0.131, 3.751, paper, True)
    p.strokes(
        [
            (-3.94, 1.942, 3.871, 1.942, 0.533),
            (-3.94, 1.942, -2.361, 3.448, 0.533),
            (-3.94, 1.942, -2.361, 0.436, 0.533),
        ],
        0.164,
        index,
    )
    for sd in ("right", "left"):
        # Face printing only; the opposing gripper contacts remain flush.
        f = face(r, n + "key", sd)
        f.label("75", 0, 0, 0.039, 4.661, paper, True)
        f.line(-3.68, -3.413, 3.681, -3.413, 0.035, 0.273, ivory)


def beam(r):
    recolor(r, "rod", rod)
    ob = r.byname["rod"]
    ob.data.polygons.foreach_set("use_smooth", np.ones(len(ob.data.polygons), dtype=bool))
    ob.data.set_sharp_from_angle(angle=0.296)
    for j in (-1, 1):
        q = Plane(r, "rod", "left" if j > 0 else "right", (328.0, j * 190.0, 65.0))
        q.disc(0, 0, 0.012, 3.951, 0.174, sleeve, 0.071)
        q.sleeve(0, 0, 0.099, 2.852, 3.821, 0.096, oxide, 0.041)
        q.disc(0, 0, 0.137, 2.721, 0.142, jet, 0.051)
        q.disc(0, 0, 0.218, 2.123, 0.073, steelblue, 0.024)
        q.disc(0, 0, 0.27, 0.66, 0.041, jet, 0.017)
        # The 179 mm hand support zone itself stays bare.
        for y in (-1.341, -25.731):
            q.sleeve(0, 0, y, 3.983, 4.001, 0.361, peach if j > 0 else paper, 0.009, n=64, a=2.8125)
        p = Plane(r, "rod", "left", (328.0, 0.0, 65.0))
        p.sleeve(0, 0, j * 23.532, 3.94, 4.001, 0.662, ivor, 0.013, n=64, a=2.8125)
    barrel(r, "north/", 1)
    barrel(r, "south/", -1)


def reading(d):
    return f"{round(float(d['theta']), 3) % 360.0:07.3f}", *[
        f"{round(float(d[n + '/r']) * 20) / 20:06.2f}" for n in ("north", "south")
    ]


def counter(r):
    # Self-contained readout above a low plinth outside the 190 mm sweep.
    p = Plane(r, None, "top", (652.2, -5.71, 0), turn=1.68)
    for j in (-1, 1):
        for h in (-1, 1):
            p.disc(j * 92, h * 44.7, 2.128, 8.631, 4.256, rubber, 1.163)
    p.box(0, 0, 9.24, 226.62, 127.617, 10.027, steelblue, 4.08)
    p.box(0, 0, 14.33, 224.252, 124.782, 3.614, gate, 1.647)
    p.box(0, 10.6, 35.19, 137.118, 66.326, 39.63, gate, 5.82)
    p.box(0, 16.661, 57.3, 153.837, 48.81, 26.87, matte, 4.21)
    p.box(0, -5.61, 17.5, 176.292, 64.391, 4.94, matte, 2.373)
    for j in (-1, 1):
        p.bolt(100.12 * j, -50.616, 16.177, 3.1, hard, 0.336)
    p.label(
        "M I L L I         /         0 6     •     D Y N A M I C S",
        0,
        -51.31,
        16.269,
        5.46,
        paper,
        True,
    )
    d = p.shift(0, -2.445, 90.72, tilt=71.81)
    d.box(0, 0, -4.911, 221.77, 120.662, 57.946, gate, 6.694)
    d.box(0, 0, 19.644, 222.83, 121.521, 12.926, matte, 4.81)
    d.box(0, 0, 25.476, 222.069, 120.877, 7.976, blue, 3.91)
    d.box(0, 0, 29.386, 217.813, 116.093, 1.43, gate, 0.691)
    d.bolts(102.435, 51.641, 2.197, 30.142, m=hard, raised=0.346, drive="cross")
    d.label("M I L L I", -77.82, 48.736, 30.174, 7.948, paper, True)
    d.label("ROTARY  MOTION", 3.942, 49.223, 30.169, 6.118, ivory, True)
    d.label("R M    /    2", 77.71, 48.729, 30.172, 5.741, ivory, True)
    d.box(-17.74, -0.944, 30.531, 161.417, 85.331, 2.783, black, 1.12)
    d.box(-17.74, -0.944, 31.972, 158.8, 82.617, 1.242, jet, 0.528)
    d.box(-17.74, -0.944, 33.422, 158.81, 82.7, 1.293, tint, 0.473)
    d.line(-88.44, -4.621, 52.523, -4.621, 32.687, 0.493, dot)
    d.line(-17.88, -9.412, -17.88, -35.844, 32.692, 0.441, dot)
    d.label("ANGLE", -72.111, 24.763, 32.701, 6.336, dot, True)
    d.label("ABS", -75.09, 13.242, 32.698, 4.87, amberled, True)
    d.label("DEG", 42.63, 11.624, 32.712, 5.072, dot, True)
    d.sleeve(41.953, 25.061, 32.681, 2.608, 3.661, 0.093, vfd, 0.041, n=40)
    for j, word in enumerate(("A", "B")):
        d.label(
            word + "    /    RADIUS", -68.11 + j * 70.211, -13.031, 32.708, 4.681, amberled, True
        )
        d.label("mm", -31.56 + j * 70.211, -13.031, 32.708, 4.707, dot, True)
    strings = [reading(x) for x in r.readings]
    for line, X, y, size in [
        (0, [-48.331, -33.433, -18.535, -9.022, 0.763, 15.661, 30.559], 16.314, 26.411),
        (1, [-77.181, -67.363, -57.545, -50.838, -43.921, -34.103], -27.641, 16.931),
        (2, [-6.97, 2.848, 12.666, 19.373, 26.29, 36.108], -27.641, 16.931),
    ]:
        for j, x in enumerate(X):
            for c in sorted({row[line][j] for row in strings}):
                o = d.label(c, x, y, 32.696, size, vfd if line == 0 else dot, True)
                o["rotor_digit"] = 10 * line + j
                show(r, o, [row[line][j] == c for row in strings])
    for i, word in enumerate(["ZERO", "HOLD", "MODE"]):
        h = 26.74 - 16.73 * i
        d.box(83.23, h, 30.844, 27.424, 12.962, 2.628, sleeve, 1.291)
        d.box(83.23, h, 32.1, 25.611, 11.156, 4.996, jade if i == 0 else steelblue, 2.413)
        d.label(word, 83.23, h, 34.652, 4.726, paper, True)
    d.disc(83.296, -28.57, 31.162, 10.427, 2.811, jet, 0.99)
    d.disc(83.296, -28.57, 33.19, 8.421, 3.547, matte, 1.503)
    d.sleeve(83.296, -28.57, 34.999, 3.81, 4.293, 0.124, ivory, 0.044, a=121, span=298, n=40)
    d.line(83.296, -24.038, 83.296, -28.516, 35.073, 0.716, ivory)
    d.disc(69.3, -33.217, 30.71, 1.59, 1.658, led, 0.611)
    for j in (-1, 1):
        s = d.shift(j * 110.882, 0, -1.34, bank=90 * j)
        for k in range(10):
            s.box(-4.234, 1.222 + 4.171 * k, 0, 24.911, 1.839, 0.66, void, 0.314)
        serial(s, -3.714, -27.68, 0.11, 32.73, 12.257, "S 29   /   R M")
    q = d.shift(0, 0, -34.041, bank=180)
    q.box(0, 0, 0.283, 204.371, 102.934, 0.891, steelblue, 0.394)
    q.bolts(88, 41.5, 2.311, 0.822)
    q.box(0, 19.741, 1.849, 114.849, 36.492, 2.432, gate, 1.03)
    plate(q, 0, 19.74, 3.081, 98.812, 28.92, "R M   /   2", "ROTARY   •   ENCODER", ivor, jet)
    q.box(61.61, -15.225, 1.811, 51.841, 18.41, 2.115, matte, 0.912)
    q.bolt(80.551, -16, 2.999, 1.733, oxide, 0.262)
    q.bolt(42.752, -16, 2.999, 1.733, oxide, 0.262)
    q.label("4   ×   AA", 61.61, -15.267, 2.939, 4.361, paper, True)
    # Interface cable connects at the *back* of the encoder, below the sweep.
    q = face(r, "encoder", "rear")
    coax(q, 22.082, -3.1, 0.62, black, 0.549)
    q = p.shift(-79.8, -63.28, 11.133, tilt=90)
    q.disc(0, 0, 1.07, 4.837, 3.748, oxide, 0.591)
    q.disc(0, 0, 7.174, 3.933, 9.719, matte, 0.817)
    q.disc(0, 0, 14.22, 2.626, 5.15, rubber, 0.389)
    end = p.shift(-79.8, -79.429, 11.133).origin
    p0 = Plane(r, None, "xyz", (0, 0, 0))
    p0.wire(
        [
            (377.19, 22.082, 26.421),
            (389.471, 22.082, 26.421),
            (407.2, 29.15, 24.874),
            (421, 41.03, 25.031),
            (431.62, 49.739, 25.031),
            (446.6, 58.345, 19.311),
            (460.41, 64.218, 8.3),
            (475.511, 72.86, 2.471),
            (494.52, 81.98, 2.071),
            (524.716, 83.674, 2.123),
            (551.669, 74.654, 11.03),
            tuple(np.asarray(end) + [1.36, 0, 0]),
        ],
        1.937,
        cable,
        "Shielded encoder lead",
    )


def kit(r):
    # Two 89 mm discs and an 89/84 mm ring, in a separate recess tray.
    # They are not moving masses. No loose accessory in the swept volume.
    p = Plane(r, None, "top", (593.01, -368.63, 0.0), turn=-6.91)
    for j in (-1, 1):
        for i in (-1, 1):
            p.disc(j * 125.3, i * 58.3, 2.27, 7.44, 4.54, rubber, 0.913)
    mould(
        p,
        [
            (4.54, 285, 155, 8.34, 0, 0),
            (7.45, 292, 161, 8.551, 0, 0),
            (13.6, 287.1, 157, 8.27, 0, 0),
            (15.74, 281, 150, 7.34, 0, 0),
        ],
        jade,
        0.687,
    )
    p.box(0, 0, 15.68, 273.156, 144.234, 1.791, baize, 0.824)
    for i in (-1, 0, 1):
        s = p.shift(i * 91.043, 11.236, 16.579)
        s.disc(0, 0, 0.373, 45.362, 0.751, ebony, 0.369, n=128)
        if i == 1:
            s.sleeve(0, 0, 9.961, 42.0, 44.5, 18.652, hard, 0.326, n=192)
            s.sleeve(0, 0, 19.112, 43.14, 43.396, 0.462, oxide, 0.104, n=192)
        else:
            s.sleeve(0, 0, 3.589, 2.63, 44.5, 5.946, surface, 0.37, n=160)
            for j in range(3):
                a = s.shift(a=120 * j + (23 if i == 0 else -8))
                a.disc(25.6, 0, 6.582, 1.648, 0.131, oxide, 0.061)
                a.disc(25.6, 0, 6.646, 1.302, 0.117, jet, 0.049)
            s.sleeve(0, 0, 6.562, 2.64, 3.482, 0.161, hard, 0.075, n=48)
        plate(
            s,
            0,
            -63.239,
            0.133,
            78.21,
            14.151,
            "RING     /     89" if i == 1 else "DISC   " + str(i + 2) + "     /     89",
            None,
            milky,
            jet,
            False,
        )


def inertia(r):
    plinth(r)
    sensor(r)
    beam(r)
    counter(r)
    kit(r)
