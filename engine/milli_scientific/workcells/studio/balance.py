"""Laboratory mass balance. Actual 10.044 mm seats and moving pointer.

The visual pan is turned up to the 6-inch lip listed for part 3045-00. The
central 112 mm of the pan is the solver's flat support. The unloaded annulus
is an installed surface on the same pan body. The poises have extended grips
for the arm. Dimensions of in-house parts are benchmark dimensions.
"""

from math import pi, sin, cos
import numpy as np
from mathutils import Matrix
from .machining import Plane, recolor, radius, hideone, regular, face, pos, UNIT
from .atelier import al, steel, black, rubber, ivory, paper, mat, void
from .surfaces import (
    steelblue,
    nickel,
    hard,
    oxide,
    bronze,
    brass,
    silver,
    ivor,
    pine,
    sea,
    peach,
    jet,
    wine,
    matte,
    alloy,
    lacquer,
    resin,
)
from .tooling import plate, serial, thread
from .dimensions import retouch
from .finishing import relief

milky = lacquer("Balance / baked ivory", "DDDBCD", 0.171, 0.427)
jade = lacquer("Balance / spruce green", "175855", 0.243, 0.36)
dark = lacquer("Balance / gunmetal", "283E43", 0.265, 0.355)
steelpan = alloy("Pan / spun stainless", "D1D2CB", 0.275, 0, 0.376)
poise = alloy("Poise / tarnished brass", "C19458", 0.348, 0, 0.379)
weight = alloy("Sealed insert / nickel", "8C9394", 0.254, 1, 0.306)
ebony = mat("Poise / phenolic grip", "242C2E", 0.1, 0.32, 53)
reading = mat("Beam / carbon black", "242524", 0.02, 0.48, 33)
blush = mat("Beam / red index", "B23117", 0.02, 0.46, 27)
buff = mat("Beam / engraved band", "E8E5D9", 0.13, 0.452, 32)
baize = mat("Accessory chest lining", "214748", 0.037, 0.74, 101)
relief(baize, 31, 0.00071, 0.054, (4.8, 2.8, 10.63))


def mould(p, sections, m, e=0.21, name="Cast"):
    # z, width, depth, corner radius, centre U, V. Millimetres.
    vs = []
    fs = []
    n = 28
    for j, (z, w, d, a, u, v) in enumerate(sections):
        for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            for t in np.linspace(k * pi * 0.5, (k + 1) * pi * 0.5, 7):
                vs.append(
                    (
                        0.1 * (u + (w / 2 - a) * sx + a * cos(t)),
                        0.1 * (v + (d / 2 - a) * sy + a * sin(t)),
                        0.1 * z,
                    )
                )
        if j:
            for i in range(n):
                b = (i + 1) % n
                fs.append((n * (j - 1) + i, n * (j - 1) + b, n * j + b, n * j + i))
    fs.extend([tuple(reversed(range(n))), tuple(range(len(vs) - n, len(vs)))])
    return p.attach(regular(name, vs, fs, m, e, True), name)


def body(r):
    # Tapered cast chassis and off-centre hinge housing.
    retouch(
        r,
        [
            ("base", jade, 5.07),
            ("arm tail post", jade, 2.45),
            ("column", milky, 2.51),
            ("post/top", milky, 2.31),
            ("zero", ebony, 0.718),
            ("scale", buff, 0.129),
            ("buffer1 buffer-1", rubber, 0.238),
        ],
    )
    for s in (-1, 1):
        for j in (-1, 1):
            n = f"foot{s}{j}"
            radius(r, n, 1.281)
            recolor(r, n, rubber)
            p = Plane(r, n)
            p.sleeve(0, 0, 1.78, 6.41, 8.44, 2.41, steelblue, 0.51)
    p = Plane(r, "base")
    p.box(0, 0, -4.0, 283.96, 190.15, 1.13, dark, 0.541)
    mould(
        p,
        [
            (5.68, 281, 185, 12, 0, 0),
            (8.1, 279, 182, 11, 0, 0),
            (9.35, 273, 177, 10, -1.0, 0),
            (11.87, 269, 172, 9, -2.0, 0),
        ],
        jade,
        0.54,
    )
    p.bolts(123.0, 74.0, 2.26, 11.872, m=nickel, raised=0.897, drive="cross")
    p.line(-121.0, -69.0, 92.71, -69.0, 11.97, 0.34, silver)
    p.line(-121.0, 69.0, 92.71, 69.0, 11.97, 0.34, silver)
    # Fixed support around the beam spindle. Keep the balance arm free.
    mould(
        p,
        [
            (11.46, 128.41, 113.723, 19.0, -25.0, 0),
            (15.7, 126.56, 112.37, 18.32, -25.0, 0),
            (26.25, 111.0, 99.0, 15.0, -22.0, 0),
            (48.31, 78.9, 60.0, 12.41, -16.0, 0),
            (53.74, 69.82, 58.26, 10.0, -15.0, 0),
        ],
        milky,
        0.76,
    )
    p.box(-11.0, 0, 57.0, 46.46, 54.67, 6.37, oxide, 2.17)
    p.box(-11.0, 0, 60.61, 31.96, 49.98, 2.48, dark, 1.16)
    p.box(-11.0, 0, 64.0, 17.76, 34.871, 8.37, brass, 1.81)
    p.shift(-11.0, 0, 75.0, tilt=-90).sleeve(0, 0, 0, 7.034, 10.345, 32.08, hard, 0.86)
    # Narrow bearing fingers on each side clear the 162 mm wide welded beam.
    for i in (-1, 1):
        a = i * 85.64
        p.box(-10.93, a, 34.94, 28.36, 8.28, 53.32, jade, 2.79)
        p.box(-10.93, a, 66.42, 18.43, 7.05, 19.78, jade, 2.63)
        w = p.shift(-11.0, a, 75.0, tilt=-90 * i)
        w.disc(0, 0, 1.6, 11.16, 5.84, milky, 1.79)
        w.sleeve(0, 0, -1.64, 6.83, 10.26, 2.63, bronze, 0.713)
        w.disc(0, 0, 4.76, 6.27, 1.68, hard, 0.43)
        w.bolt(0, 0, 5.62, 3.22, oxide, 0.428, "slot")
        z = p.shift(-10.93, a, 23.511, tilt=-90 * i)
        z.bolt(0, 0, 4.189, 2.56, silver, 0.527, "slot")
    p = face(r, "base", "front")
    plate(
        p,
        -24.1,
        0,
        0.052,
        185.2,
        10.85,
        "M I L L I    /    TRIPLE    BEAM      •      610 g     ×     0.1 g",
        None,
        dark,
        ivory,
    )
    serial(p, 97.0, 0, 0.122, 43.66, 9.55, "S27   –   18")
    p = Plane(r, "zero", "rear")
    p.grip(0, 0, 0, 9.157, 17.73, matte, 72, 0.257)
    p.disc(0, 0, 10.161, 6.08, 0.523, silver, 0.201)
    p.bolt(0, 0, 10.426, 2.71, steelblue, 0.227, "slot")
    p = face(r, "arm")
    p.box(2.0, 0, 0.096, 219.53, 21.64, 0.55, dark, 0.244)
    p.line(-86.0, 0, 103.0, 0, 0.407, 1.1, silver)
    p.label("S   2 7", -96.0, 0, 0.412, 4.193, ivory, True)
    p = face(r, "tail")
    p.bolts(14.85, 24.81, 2.682, 0.037, m=nickel, raised=0.528, drive="cross")
    p = Plane(r, "post/top")
    p.box(0, 0, -19.92, 14.1, 29.04, 8.911, dark, 2.23)
    p.box(0, 0, 28.311, 11.83, 24.373, 2.816, milky, 1.145)
    # Fixed card, 2 mm intervals. The free needle is registered independently.
    p = face(r, "scale", "front")
    p.box(0, 0, -0.368, 15.54, 19.72, 0.636, dark, 0.278)
    p.box(0, 0, 0.054, 15.123, 16.166, 0.181, buff, 0.089)
    p.strokes([(2.25, j, 6.75, j, 0.162) for j in (-6, -4, -2, 2, 4, 6)], 0.172, reading)
    p.line(-6.82, 0, 6.85, 0, 0.177, 0.247, blush)["balance_index"] = "datum"
    p.label("0", 5.78, 1.18, 0.173, 1.974, reading, True)
    q = face(r, "post/top", "front")
    plate(q, 0.147, -11.0, 0.04, 9.87, 10.21, "ZERO", None, jade, ivory, False)
    q.bolt(0, 20.31, 0.061, 1.953, hard, 0.58, "slot")
    for side in (-1, 1):
        q = Plane(r, "buffer" + str(side))
        q.box(6.756, 0, 0.441 * side, 3.713, 12.09, 2.267, steelblue, 0.426)
        q.box(1.01, 0, 1.411 * side, 13.479, 12.19, 0.51, oxide, 0.242)


def platter(r):
    retouch(
        r,
        [
            ("pivot", hard, 0.352),
            ("boss", hard, 0.588),
            ("mass", weight, 1.01),
            ("front rear", milky, 0.617),
            ("beam/pan", oxide, 0.76),
            ("needle", reading, 0.077),
        ],
    )
    # A single continuous top face with a turned underlip. Surface remains
    # exactly at the collision height within the whole working patch.
    hideone(r, "pan")
    p = Plane(r, "pan")
    plate0 = p.disc(0, 0, 1.494, 76.2, 1.012, steelpan, 0.367, n=160)
    plate0["plate_outer_mm"] = 152.4
    plate0["active_mm"] = 112.0
    p.sleeve(0, 0, -0.364, 75.223, 76.192, 3.371, steelpan, 0.453, n=160)
    p.sleeve(0, 0, -1.732, 73.342, 75.953, 1.207, steelpan, 0.538, n=160)
    p.disc(0, 0, -0.491, 56.0, 2.998, oxide, 0.723, n=120)
    p.disc(0, 0, -2.938, 39.04, 2.003, steelblue, 0.531)
    for a in (0, 90, 180, 270):
        q = p.shift(a=a)
        q.box(28.2, 0, -5.479, 41.062, 8.184, 4.78, oxide, 0.883)
        q.disc(43.18, 0, -3.29, 3.826, 3.25, steelblue, 0.72)
    p = Plane(r, "boss")
    p.sleeve(0, 0, 5.14, 7.983, 13.389, 5.54, steelblue, 0.536)
    p.sleeve(0, 0, 1.249, 7.981, 10.261, 2.379, silver, 0.367)
    p.sleeve(0, 0, -7.141, 7.97, 9.836, 4.29, brass, 0.389)
    p = Plane(r, "mass")
    for i in (-1, 1):
        p.sleeve(0, 0, 5.99 * i, 20.417, 20.528, 0.341, steelblue, 0.084)
    p.sleeve(0, 0, 10.761, 16.637, 17.088, 0.562, oxide, 0.072, n=104)
    p.label("A   •   27", 0, 0.47, 11.046, 6.496, steelblue, True)
    p.line(-6.67, -4.64, 6.67, -4.64, 11.052, 0.223, steelblue)
    # No mass is printed on the unknown insert.


def bx(r, name, side="top"):
    # All three rails, riders and the needle pivot with the suspended beam.
    i = r.nodes["front"][0]
    return Plane(r, name, axes=Matrix(r.poses[0, i, 3:].reshape(3, 3)) @ UNIT[side])


def beam(r):
    p = bx(r, "front")
    p.box(0.0, 0, 4.925, 42.15, 158.71, 0.473, dark, 0.229)
    for side in (-1, 1):
        p.line(-11.0, 74.3 * side, 9.2, 74.3 * side, 5.21, 0.373, silver)
        p.bolt(-14.7, 74.0 * side, 5.215, 1.94, oxide, 0.48, "slot")
    for j, (letter, pos0) in enumerate(((500, 0), (100, 72), (10, -72))):
        q = p.shift(4.3, pos0)
        q.label(str(letter) + " g", 0, 0, 5.213, 5.34, ivory, True, fit=20.21)
    p.label("610    /    0.1   g", 0.86, -34.8, 5.213, 4.41, paper, True)
    p.label("B   •   27", 0.86, 35.6, 5.223, 4.414, paper, True)
    p = bx(r, "rear")
    p.box(0, 0, 4.94, 6.62, 160.27, 0.531, jade, 0.238)
    for x in (-72, 0, 72):
        p.bolt(-0.1, x, 5.23, 2.107, hard, 0.213, "slot")
    p = bx(r, "needle", "front")
    p.line(-6.91, 0, 7.631, 0, 2.521, 0.202, paper)
    o = p.line(4.78, 0, 7.22, 0, 2.548, 0.284, blush)
    o["balance_index"] = "tip"
    for j, (name, pitch, n, grams) in enumerate(
        (("hundred", 36.0, 5, 100), ("ten", 18.0, 10, 10), ("fine", 18.0, 100, 0.1))
    ):
        # All lengths on the 10 g front beam are continuous; the other
        # two scales number the 10.044 mm detents in the contact model.
        rail = "rail/" + name
        radius(r, rail, 0.096, 3)
        recolor(r, rail, hard if j < 2 else oxide)
        q = bx(r, rail, "front")
        q.box(0, -2.54, 5.922, 207.36, 14.81, 1.14, dark, 0.379)
        q.box(0, -2.55, 6.492, 206.47, 13.55, 0.723, buff, 0.327)
        z = 6.891
        q.line(-98.0, 3.54, 98.0, 3.54, z, 0.16, reading)
        if j < 2:
            for c in range(n + 2):
                tag = f"tooth/{name}{c}"
                recolor(r, tag, oxide)
                radius(r, tag, 0.109, 3)
                length = 12.0 if c in (0, n + 1) else pitch - 10.044
                a = bx(r, tag)
                a.line(0, -4.78, 0, 4.78, 1.663, 0.166, silver)
                for side in (-1, 1):
                    t = side * (length * 0.5 - 0.43)
                    a.line(t, -5.37, t, 5.37, 1.666, 0.159, hard)
            q.ruler(
                -90,
                90,
                3.54,
                z,
                pitch,
                1,
                1,
                (-3.4, -3.4, -5.01),
                reading,
                0.191,
                lambda i: str(round(i * grams)),
                4.721,
            )
            q.line(-97.2, -7.18, 97.2, -7.18, z, 0.16, jade)
        else:
            q.ruler(
                -90,
                90,
                3.54,
                z,
                1.8,
                10,
                5,
                (-2.62, -4.057, -5.571),
                reading,
                0.134,
                lambda i: str(i // 10),
                4.367,
            )
            q.line(-97.2, -7.24, 97.2, -7.24, z, 0.16, blush)
        for i in (-1, 1):
            q.bolt(99.32 * i, -3.94, z, 1.18, hard, 0.293, "slot")
        q.label("g", 95.171, -4.514, z, 3.27, reading, True)
        o = q.line(-90.0, 3.54, -90.0, -1.62, z + 0.021, 0.188, blush)
        o["balance_index"] = "base_" + name
        o = q.line(90.0, 3.54, 90.0, -1.62, z + 0.021, 0.188, blush)
        o["balance_index"] = "end_" + name
        n0 = "grip/" + name
        shoe = "shoe/" + name
        # Preserve the actual convex sole, heel and chamfer of the coarse feet.
        radius(r, n0, 0.951 if j < 2 else 1.24, 5)
        recolor(r, n0, poise if j == 0 else dark if j == 1 else ebony)
        recolor(r, shoe, silver)
        if j == 2:
            radius(r, shoe, 0.129, 3)
        q = bx(r, n0, "front")
        q.box(0, 2.32, 11.063, 15.77, 14.823, 0.952, ebony, 0.461)
        q.box(0, 2.32, 11.541, 14.851, 13.68, 0.334, jade if j != 2 else milky, 0.154)
        q.label(
            ("500 g", "100 g", "10 g")[j], 0, 4.456, 11.758, 4.439, ivory if j != 2 else jet, True
        )
        q.label(
            ("d   100 g", "d   10 g", "d   0.1 g")[j],
            0,
            -0.392,
            11.757,
            2.971,
            ivory if j != 2 else jet,
        )
        q.bolt(0, -7.259, 11.07, 1.572, hard, 0.466, "slot")
        # A narrow pointer blade floats just in front of the rail scale.
        q.box(0, -13.54, 9.63, 8.451, 6.3, 2.231, steelblue, 0.27)
        q.box(0, -16.31, 9.101, 6.96, 4.576, 2.915, steelblue, 0.315)
        q.line(-2.541, -14.873, 0, -18.12, 10.781, 0.527, ivory)
        q.line(2.541, -14.873, 0, -18.12, 10.781, 0.527, ivory)
        q.box(0, -17.632, 10.475, 1.02, 3.44, 0.61, ivory, 0.063)
        o = q.line(0, -15.88, 0, -19.14, 10.795, 0.26, blush)
        o["balance_index"] = "index_" + name
        q = bx(r, n0)
        q.box(0, 0, 11.644, 15.363, 19.2, 0.532, ebony, 0.255)
        for i in (-1, 1):
            q.line(i * 0.118, -8.0, i * 0.118, 8.0, 11.945, 0.24, ivory if j != 2 else peach)
            q.bolt(i * 4.48, 0.075, 11.936, 1.27, oxide, 0.139, "slot")
        q = bx(r, n0, "rear")
        for i in range(8):
            q.line(-6.78, -4.15 + i * 1.83, 6.78, -4.15 + i * 1.83, 11.041, 0.469, steelblue)
    # Physical shim specimens get a visible edge for negative controls.
    for n in r.byname:
        if n.startswith("shim/"):
            recolor(r, n, bronze)


def case(r):
    # Companion cylindrical weight set, outside the working area. The insert
    # on the pan deliberately has no label revealing its hidden mass.
    p = Plane(r, None, "top", (398.0, 392.0, 0.0), turn=4.3)
    for i in (-1, 1):
        for j in (-1, 1):
            p.disc(i * 107, 53.12 * j, 1.762, 6.338, 3.523, rubber, 0.693)
    mould(
        p,
        [
            (3.49, 251.04, 138.137, 7.88, 0, 0),
            (20.896, 255.36, 141.12, 8.29, 0, 0),
            (23.451, 255.88, 141.39, 8.041, 0, 0),
        ],
        dark,
        0.617,
    )
    p.box(0, 0, 23.44, 247.93, 133.1, 2.88, baize, 1.311)
    for j in (-1, 1):
        p.box(0, 67.21 * j, 24.23, 248.74, 5.343, 11.67, jade, 2.518)
        p.box(j * 124.72, 0, 24.23, 5.37, 133.19, 11.643, jade, 2.518)
        p.box(78.0 * j, -71.149, 18.0, 28.653, 4.12, 12.61, hard, 0.732)
        p.box(78.0 * j, -73.483, 19.024, 14.22, 4.319, 7.32, bronze, 0.517)
    p = p.shift(w=24.89)
    for j, (x, y, g) in enumerate(
        (
            (-84.67, 10.0, 200),
            (-22.57, 19.91, 100),
            (31.74, 24.6, 50),
            (74.0, 27.211, 20),
            (101.0, 28.81, 10),
            (28.72, -22.21, 20),
            (62.22, -21.74, 10),
            (94.21, -21.66, 5),
        )
    ):
        q = p.shift(x, y)
        a = (3.286 if j < 3 else 3.357) * g ** (1 / 3)
        h = 1.062 * a
        q.disc(0, 0, 0.45, a + 2.252, 0.912, ebony, 0.409, n=56)
        q.sleeve(0, 0, 1.094, a + 0.372, a + 1.924, 1.951, dark, 0.511, n=64)
        q.disc(0, 0, 0.915 + h * 0.5, a, h, poise if j < 3 else weight, 0.771, n=88)
        q.sleeve(0, 0, h + 0.861, a * 0.679, 0.776 * a, 0.235, steelblue, 0.093, n=68)
        q.label(str(g), 0, 0, h + 0.966, a * 0.671, jet, True)
        q.label(str(g) + " g", 0, -a - 6.46, 0.06, 4.14, ivory, True)
    plate(p, -53.79, -43.581, 0.053, 105.56, 15.21, "MASS     /     SET    B", None, milky, jet)


def balance(r):
    body(r)
    platter(r)
    beam(r)
    case(r)
