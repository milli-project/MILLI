"""Granular specimens, protected screw jack and a pointer attached to the actual pivot."""

from .machining import Plane, face, recolor, radius, half, pos
from .tooling import plate, serial
from .structure import retouch, navy, china, saffron, sol, etched, stop, slate, foam, trunk
from .atelier import al, black, steel, rubber, paper, cable, ivory, mat, grain_stone, void
from .surfaces import (
    silver,
    steelblue,
    hard,
    oxide,
    nickel,
    jet,
    matte,
    ivor,
    brass,
    resin,
    sea,
    alloy,
    crystal,
)
from .edition import show
from .finishing import relief

rock = grain_stone(
    "Quartzite / sawn face",
    ["1E2326", "5B5D60", "928B7D", "BCB2A3", "DFDAD1", "FAF4E6"],
    8.22,
    0.49,
)
bed = grain_stone(
    "Aggregate / lower", ["101617", "41484C", "61666A", "8A8986", "BBBCB7", "CBCAC6"], 9.34, 0.457
)
fine = grain_stone(
    "Stone / fine stratum", ["3D3028", "68594C", "847467", "B2A190", "DED5C4"], 14.27, 0.522
)
lap = alloy("Tilting bed / fine grey", "5F7179", 0.335, 0)
tint = crystal("Angle display / hard coated", "E4F9FC", 0.965, 0, 1.42, 0.135)
pol = mat("Green reflector / angle LCD", "A8BEB1", 0.028, 0.419, 12, 0.063)
for a in (rock, bed, fine):
    relief(a, 15.2, 0.0017, 0.144, (1.052, 1.172, 1.216))


def plinth(r):
    retouch(
        r,
        [
            ("plinth transmission", china, 1.17),
            ("drive", navy, 1.1),
            ("post", silver, 0.68),
            ("inclinometer", trunk, 2.32),
            ("support", slate, 1.92),
            ("rack", silver, 0.43),
            ("catch", rubber, 1.04),
            ("end", steelblue, 0.77),
            ("well", matte, 0.19),
        ],
    )
    t = Plane(r, "plinth")
    t.box(0, 0, -5.74, 175.49, 270.43, 3.55, navy, 1.534)
    t.box(0, 0, -3.81, 175.28, 270.31, 0.417, matte, 0.192)
    q = face(r, "plinth")
    # Draw bolts clear of the fork, the encoder and the transmission.
    for x, y in ((-79, 81), (-79, -126), (-79, 126), (77, 126), (77, -126), (77, -41)):
        q.bolt(x, y, -0.077, 2.383, hard, 0.379)
    # The long nameplate follows the long left edge of the bed.
    plate(
        q.shift(-65, 1, 0, 90),
        0,
        0,
        0,
        112,
        19.77,
        "TILT     /     FRICTION",
        "M I L L I     •     MATERIALS     24",
        navy,
        ivor,
    )
    serial(q, 6, 121, 0.009, 63, 11.41, "MT   24      /      03    •    2026")
    # Recessed adjustable levelling feet, one at each end of the central die casting.
    for i in (-1, 1):
        for j in (-1, 1):
            n = f"foot{i}/{j}"
            radius(r, n, 0.67)
            p = Plane(r, n)
            p.sleeve(0, 0, 1.17, 7.273, 8.11, 1.067, oxide, 0.14)
            p.sleeve(0, 0, 0.31, 7.26, 7.641, 0.32, black, 0.081)
    for k in ("support", "transmission"):
        p = Plane(r, k)
        a, h, z = half(r, k)[[1, 0, 2]]
        for i in (-1, 1):
            for j in (-1, 1):
                f = p.shift(i * (a - 8.1), j * (h - 9.59))
                top = pos(r, k)[2] - z
                f.disc(0, 0, -z - 0.5 * top, 6.41, top, rubber, 0.522)
                f.disc(0, 0, -z - 0.7, 6.82, 1.49, steelblue, 0.268)
                f.bolt(0, 0, z, 1.71, oxide, 0.173)
    p = face(r, "support", "front")
    p.label("U P P E R", 0, 1.14, 0.069, 5.17, paper, True)
    p.line(-14, -3.13, 14, -3.13, 0.04, 0.37, sol)
    for i in (-1, 1):
        f = face(r, "support")
        f.line(i * 14.1, -22, i * 14.1, 22, 0.023, 0.273, al)
        f.line(4, 28 * i, -4, 28 * i, 0.029, 0.24, sol)
    q = face(r, "catch")
    for k in range(-15, 16):
        q.box(k * 2.33, 1.44, 0.087, 0.49, 27.85, 0.24, trunk, 0.114)
    p = face(r, "end", "front")
    p.bolts(32, 6.4, 1.823, m=hard, raised=0.267)
    plate(p, 0, 0, 0.035, 51.6, 12, "CATCH   TRAY", None, saffron, jet, False)
    for j in (-1, 1):
        q.box(j * 37.1, 2.8, 5.41, 3.85, 33.61, 11.04, steelblue, 0.64)
        q.line(j * 32.48, -10.52, j * 32.48, 12.74, 0.352, 0.714, sol)
    p = face(r, "post", "front")
    for i in (-1, 1):
        p.box(6.32 * i, -12, 0.064, 1.46, 205.32, 0.168, steelblue, 0.07)
        p.box(6.27 * i, -12, 0.15, 0.493, 204, 0.115, jet, 0.054)
    p.label("T I L T       •      24", 0, -54, 0.071, 4.72, jet, True, angle=90)
    t = Plane(r, "post")
    t.box(0, 0, -112.83, 35.65, 29.46, 9.66, navy, 1.53)
    for j in (-1, 1):
        t.bolt(j * 14.11, 0, -108.01, 1.94, oxide, 0.31)


def coupons(r):
    retouch(
        r,
        [
            ("upper", rock, 0.098),
            ("lower", bed, 0.097),
            ("lining", black, 0.133),
            ("shoulder", brass, 0.214),
            ("stopper", trunk, 0.411),
            ("side1 side-1", steelblue, 0.341),
            ("incline", lap, 0.68),
            ("trunnion", hard, 0.186),
        ],
    )
    # A thin painted witness on the two polished ends reveals relative motion.
    # The bedding plane and both side gripping faces stay free of added solids.
    q = face(r, "upper")
    q.label("T  2 4     /     U", 0, 12, 0.019, 3.81, etched, True)
    q.line(-8.6, 6.49, 8.6, 6.49, 0.016, 0.31, stop)
    for j in (-1, 1):
        q.line(j * 6.2, -9.26, j * 6.2, -23.13, 0.023, 0.47, stop)
        q.line(j * 6.2, -23.13, j * 6.2 - 1.38, -20.3, 0.023, 0.497, stop)
        q.line(j * 6.2, -23.13, j * 6.2 + 1.38, -20.3, 0.023, 0.497, stop)
    for side in ("front", "rear"):
        for n, txt in (("upper", "U"), ("lower", "L")):
            q = face(r, n, side)
            q.label(txt, -7.41, 0, 0.016, 4.32, paper if n == "lower" else etched, True)
            q.label("24", 6.89, 0, 0.016, 3.66, paper if n == "lower" else etched, True)
            h = half(r, n)[2]
            q.line(0, -h + 0.149, 0, h - 0.149, 0.014, 0.81, stop if n == "upper" else sol)
    # Lateral scribe marks are ink and carry no thickness on either grasp face.
    for side in ("right", "left"):
        for n in ("upper", "lower"):
            q = face(r, n, side)
            h = half(r, n)[2]
            for j in (-1, 1):
                q.label("|", j * 19.88, 0, 0.003, 9.6, stop if n == "upper" else paper, True)
                q.label(
                    ("A" if n == "upper" else "B") + str(int(1.5 + 0.5 * j)),
                    j * 11.47,
                    0,
                    0.004,
                    3.21,
                    etched if n == "upper" else ivory,
                    True,
                )
    for s in (-1, 1):
        p = face(r, "side" + str(s))
        for v in (-70, -20, 33, 71):
            p.bolt(0, v, -0.052, 0.896, hard, 0.147, "cross")
        p.line(0, -54, 0, -32, 0.017, 0.37, sol)
        p = face(r, "stopper", "left" if s > 0 else "right")
        p.bolt(0, -5.31, 0.021, 1.261, oxide, 0.183, "slot")
    q = face(r, "incline")
    for j in (-1, 1):
        q.line(31.56 * j, -91, 31.56 * j, 91, 0.016, 0.3, ivor)
        for u in (26.51 * j, 36 * j):
            q.bolt(u, 95.6, -0.077, 1.342, hard, 0.182)
            q.bolt(u, -94.33, -0.061, 1.328, hard, 0.193)
        p = q.shift(-25.5 * j, -4, 0, 90 * j)
        p.ruler(
            -40,
            40,
            0,
            0.014,
            1,
            10,
            5,
            (1.16, 1.993, 3.141),
            ivor,
            0.136,
            lambda i: str(abs(i - 40)),
            2.68,
        )
        p.line(-40, 0, 40, 0, 0.026, 0.217, ivor)
    q.label("S L I P", 0, -77, 0.044, 4.84, ivor, True)
    q.line(0, -68, 0, -55, 0.044, 0.52, sol)
    q.line(0, -68, -1.88, -64, 0.044, 0.53, sol)
    q.line(0, -68, 1.88, -64, 0.044, 0.53, sol)
    plate(q, 0, 69, 0.019, 51.21, 19.19, "TILT     STAGE", "M I L L I   /   MT", matte)


def sector(r):
    # Scale fixed to the near fork, needle keyed directly to the moving trunnion.
    y = -17.3
    q = Plane(r, "hub-1", "right", (252, y, 49))
    q.lathe(
        0, 0, -0.99, [(34.33, 0), (65.1, 0), (65.1, 2.09), (34.33, 2.09)], navy, 88, 0.337, -5, 85
    )
    q.lathe(
        0,
        0,
        1.09,
        [(40.5, 0), (63.62, 0), (63.62, 0.26), (40.5, 0.26)],
        ivor,
        93,
        0.058,
        -3.8,
        82.4,
    )
    q.graduation(
        0,
        0,
        1.401,
        62.69,
        75,
        0,
        75,
        5,
        5,
        (3.34, 3.34, 6.278),
        0.153,
        jet,
        lambda i: str(i),
        52.16,
        3.265,
        True,
        True,
    )
    q.lathe(0, 0, 1.39, [(44.8, 0), (45.13, 0), (45.13, 0.03), (44.8, 0.03)], stop, 83, 0, 0, 75)
    q.lathe(0, 0, 1.39, [(62.52, 0), (62.68, 0), (62.68, 0.03), (62.52, 0.03)], jet, 83, 0, 0, 75)
    q.label("DEG", 31.2, 24.25, 1.431, 2.91, sol, True, angle=-52)
    for theta in (1.4, 73.3):
        f = q.shift(a=theta)
        f.box(22, 0, -0.526, 40, 5.88, 1.24, navy, 0.51)
        f.bolt(37.15, 0, 1.17, 1.4, hard, 0.174, "slot")
    q.disc(0, 0, -1.95, 7.462, 5.17, steelblue, 0.37)
    q.disc(0, 0, 0.11, 6.11, 2.98, hard, 0.217)
    q.sleeve(0, 0, 1.381, 4.61, 5.7, 0.471, oxide, 0.143)
    a = Plane(r, "trunnion", "right", (252, y, 49), turn=r.readings[0]["q"])
    a.disc(0, 0, 2.36, 4.47, 1.54, brass, 0.332)
    a.line(-4.82, 0, 41, 0, 2.464, 1.55, stop, 0.91)
    a.line(40, 0, 62.84, 0, 2.514, 0.391, stop, 0.536)["inclination_pointer"] = True
    a.bolt(0, 0, 3.09, 2.544, steel, 0.249, "slot")
    for i in (-1, 1):
        n = "hub" + str(i)
        f = face(r, n, "right" if i < 0 else "left")
        f.sleeve(0, 0, 0.212, 6.694, 9.21, 0.772, slate, 0.177)
        if i > 0:
            f.disc(0, 0, 0.616, 6.21, 1.836, oxide, 0.23)
            f.bolt(0, 0, 1.445, 3.34, hard, 0.412)
        t = face(r, n, "left" if i < 0 else "right")
        t.disc(0, 0, 0.734, 6.47, 1.653, brass, 0.167)
        t.sleeve(0, 0, 1.296, 4.81, 5.963, 1.52, oxide, 0.241)
        q = face(r, "fork" + str(i), "front")
        q.bolt(0, -6.2, 0.018, 1.783, hard, 0.36, "hex")
    # The encoder lead descends into the frame, never through the specimen path.
    q = Plane(r, "plinth", "top", (0, 0, 0))
    q.wire(
        [(-98, 252, 49), (-106, 252, 49), (-110, 252, 45), (-110, 252, 29), (-110, 257, 19)],
        1.251,
        cable,
    )
    q.disc(-110, 257, 20.46, 3.13, 1.72, rubber, 0.639)


def jack(r):
    # Telescoping rod inside the machine bed. The lower shank passes through a
    # concealed well, with the visible guide lip below the crown at min. lift.
    q = Plane(r, "well", "top", (413, 41, 20))
    q.disc(0, 0, -17.86, 9.61, 3.94, steelblue, 0.83)
    q.sleeve(0, 0, 2.27, 3.82, 10.743, 3.06, slate, 0.47)
    q.sleeve(0, 0, 6.83, 3.566, 6.971, 7.628, oxide, 0.32)
    q.sleeve(0, 0, 10.94, 3.598, 6.96, 1.98, brass, 0.231)
    q.sleeve(0, 0, 12.068, 3.513, 5.42, 0.51, jet, 0.11)
    for i in range(4):
        q.shift(a=45 + i * 90).bolt(8.842, 0, 3.66, 1.021, steel, 0.137)
    radius(r, "ram", 0.159)
    recolor(r, "ram", hard)
    # At the lowest setting the rod terminates above the bench. At maximum
    # recorded lift it still overlaps the top bush. Only the crown transmits load.
    p = Plane(r, "ram")
    p.disc(0, 0, -15.93, 3.43, 21.964, nickel, 0.103, n=72, name="Jack / internal extension")
    p.sleeve(0, 0, 3.67, 3.412, 3.54, 0.42, steelblue, 0.072)
    p.disc(0, 0, 5.903, 2.778, 1.997, oxide, 0.216)
    recolor(r, "crown", nickel)
    # Captive input spindle and freely rotating sleeve around the crank peg.
    retouch(
        r,
        [
            ("handwheel", matte, 0.843),
            ("hub", hard, 0.532),
            ("handle", navy, 0.952),
            ("stud", nickel, 0.269),
        ],
    )
    p = face(r, "transmission")
    p.disc(1, 2, 2.574, 15.833, 5.16, slate, 0.693)
    p.disc(1, 2, 5.673, 11.53, 1.14, brass, 0.327)
    p.disc(1, 2, 6.84, 6.72, 2.238, steel, 0.292)
    p = Plane(r, "handwheel")
    p.grip(0, 0, 0, 37.234, 5.48, trunk, 131, 0.49)
    p.sleeve(0, 0, 3.64, 36.27, 37.01, 0.733, steelblue, 0.227)
    p.sleeve(0, 0, 4.432, 33.93, 34.72, 0.206, silver, 0.069)
    p.sleeve(0, 0, 4.481, 12.42, 12.97, 0.269, brass, 0.074)
    p.graduation(
        0,
        0,
        4.531,
        33.144,
        72,
        90,
        -360,
        6,
        3,
        (1.19, 1.72, 3.09),
        0.222,
        ivor,
        lambda i: str(i * 5) if i != 36 else None,
        27.36,
        3.497,
        True,
    )
    for i in (0, 90, 180):
        f = p.shift(a=i)
        f.bolt(18.11, 0, 4.465, 1.431, oxide, 0.206, "slot")
    f = face(r, "hub")
    f.sleeve(0, 0, 0.016, 5.94, 6.33, 0.139, matte, 0.042)
    f.bolt(0, 0, -0.062, 4.48, slate, 0.354)
    p = face(r, "handle")
    p.disc(0, 0, -0.014, 5.783, 0.162, trunk, 0.053)
    p.sleeve(0, 0, 0.069, 4.8, 5.32, 0.101, silver, 0.036)
    p.bolt(0, 0, 0.052, 2.272, oxide, 0.23, "hex")
    p = face(r, "drive")
    p.line(-69, 13, -18, 13, 0.051, 0.459, ivor)
    p.line(-18, 13, -23, 11.07, 0.051, 0.459, ivor)
    p.line(-18, 13, -23, 14.93, 0.051, 0.459, ivor)
    p.label("C R A N K", 34.0, 10.74, 0.058, 4.37, ivor, True)
    p.label("17   mm     /    rev", 33.93, 5.21, 0.066, 3.79, ivor)


def sensor(r):
    p = face(r, "inclinometer", "front")
    p.box(0, 0, 0.038, 61.84, 37.61, 0.957, navy, 0.45)
    p.box(0, 1, 0.646, 57.56, 19.287, 0.796, black, 0.38)
    p.box(0, 1, 1.072, 55.14, 16.37, 0.55, pol, 0.261)
    p.box(0, 1, 1.86, 55.92, 16.82, 0.749, tint, 0.349)
    p.bolts(27.76, 15.03, 1.215, 0.51, m=hard, raised=0.146, drive="cross")
    p.label("M I L L I", -15.9, 14.62, 0.546, 3.83, paper, True)
    p.label("INCLINOMETER", 10.67, 14.52, 0.566, 3.139, paper, True)
    p.label("ABS", -22.33, 4.91, 1.425, 2.37, jet, True)
    p.label("TILT", -22.19, -2.88, 1.425, 2.275, jet, True)
    p.sleeve(21.336, 4.47, 1.43, 1.038, 1.531, 0.042, jet, 0.018, n=36)
    p.label("DEG", 21.65, -2.83, 1.422, 2.31, jet, True)
    for text, u, m in (("ON", -15.14, sea), ("ZERO", 0, slate), ("HOLD", 15.14, slate)):
        p.box(u, -13.41, 0.87, 12.128, 6.823, 0.921, black, 0.445)
        p.box(u, -13.41, 1.244, 11.552, 6.11, 1.13, m, 0.541)
        p.label(text, u, -13.41, 1.847, 2.763, paper, True)
    rows = [format(round(d["q"], 3) + 0.0, "06.3f") for d in r.readings]
    if any(len(s) != 6 for s in rows):
        raise ValueError("inclination exceeds scale")
    for i, x in enumerate((-14.39, -7.62, -2.85, 1.861, 8.661, 15.41)):
        for c in sorted({s[i] for s in rows}):
            o = p.label(c, x, 1.26, 1.414, 11.04, jet, True)
            o["inclinometer_index"] = i
            show(r, o, [s[i] == c for s in rows])
    p = face(r, "inclinometer", "right")
    for i in range(6):
        p.line(-7.77, 5.21 + i * 1.584, 7.77, 5.21 + i * 1.584, 0.046, 0.73, resin, 0.074)
    serial(p, 0, -5.53, 0.123, 19.67, 8.29, "SC  /  24")
    p = face(r, "inclinometer", "rear")
    p.box(0, -1, 0.215, 54.7, 30.74, 0.732, slate, 0.362)
    p.bolts(23.22, 11.81, 1.131, 0.573, m=oxide, raised=0.256, drive="cross")
    p.label("ANGLE      /      ENCODER", 0, 7.21, 0.66, 3.144, ivor, True)
    p.box(0, -4.15, 0.69, 37.914, 12.184, 0.42, trunk, 0.186)
    p.label("2   x   AAA", 0, -4.41, 0.921, 2.41, paper, True)


def samples(r):
    # Grain and marks are cosmetic. The six spare coupons remain at the edge of the bench.
    q = Plane(r, None, "top", (431, 406, 0), turn=6.31)
    q.box(0, 0, 13.75, 237, 167, 27.5, slate, 4.63)
    q.box(0, 0, 25.98, 236.8, 166.6, 3.78, navy, 1.693)
    q.box(0, 0, 26.94, 226, 156, 5.12, foam, 2.43)
    for i in (-1, 1):
        q.box(i * 71, -84.22, 16, 33, 5.1, 18.3, steelblue, 1.141)
        q.box(i * 71, -86.13, 18, 23.17, 4.771, 9.27, hard, 1.32)
        q.box(i * 72.21, 84.1, 20, 39.22, 5.94, 14.676, black, 1.207)
        for j in range(3):
            x = 74 * (j - 1)
            y = i * 24 + 11.75
            p = q.shift(x, y, 29.46, ((i * j + 0.5) * 0.76))
            p.box(0, 0, 1.241, 62.58, 32.88, 3.02, void, 1.48)
            p.box(0, 0, 5.62, 56, 26, 11.69, (fine, bed, rock)[j if i == 1 else 2 - j], 0.23)
            p.label(
                ("B" if i < 0 else "A") + "   /   0" + str(j + 1),
                -8,
                0.02,
                11.51,
                4.315,
                ivor if j == 1 else jet,
                True,
            )
            p.line(7.52, 0.06, 23, 0.06, 11.495, 0.58, sol if j == 1 else stop)
            for a in (-1, 1):
                p.line(23, 0.06, 20, 0.06 + a * 1.71, 11.496, 0.611, sol if j == 1 else stop)
    serial(q, 71.7, -53, 29.55, 47.64, 15.71, "MT     /     24 - 03")
    plate(
        q,
        -29,
        -52.91,
        29.56,
        124,
        24,
        "SHEAR    /    SPECIMENS",
        "56   ×   26     mm       •       PAIRS",
        ivor,
        jet,
    )


def slip(r):
    plinth(r)
    coupons(r)
    sector(r)
    jack(r)
    sensor(r)
    samples(r)
