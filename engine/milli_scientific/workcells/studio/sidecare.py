"""Fixed service equipment, outside the physical reach of the arm."""

from math import cos, sin, pi, radians
from mathutils import Vector
from .bay import X, Z, NAMES

STOCK = (
    ["Iris stop", "Rail carrier", "Beam dump", "Polarizer", "Lens tube", "Adapter"],
    ["Objective", "Slide box", "Stage key", "Reticle", "Condenser", "Lens paper"],
    ["Comparator", "Arbor", "Test indicator", "Vee block", "Gauge pins", "Stand"],
    ["BNC lead", "Hook probe", "DMM lead", "Clip pair", "Terminator", "Adapter"],
    [
        "Coupon set",
        "Steel wedge",
        "Alignment pin",
        "Extensometer",
        "Grip insert",
        "Backstop",
    ],
    ["Rod clamp", "Mass set", "Spring", "Hanger", "String", "Bob"],
)


def lamp(a):
    a.at("Counterbalanced arm")
    b, c = a.box, a.shaft
    finish = ("black", "light", "sage", "ally", "black", "light")[a.family]
    variant = (a.family + a.num // 4) % 3
    p = Vector((-30, 4, 5.4))
    q = Vector((-33 - a.num % 3, 12.0, 40.0 - a.num % 4))
    z = Vector((-10.0 + a.num % 5, -4, 59 - a.num % 3))
    for radius, d, h, m in [
        (7.5, 0.31, 0.155, "rubber"),
        (7.62, 1.5, 1.06, finish),
        (6.8, 0.29, 1.87, finish),
        (2.1, 1.4, 2.66, "black"),
        (1.65, 1.3, 3.55, "ally"),
    ]:
        c((-30, 4, h), radius, d, m, e=0.1)
    b((-30, 4, 4.7), (3, 3, 2.6), finish, 0.39)
    for d in [p, q, z]:
        c(d, 1.88, 4.64, finish, X, 0.2)
        for side in (-1, 1):
            c(d + Vector((0, side * 2.31, 0)), 1.58, 0.5, "ally", X, 0.09)
        c(d + Vector((0, -2.73, 0)), 0.97, 0.48, "rubber", X, 0.085, 28)
        a.screw(d + Vector((0, -3.02, 0)), 0.5, X)
    for u, v in ((p, q), (q, z)):
        d = v - u
        cross = d.cross(Vector((0, 1, 0))).normalized()
        for off in (-1, 1):
            r = (cross * 1.25 + Vector((0, 0.27, 0))) * off
            a.between(u + r, v + r, 0.43, finish, 0.09, 0.91)
            leg = u + d * 0.18 + r
            a.between(leg, leg + Vector((0, off * 1.31, 0)), 0.22, "chrome")
            pin = v + r + Vector((0, off * 1.2, 0))
            foot = leg + Vector((0, off * 1.2, 0))
            a.between(foot, foot + d * 0.21, 0.11, "chrome")
            a.spring(foot + d * 0.21, pin, 0.411, 27, 0.087)
        a.wire(
            [
                u + Vector((0, 1.2, 0)),
                u + d * 0.36 + Vector((0.2, 1.42, 0)),
                v + Vector((0, 1.4, 0)),
            ],
            0.19,
            "coal",
        )
    a.wire(
        [
            p + Vector((0, 1.54, 0)),
            (-32, 7, 3.3),
            (-34.4, 12, 0.19),
            (-36.9, 16, 0.19),
            (-36.8, 49, 0.19),
            (-34, 65, 0.19),
            (-31.0, 68, 1.8),
            (-30.0, 69.81, 4.2),
        ],
        0.187,
        "rubber",
    )
    b((-29, 74.75, 4.9), (12.6, 4.64, 9.8), "blue", 0.45)
    b((-29, 72.35, 5.1), (11.8, 0.29, 8.72), "light", 0.13)
    c((-30, 72.1, 4.2), 2.32, 0.75, "ebony", X, 0.08)
    c((-30, 71.57, 4.2), 1.85, 1.32, "coal", X, 0.24)
    c((-30, 70.66, 4.2), 0.52, 0.72, "black", X, 0.11)
    for i in range(3):
        c((-30, 70.16 - 0.21 * i, 4.2), 0.4, 0.14, "rubber", X, 0.015)
    b((-26, 72.06, 4.24), (1.7, 0.55, 2.87), "coal", 0.05)
    b((-26, 71.81, 4.24), (1.3, 0.37, 2.39), "red", 0.022, (0.2, 0, 0))
    a.text("TASK LIGHT", (-29, 72.184, 8.23), 0.83, "black", X, True)
    a.at("Articulated lamp head", z, (radians(-7), radians(-18), 0))
    c((0, 0, -2.73), 1.09, 4.45, "ally")
    if variant == 0:
        b((0, 0, -5.53), (23.7, 5.4, 2.42), finish, 0.74)
        for i in range(18):
            b((-8.5 + i, 0, -4.314), (0.48, 3.63, 0.025), "black", 0.007)
        b((0, 0, -6.66), (22.68, 4.65, 0.41), "ebony", 0.17)
        b((0, 0, -6.88), (21.94, 4.01, 0.13), "warm", 0.064)
        a.light((0, 0, -7.1), (0, 0, -45), (21.4, 3.94), 11850, "FFE7BF")
    elif variant == 1:
        c((0, 0, -6.35), 3.5, 5.8, finish, e=0.42)
        c((0, 0, -12), 9.85, 6.5, finish, e=0.16, end=3.36)
        for i in range(24):
            u = 2 * pi * i / 24
            b(
                (3.477 * cos(u), 3.477 * sin(u), -5.76),
                (0.075, 0.405, 2.13),
                "ebony",
                0.032,
                (0, 0, u),
            )
        c((0, 0, -15.21), 9.79, 0.34, "light", e=0.12)
        c((0, 0, -15.4), 8.12, 0.08, "warm")
        a.tire((0, 0, -15.24), 9.78, 0.19, finish)
        a.light((0, 0, -15.62), (0, 0, -46), (12, 12), 12250, "FFDFB9")
    else:
        b((0, 0, -4.73), (4.32, 4.13, 2.08), finish, 0.46)
        a.tire((0, -9.93, -5), 8.39, 1.77, finish)
        a.tire((0, -9.93, -6.35), 8.39, 0.53, "warm")
        c((0, -9.93, -4.83), 6.88, 0.49, "ice", e=0.16, n=80)
        a.tire((0, -9.93, -4.66), 6.77, 0.21, "coal")
        a.light((0, -9.93, -7.1), (0, -9.93, -46), (11.4, 11.4), 9400, "FFE7BD")
    a.at("Ambient task lighting")
    a.light((-16, -39, 83), (6, 31, 15), (43, 24), 37100, "E2EEFF")
    a.light((28, 4, 38), (4, 44, 12), (4.6, 23.62), 7340, "F4F9FF")
    a.light((-33, 59, 39), (-1, 35, 15), (4.8, 19.55), 6620, "F8E6C8")
    a.light((32, 51, 76), (0, 41, 6), (6, 31), 9570, "FFDEB2")


def rack_card(a):
    # An instrument inventory with four magnetic tabs on the wall.
    a.at(
        "Stockroom issue card",
        (7 + a.num % 5, 77.05, 37.9),
        (0, radians((a.num % 4 - 2) * 0.9), 0),
    )
    b, t, c = a.box, a.text, a.shaft
    b((0, 0, 0), (21.1, 0.071, 29.72), "ivory", 0.034)
    b((0, -0.041, 11.55), (18.9, 0.012, 3.55), "teal", 0.004)
    t("EQUIPMENT   /   " + a.key, (-8.9, -0.057, 11.97), 1.19, "ivory", X, True, "LEFT")
    t(
        "ISSUE    •    RETURN    /    " + NAMES[a.family].upper(),
        (-8.91, -0.057, 10.67),
        0.65,
        "ivory",
        X,
        False,
        "LEFT",
    )
    for x in (-9, 9):
        for z in (-14.04, 14.04):
            c((x, -0.2, z), 0.59, 0.422, "brass" if x < 0 else "chrome", X, 0.057)
    for x, h in ((-7.7, "ID"), (-2.55, "PART"), (4.3, "IN"), (7.5, "OUT")):
        t(h, (x, -0.061, 8.15), 0.79, "ink", X, True)
    for j in range(13):
        z = 7.42 - 1.43 * j
        b((0, -0.047, z), (18.13, 0.013, 0.024), "ash", 0.004)
        if j == 12:
            break
        i = j % 6
        t(str(a.num * 20 + 14 + j).zfill(3), (-7.54, -0.067, z - 0.68), 0.77, "ink")
        t(STOCK[a.family][i], (-5.86, -0.067, z - 0.68), 0.69, "ink", X, False, "LEFT")
        if j < 8 + a.num % 4:
            off = a.rng.uniform(-0.1, 0.1)
            x = 4.27 + off
            a.wire(
                [
                    (x - 0.48, -0.079, z - 0.64),
                    (x, -0.079, z - 0.97),
                    (x + 0.53, -0.079, z - 0.25),
                ],
                0.03,
                "blue",
                False,
            )
            if j < 5 or j % 2:
                t(
                    str(14 + j % 8).zfill(2) + " / " + str(j + 1).zfill(2),
                    (7.55, -0.069, z - 0.6),
                    0.59,
                    "blue",
                )
    for x in (-9.05, -6.46, 2.9, 5.84, 9.05):
        b((x, -0.049, -0.56), (0.02, 0.01, 18.52), "ash", 0.002)
    for x in range(39):
        b(
            (-8.16 + x * 0.22, -0.061, -12.47),
            (a.rng.choice((0.06, 0.14, 0.152)), 0.017, a.rng.uniform(1.22, 1.45)),
            "ink",
            0.002,
        )
    t("MILLI   /   SCIENCE", (4.76, -0.072, -12.47), 0.732, "ink", X, True)


def logbook(a):
    angle = radians(-7.0 + 2 * (a.num % 6))
    a.at("Service notebook", (-15, -35, 0.0), (0, 0, angle))
    b, c, t = a.box, a.shaft, a.text
    face = ("cedar", "teal", "teal", "ink", "red", "blue")[a.family]
    b((0, 0, 0.195), (30.66, 22.31, 0.39), face, 0.162)
    b((0.0, 0.0, 0.214), (2.26, 22.58, 0.41), face, 0.197)
    for s in (-1, 1):
        x = 7.31 * s
        b((x, 0.0, 0.656), (14.48, 21.34, 0.55), "cork", 0.13)
        for j in range(7):
            b(
                (x + 0.025 * s, 0.043 * cos(j), 0.492 + j * 0.074),
                (14.46 + 0.03 * sin(j), 21.39 + 0.023 * sin(j), 0.038),
                "ivory",
                0.016,
            )

        # The paper rises toward the glued seam and gently rolls down at the outer edge.
        def h(u):
            return (
                0.955 + 0.64 * (1.0 - u / 14.56) ** 4 - 0.19 * (1.0 - u / 14.56) ** 14
            )

        pts = [
            (s * (0.05 + k * 0.485), y, h(k * 0.485))
            for k in range(31)
            for y in (-10.58, 10.58)
        ]
        f = [[2 * k, 2 * k + 2, 2 * k + 3, 2 * k + 1][::s] for k in range(30)]
        ob = a.shape(pts, f, Z, "ivory")
        for cell in ob.data.polygons:
            cell.use_smooth = True
        for j in range(23):
            y = 7.21 - j * 0.724
            a.wire(
                [
                    (s * (0.05 + i * 0.485), y, h(i * 0.485) + 0.008)
                    for i in range(3, 29)
                ],
                0.008,
                "ash",
                False,
            )
            if j < 8 or (s < 0 and j < 17):
                # Actual bench inventory and inspection fields on the curved page.
                col = STOCK[a.family]
                field = (
                    ["RECEIVED", *col, "", "STORE", *col, "", "RETURN"]
                    if s < 0
                    else [
                        "CHECK",
                        *["Clean", "Inspect", "Seat", "Align", "Verify", "Release"],
                        "SIGN",
                    ]
                )[j]
                if not field:
                    continue
                u = 9.48
                title = j in (0, 8, 16) or (s > 0 and j == 7)
                rot = (0.0, s * 0.008, radians(a.rng.uniform(-1.0, 1.0)))
                t(
                    field,
                    (s * u, y + 0.273, h(u) + 0.046),
                    0.49 if title else 0.505,
                    "ink" if title else "blue",
                    rot,
                    title,
                )
                if not title:
                    U = 12.61 if s < 0 else 6.36
                    t(
                        str((j + a.num - 1) % 9 + 1).zfill(2),
                        (s * U, y + 0.273, h(U) + 0.022),
                        0.447,
                        "blue",
                        (0, s * 0.174 * (1 - U / 14.56) ** 3, 0),
                    )
                    U = 6.36 if s < 0 else 12.61
                    tx = s * U
                    if j < 7 or (s < 0 and j % 3):
                        a.wire(
                            [
                                (tx - 0.22, y + 0.23, h(U) + 0.041),
                                (tx - 0.09, y + 0.084, h(U) + 0.041),
                                (tx + 0.179, y + 0.475, h(U) + 0.048),
                            ],
                            0.022,
                            "ink",
                            False,
                        )
        t(
            "SERVICE   /   " + a.key if s < 0 else NAMES[a.family].upper(),
            (8.99 * s, 9.15, 1.158),
            0.89,
            "blue",
            Z,
            True,
        )
        t(
            str(2 * a.num + (1 if s > 0 else 0)),
            (12.34 * s, -9.6, 0.968),
            0.62,
            "ash",
            Z,
        )
    a.wire(
        [
            (0.0, 10.46, 1.44),
            (0.2, -10.2, 1.431),
            (0.2, -10.74, 0.61),
            (0.35, -12.41, 0.036),
        ],
        0.075,
        "clay",
    )
    # Clip pen laid against the book.
    a.at("Fountain pen", (5.64, -35.7, 0.61), (0, 0, radians(-11.0 - a.num % 6)))
    for y, h, r, m in (
        (-0.2, 8.88, 0.576, face),
        (4.975, 1.42, 0.53, "brass"),
        (6.42, 1.49, 0.615, face),
        (3.9, 0.15, 0.59, "brass"),
        (-5.42, 1.56, 0.491, "black"),
        (-6.6, 0.795, 0.395, "brass"),
    ):
        c((0, y, 0), r, h, m, X, 0.071)
    c((0, -7.37, 0), 0.356, 0.76, "chrome", X, 0.046, end=0.064)
    b((0, 4.72, 0.632), (0.34, 4.84, 0.22), "brass", 0.1)
    b((0, 7, 0.495), (0.334, 0.366, 0.403), "brass", 0.084)


def bench_trim(a):
    # Service tag, aluminium edge extrusion and two rubber corner buffers.
    b, t = a.box, a.text
    a.at("Side counter trim")
    b((1.0, -62.03, -1.96), (81.22, 0.132, 1.86), "ash", 0.063)
    b((1.0, -62.17, -1.92), (81.1, 0.244, 0.242), "ally", 0.111)
    for x in (-37.6, 39.46):
        b((x, -62.19, -1.83), (2.875, 0.469, 2.51), "rubber", 0.211)
    b((-17.0, -62.224, -1.83), (26.0, 0.422, 2.987), "black", 0.132)
    t(
        "P R E P     /     " + NAMES[a.family].upper(),
        (-17.0, -62.461, -1.8),
        1.284,
        "ivory",
        X,
        True,
    )
    for x in (-28.36, -5.71):
        a.screw((x, -62.51, -1.82), 0.257, X)
    # Break up the flat strip beside the closed wall cabinet with a support and blanking panel.
    b((-31.31, 74.61, 83.28), (17.72, 4.33, 52.09), "coal", 0.167)
    b((-31.31, 72.61, 83.28), (16.81, 1.61, 51.42), "teal", 0.194)
    for h in (60.19, 106.3):
        for x in (-37.61, -25.06):
            a.screw((x, 71.799, h), 0.448, X)
