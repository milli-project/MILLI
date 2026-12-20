"""Material coupons, vise and mechanics accessories."""

from math import pi, sin, cos, radians
from .bay import X, Y, Z


def tensile(a):
    b, c, t = a.box, a.shaft, a.text
    a.at("Coupon rack", (-11.7, 47, 0), (0, 0, radians(5.0 + a.num % 4 * 1.5)))
    b((0, 0, 1.74), (35.4, 17.3, 3.48), "blue", 0.38)
    b((0, 0, 3.45), (34.27, 16.19, 0.461), "ally", 0.09)
    for side in (-1, 1):
        for y in (-5.67, 5.67):
            c((side * 15, y, 7.92), 0.612, 8.49, "chrome")
            c((side * 15, y, 12.59), 0.93, 1.07, "coal")
        b((0, side * 5.69, 11.77), (33.87, 2.65, 1.18), "teal", 0.175)
    for j in range(8):
        x = -12.18 + 3.48 * j
        r = 1.312
        for i in range(2):
            if j == (a.num + i) % 8:
                continue
            y = 1.8 - 3.6 * i
            m = ("ally", "brass", "ally", "chrome", "ice", "cedar", "chrome", "ally")[
                (j + 3 * i) % 8
            ]
            h = 22.6 + 4.72 * i
            # Blended shoulders and a reduced middle section.
            lo = 4.04
            depth = 0.41
            P = [(0, r), (0.19, r)]
            for l in range(1, 13):
                q = l / 12
                P.append((0.19 + 0.16 * q, r * (0.72 + 0.28 * cos(pi * q))))
            P = P + [(1 - v, w) for v, w in P[::-1]]
            half = [(x + v, lo + u * h) for u, v in P]
            path = half + [(2 * x - xx, z) for xx, z in half[::-1]]
            N = len(path)
            verts = [
                (xx, yy, z)
                for yy in (y - 0.5 * depth, y + 0.5 * depth)
                for xx, z in path
            ]
            faces = [list(range(N)), list(range(N, 2 * N))[::-1]]
            for l in range(N):
                end = (l + 1) % N
                faces.append([l, l + N, end + N, end])
            a.shape(verts, faces, Z, m, 0.045)
            b((x, y - 0.219, lo + h - 1.94), (2.26, 0.038, 2.08), "ivory", 0.018)
            t(
                chr(65 + i) + str(j + 1).zfill(2),
                (x, y - 0.249, lo + h - 1.93),
                0.781,
                "ink",
                X,
                True,
            )
            for z in (lo + 0.41 * h, lo + 0.59 * h):
                b((x, y - 0.219, z), (1.1, 0.04, 0.05), "red", 0.015)
    # The slotted comb is made of individual cheek plates, not a solid lid.
    for i in range(3):
        b((0, (-3.46, 0, 3.46)[i], 11.8), (31.91, 2.65, 1.14), "teal", 0.136)
    for j in range(9):
        x = -13.92 + 3.48 * j
        b((x, 0, 11.84), (0.492, 11.44, 1.31), "black", 0.05)
    for y in (-1.8, 1.8):
        b((0, y, 3.79), (28.87, 1.54, 0.52), "rubber", 0.05)
    b((0, -8.71, 1.7), (30, 0.17, 2.49), "ally", 0.079)
    t(
        "FLAT     /     TENSILE       •       SET   " + a.key,
        (0, -8.83, 1.69),
        1.28,
        "ink",
        X,
        True,
    )
    for x in (-14.0, 14.0):
        a.screw((x, -8.87, 1.69), 0.232, X)
    a.at("Jaw repair vise", (20.31, 39.85, 0), (0, 0, radians(17.5)))
    c((0, 0, 1.5), 9.73, 3.02, "coal", e=0.32)
    c((0, 0, 3.44), 9.46, 1.22, "blue", e=0.18)
    c((0, 0, 4.23), 8.89, 0.83, "ally", e=0.128)
    for i in range(8):
        u = i * 0.25 * pi
        a.screw((7.5 * cos(u), 7.5 * sin(u), 4.68), 0.64)
    b((0, 0.56, 6.92), (12.31, 18.87, 4.61), "blue", 0.72)
    b((0, 0.11, 9.43), (10.73, 19.24, 0.74), "ally", 0.117)
    b((0, 0, 9.81), (6.47, 20.25, 0.43), "black", 0.04)
    for side in (-1, 1):
        y = side * 5.51
        b((0, y, 12.28), (15.21, 5.82, 5.91), "blue", 0.59)
        b((0, y - side * 2.14, 15.37), (16.14, 2.06, 3.83), "ally", 0.23)
        for i in range(26):
            x = -7.5 + i * 0.6
            b(
                (x, y - side * 3.15, 15.33),
                (0.26, 0.23, 3.52),
                "ash",
                0.026,
                (0, 0.088, 0),
            )
        for x in (-5.0, 5.0):
            a.screw((x, y - side * 2.09, 17.345), 0.51)
    for y, r, h, m in [
        (-9.68, 2.02, 2.21, "black"),
        (-10.74, 1.511, 2.34, "chrome"),
        (-12.6, 1.71, 3.89, "ally"),
    ]:
        c((0, y, 7.51), r, h, m, X, 0.153)
    a.between((-6.1, -12.5, 1.29), (5.24, -12.5, 12.87), 0.54, "chrome")
    for x, z in ((-6.1, 1.29), (5.24, 12.87)):
        c((x, -12.53, z), 1.04, 1.73, "black", Y, 0.43)


def dynamics(a):
    a.at("Spring storage rack", (-9, 44, 0), (0, 0, radians(4.0 + a.num % 5 * 1.38)))
    b, c, t = a.box, a.shaft, a.text
    b((0, 0, 1.49), (41.43, 17.12, 2.98), "teal", 0.387)
    b((0, 0, 2.96), (40.7, 16.68, 0.26), "black", 0.092)
    for x in (-17.89, 17.89):
        c((x, 0, 4.25), 2.24, 2.42, "ally", e=0.173)
        c((x, 0, 21.11), 0.899, 34.2, "chrome")
        c((x, 0, 37.9), 1.61, 3.07, "coal", e=0.162)
        c((x, -2.16, 37.9), 0.56, 2.79, "ally", X)
        c((x, -3.77, 37.9), 1.03, 0.86, "teal", X, 0.14)
        a.screw((x, -4.21, 37.9), 0.399, X)
    c((0, 0, 37.9), 0.81, 41.12, "ally", Y)
    for j in range(5):
        x = -13.21 + 6.6 * j
        a.tire((x, 0, 37.9), 1.12, 0.218, "coal", Y)
        a.between((x, 0, 37.03), (x, 0, 35.62), 0.24, "chrome")
        z = 23.42 - j * 2.65
        a.tire((x, 0, 35.34), 0.76, 0.134, "chrome", X)
        a.spring(
            (x, 0, 34.67),
            (x, 0, z + 1.96),
            0.86 + 0.16 * j,
            18 + 3 * j,
            0.132 + j * 0.014,
            ("brass", "chrome", "black", "chrome", "brass")[j],
        )
        a.tire((x, 0, z + 1.23), 0.756, 0.138, "ally", X)
        a.between((x, 0, z + 0.55), (x, 0, z - 0.91), 0.127, "ally")
        b(
            (x, 0, z - 2.17),
            (3.7, 0.19, 2.76),
            ("ivory", "ochre", "glove", "veil", "ivory")[j],
            0.081,
        )
        t("K / " + str(j + 1), (x, -0.119, z - 2.19), 0.901, "ink", X, True)
        b((x, -5.36, 3.17), (4.77, 2.51, 0.188), "light", 0.061)
        t("K  " + str(j + 1), (x, -5.36, 3.284), 0.94, "ink", Z, True)
    b((0, -8.6, 1.52), (23.48, 0.188, 1.91), "ally", 0.074)
    t("EXTENSION      /      K  01 – 05", (0, -8.728, 1.53), 1.04, "ink", X, True)
    a.at("Stacked test masses", (22.71, 42.0, 0), (0, 0, radians(-5.35)))
    b((0, 0, 2.14), (16.13, 24.15, 4.29), "umber", 0.392)
    b((0, 0, 4.37), (15.63, 23.68, 0.34), "felt", 0.14)
    for s in (-1, 1):
        for j in range(3):
            x = s * 3.64
            y = -7.62 + 7.62 * j
            n = (5 if s == 1 else 3) + j
            c((x, y, 4.8), 3.27, 0.62, "black", e=0.078)
            c((x, y, 5.11 + n * 0.652), 0.427, 2.07 + n * 1.31, "ally")
            a.tire((x, y, 7.3 + n * 1.312), 1.13, 0.207, "chrome", X)
            for i in range(n):
                z = 5.71 + 1.29 * i
                c((x, y, z), 3.11, 1.237, "brass" if s > 0 else "ally", e=0.087)
                b((x, y - 1.71, z + 0.614), (0.62, 2.71, 0.042), "coal", 0.021)
                a.tire((x, y, z + 0.21), 3.09, 0.041, "black")
