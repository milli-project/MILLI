"""Apparatus at the preparation bench. No kinematic or metrological role."""

from math import pi, cos, sin, radians
from mathutils import Vector
from .bay import X, Y


def collimation(a):
    a.at("Setup rail", (0, 40, 0), (0, 0, radians(-6 + a.num * 1.4)))
    b, c, t = a.box, a.shaft, a.text
    for side in (-1, 1):
        for d in (-1, 1):
            c((side * 29, d * 4.5, 0.36), 1.61, 0.72, "rubber", e=0.086)
    b((0, 0, 1.42), (67, 14.2, 1.48), "black", 0.19)
    for y in (-6.0, 6.0):
        b((0, y, 2.31), (65.0, 1.0, 0.31), "ally", 0.028)
    b((0, -7.143, 1.4), (63.45, 0.08, 1.25), "ally", 0.032)
    for j in range(121):
        x = -30 + j * 0.5
        u = 0.64 if j % 10 == 0 else (0.4 if j % 2 == 0 else 0.23)
        b((x, -7.191, 1.97 - u / 2), (0.039, 0.014, u), "black", 0.005)
        if j % 10 == 0:
            t(str(j * 5), (x, -7.21, 1.067), 0.56, "black", X, True)
    b((0, 0, 2.93), (66.1, 6.9, 1.64), "ally", 0.07)
    for y in (-2.46, 2.46):
        b((0, y, 3.92), (66.06, 1.42, 0.463), "plate", 0.051)
    for i, (x, h) in enumerate(
        ((-26, 14.9), (-11 + a.num * 0.6, 12.71), (7 + a.num * 0.7, 11.58), (24, 10.63))
    ):
        b((x, 0, 4.86), (6.6, 9.1, 1.6), "coal", 0.21)
        b((x, -4.64, 4.86), (6.07, 0.24, 1.33), "teal" if i < 3 else "ochre", 0.04)
        t(
            str(i + 1).zfill(2) + "   /   M6",
            (x, -4.773, 4.85),
            0.704,
            "ivory" if i < 3 else "ink",
            X,
            True,
        )
        c((x, 0, 6.24), 2.4, 1.22, "black")
        c((x, 0, 8.92), 1.81, 4.42, "black")
        c((x, 0, 11.09), 1.806, 0.21, "chrome")
        c((x, 0, (10.72 + h) / 2), 1.24, h - 10.29, "chrome")
        c((x, -2.05, 9.82), 0.47, 1.05, "chrome", X)
        c((x, -2.82, 9.82), 0.904, 1.04, "black", X)
        a.tire((x, -3.11, 9.82), 0.864, 0.082, "brass", X)
    z = 18.22
    # Aluminium tube around a stopped achromat
    for x, r, h, m in [
        (-26, 3.46, 12, "black"),
        (-31.96, 3.55, 0.668, "ally"),
        (-24, 3.55, 0.48, "brass"),
        (-19.74, 3.05, 0.71, "black"),
        (-19.35, 2.87, 0.09, "lake"),
    ]:
        c((x, 0, z), r, h, m, Y, 0.07)
    for i, x in enumerate((-11 + a.num * 0.6, 7 + a.num * 0.7)):
        ring = (5.38, 6.72)[i]
        a.tire((x, 0, z), ring, 1.12, "black", Y)
        a.tire((x + 0.59, 0, z), ring - 0.506, 0.421, "ally" if i == 0 else "coal", Y)
        a.tire((x - 0.347, 0, z), ring + 0.99, 0.16, "ally", Y)
        c((x, 0, z), ring - 0.69, 0.46, "ice" if i == 0 else "lake", Y, e=0.11, n=84)
        a.between(
            (x, -0.59 * ring, z + 0.855 * ring),
            (x, -0.59 * (ring + 2.94), z + 0.855 * (ring + 2.94)),
            0.34,
            "ally",
        )
    x = 24
    b((x, 0, z), (1.803, 13.45, 15.76), "black", 0.506)
    for side in (-1, 1):
        u = x + 0.936 * side
        b((u, 0, z), (0.08, 12.7, 15.02), "ivory", 0.031)
        for R in (1.19, 2.45, 3.31, 4.61, 5.03):
            a.tire((u + 0.053 * side, 0, z), R, 0.043, "blue", Y)
        b((u + 0.053 * side, 0, z), (0.022, 0.064, 11.8), "red", 0.007)
        b((u + 0.053 * side, 0, z), (0.022, 11.24, 0.064), "red", 0.007)
    # Red and blue former covers on paper wrappers
    a.at("Lens tube case", (-9, 59.4, 0.0), (0, 0, radians(-1.8)))
    b((0, 0, 3.58), (39, 10.1, 7.15), "blue", 0.24)
    b((0, 0, 7.09), (39.26, 10.43, 0.74), "coal", 0.21)
    b((0, -5.07, 3.44), (22, 0.075, 3.8), "cork", 0.045)
    t("TUBE LENSES   /   02", (0, -5.13, 3.49), 1.51, "ink", X, True)
    for x in (-15.0, 15.0):
        b((x, -5.38, 6.22), (2.54, 0.53, 2.44), "ally", 0.108)
        b((x, -5.71, 6.27), (1.76, 0.39, 0.63), "chrome", 0.08)


def microscope(a):
    # A bench microscope as a visually identifiable preparation station.
    a.at(
        "Binocular inspection stand",
        (3, 44, 0),
        (0, 0, radians(23.0 + (a.num % 4) * 4)),
    )
    b, c, t = a.box, a.shaft, a.text
    for i in (-1, 1):
        for j in (-1, 1):
            c((i * 8, j * 11, 0.29), 1.44, 0.58, "rubber", e=0.13)
    b((0, 0, 2.37), (21.7, 30.6, 3.61), "light", 0.87)
    b((0, 0, 4.25), (21.28, 29.7, 0.35), "ash", 0.14)
    b((0, 0, 4.79), (20.87, 29.19, 0.91), "light", 0.44)
    b((-6.42, -15.33, 2.37), (5.16, 0.12, 1.65), "blue", 0.04)
    t("M I L L I", (-6.41, -15.41, 2.37), 0.776, "ivory", X, True)
    c((6.03, -15.41, 2.37), 1.11, 0.46, "black", X)
    c((6.03, -15.66, 2.37), 0.81, 0.21, "ebony", X)
    b((6.03, -15.83, 2.82), (0.095, 0.128, 0.57), "mask", 0.012)
    for j, (r, h, m) in enumerate(
        (
            (4.36, 1.88, "light"),
            (3.64, 1.01, "black"),
            (3.11, 0.67, "ally"),
            (2.85, 0.53, "mask"),
        )
    ):
        c((0, -4, 5.24 + sum([1.88, 1.01, 0.67][:j]) + h * 0.5), r, h, m, e=0.08)
    b((0, 9.04, 18.84), (8.6, 8.87, 29.18), "light", 1.64, (radians(-6), 0, 0))
    b((0, 4.29, 18.3), (7.9, 2.35, 20.4), "ally", 0.21)
    b((0, 3.14, 13.96), (9.1, 3.26, 7.66), "coal", 0.28)
    for s in (-1, 1):
        for x, r, d, m in (
            (5.2, 3.19, 2.41, "light"),
            (6.83, 2.71, 1.26, "black"),
            (7.58, 2.72, 0.25, "ally"),
            (8.45, 1.52, 1.7, "coal"),
            (9.41, 1.14, 0.26, "ally"),
        ):
            c((x * s, 6.64, 9.4), r, d, m, Y, e=0.084)
        for i in range(39):
            u = i * 2 * pi / 39
            c(
                (6.92 * s, 6.64 + 2.71 * sin(u), 9.4 + 2.71 * cos(u)),
                0.061,
                0.77,
                "ash",
                Y,
                0,
                8,
            )
    c((0, -4, 12.49), 3.09, 2.56, "coal")
    c((0, -4, 13.84), 3.37, 0.35, "ally")
    b((0, -3.64, 15.11), (18.96, 13.41, 1.98), "black", 0.19)
    b((0, -3.64, 16.36), (18.12, 12.36, 0.513), "coal", 0.063)
    c((0, -4, 16.61), 2.04, 0.086, "ice")
    for y in (-5.81, -2.19):
        b((-2.3, y, 16.82), (11.77, 0.22, 0.35), "chrome")
    b((-0.33, -4, 16.73), (7.53, 2.55, 0.14), "ice", 0.047)
    c((7.11, -8.21, 13.67), 1.08, 3.6, "ally")
    c((7.11, -8.21, 11.12), 1.32, 2.03, "coal")
    c((7.11, -8.21, 9.53), 0.94, 1.35, "black")
    b((0, 3.69, 31.35), (9.5, 19.17, 7.13), "light", 1.32)
    b((0, -5.22, 31.13), (7.75, 2.66, 5.98), "light", 0.63)
    t("B X    4 0", (0, -6.586, 31.54), 1.23, "blue", X, True)
    for h, r, d, m in (
        (28.17, 4.4, 2.51, "ally"),
        (26.84, 4.77, 1.08, "coal"),
        (26.21, 4.8, 0.42, "black"),
        (25.44, 4.22, 1.41, "ally"),
    ):
        c((0, -2.28, h), r, d, m)
    for j in range(4):
        u = 2 * pi * j / 4
        D = Vector((sin(u), -cos(u), 0))
        start = Vector((0, -2.28, 25.31)) + D * 2.46
        direction = Vector((0, 0, -1)) + D * 0.15 - Vector((0, -0.15, 0))
        direction.normalize()
        length = (6.0, 4.62, 4.27, 5.43)[j]
        for v, w, r, m in [
            (0, 0.24, 1.48, "black"),
            (0.24, 0.67, 1.26, "chrome"),
            (0.67, 0.78, 1.27, ("blue", "red", "ochre", "sage")[j]),
            (0.78, 0.91, 1.22, "ally"),
            (0.91, 1, 0.73, "black"),
        ]:
            a.between(
                start + direction * (length * v), start + direction * (length * w), r, m
            )
    c((0, -1.8, 35.04), 5.93, 1.46, "coal")
    c((0, -1.8, 36.22), 5.52, 2.97, "light", e=0.45)
    b((0, -2.53, 37.73), (12.4, 10.43, 6.42), "light", 1.36)
    for d in (-1, 1):
        p = Vector((d * 3.47, -5.77, 38.71))
        v = Vector((d * 0.021, -0.768, 0.64))
        for q, r, m, h in [
            (0, 2.91, "light", 3.55),
            (3.55, 2.27, "ally", 1.72),
            (5.27, 2.05, "black", 3.93),
            (9.2, 2.21, "rubber", 1.41),
            (10.61, 1.57, "lake", 0.064),
        ]:
            a.between(p + q * v, p + (q + h) * v, r, m, 0.115)
    a.at("Slide archive", (-23.21, 44.3, 0), (0.0, 0.0, -0.11))
    for i in range(3):
        h = i * 4.6
        b((0, 0, 1.91 + h), (12.2, 19.36, 3.82), "blue" if i == 2 else "teal", 0.21)
        b((0, 0, 4.21 + h), (12.53, 19.62, 0.78), "veil", 0.14)
        b((0, -9.71, 2.15 + h), (9.92, 0.136, 2.31), "ivory", 0.045)
        t(
            "SLIDES    /    " + str(i * 20 + 1).zfill(2) + "–" + str(i * 20 + 20),
            (0.0, -9.801, 2.15 + h),
            0.808,
            "black",
            X,
            True,
        )
