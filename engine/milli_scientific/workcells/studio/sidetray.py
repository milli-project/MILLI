"""Parts tray, labels, tweezers, reserves and the operator's blotter."""

from math import radians
from .bay import X, Z


def prepare(a):
    mat = ("black", "glove", "felt", "teal", "black", "felt")[a.family]
    a.at("Preparation mat", (7, 3, 0), (0, 0, radians(-2 + a.num % 5)))
    b, c, t = a.box, a.shaft, a.text
    b((0, 0, 0.158), (51.0, 34.5, 0.317), mat, 0.149)
    for x in (-23.67, 23.67):
        for y in (-15.81, 15.81):
            c((x, y, 0.342), 0.577, 0.076, "ally", e=0.031)
    ink = "blue" if a.family == 1 else "ivory"
    for i in range(45):
        b(
            (-22 + i, -15.27, 0.327),
            (0.032, 1.01 if i % 5 == 0 else 0.546, 0.012),
            ink,
            0.003,
        )
        if i % 5 == 0:
            t(str(i * 10), (-22 + i, -16.27, 0.342), 0.673, ink, Z)
    b((-3.21, 3.47, 0.894), (33.62, 19.82, 1.15), "ally", 0.235)
    b((-3.21, 3.47, 1.46), (32.97, 19.18, 0.23), "coal", 0.085)
    for s in (-1, 1):
        b((-3.21, 3.47 + s * 9.63, 1.785), (33.56, 0.525, 0.88), "ally", 0.101)
        b((-3.21 + s * 16.59, 3.47, 1.785), (0.412, 19.05, 0.85), "ally", 0.089)
    for i in range(4):
        x = -14.72 + 7.71 * i
        b((x, -2.9, 1.63), (6.02, 2.06, 0.11), "ivory", 0.05)
        tag = ("LENS", "PLAN", "PIN", "BNC", "TEST", "MASS")[a.family]
        t(tag + "  " + str(i + 1), (x, -2.9, 1.709), 0.902, "ink", Z, True)
        for j in (0, 1):
            y = 1.79 + j * 6.53
            if i == a.num % 4 and j == 1:
                c((x, y, 1.601), 2.96, 0.065, "ebony", e=0.031)
                continue
            if a.family == 0:
                c((x, y, 1.841), 2.93, 0.57, "black")
                a.tire((x, y, 2.14), 2.731, 0.176, "ally")
                c(
                    (x, y, 2.19),
                    2.591,
                    0.183,
                    ("ice", "lake", "ochre", "sage")[(i + j) % 4],
                    e=0.08,
                )
                c(
                    (x, y, 2.24),
                    2.41,
                    0.133,
                    ("ice", "lake", "ochre", "sage")[(i + j) % 4],
                    e=0.053,
                )
            elif a.family == 1:
                c((x, y, 1.91), 1.98, 0.676, "rubber")
                c((x, y, 3.77), 1.34, 3.47, "chrome")
                c((x, y, 4.55), 1.36, 0.353, ("red", "ochre", "blue", "sage")[i])
                c((x, y, 5.75), 1.24, 0.67, "black")
                c((x, y, 6.27), 0.87, 0.5, "ally")
                c((x, y, 6.526), 0.67, 0.087, "lake")
                t(
                    ("4", "10", "40", "100")[i] + "×",
                    (x, y - 1.36, 3.531),
                    0.49,
                    "black",
                )
            elif a.family == 2:
                for sid in (-1, 1):
                    r = 0.621 + i * 0.091 + 0.1 * j
                    c((x + sid * 1.55, y, 1.575 + r), r, 4.76, "ally", X, 0.046)
                    c(
                        (x + sid * 1.55, y - 2.42, 1.575 + r),
                        r * 0.97,
                        0.16,
                        "chrome",
                        X,
                        0.057,
                    )
            elif a.family == 3:
                c((x, y, 2.11), 2.21, 1.08, "black", Z, 0.154, 6)
                c((x, y, 3.26), 1.52, 1.39, "ally")
                a.tire((x, y, 3.94), 1.455, 0.087, "chrome")
                c((x, y, 3.987), 1.301, 0.094, "ebony")
                c((x, y, 3.99), 0.933, 0.102, "ivory")
                c((x, y, 4.215), 0.342, 0.591, "brass")
                for s in (-1, 1):
                    c((x, y + s * 1.48, 3.41), 0.215, 0.64, "chrome", X)
            elif a.family == 4:
                for j_ in range(3):
                    b(
                        (x - 0.01 * j_, y, 1.895 + 0.645 * j_),
                        (4.92, 4.95, 0.64),
                        ("cedar", "brass", "ally", "ash")[i],
                        0.096,
                        (0, 0, 0.035 * j_),
                    )
                a.tire((x, y, 3.511), 1.901, 0.031, "ink")
            else:
                r = 1.48 + i * 0.304
                h = 1.89 + 0.44 * i + 0.21 * j
                c((x, y, 1.581 + h / 2), r, h, "ally" if j else "brass", e=0.078)
                c((x, y, 1.94 + h), r * 0.43, 0.816, "ally" if j else "brass", e=0.23)
                a.tire((x, y, 1.92 + h), r * 0.413, 0.067, "ebony")
    # the two arms of a tweezer converge at the slot in the hinge
    for side in (-1, 1):
        q = side * 0.548
        a.between(
            (18 + q, 4, 0.61), (18 + q * 2, -7, 0.61), 0.174, "chrome", 0.044, 0.394
        )
        a.between((18 + q * 2, -7, 0.61), (18 + q * 1.18, -10, 0.61), 0.104, "chrome")
        a.between((18 + q, 4, 0.61), (18, 6.5, 0.61), 0.154, "ally")
    c((18, 6.3, 0.659), 0.556, 0.679, "ally")
    # labelled shallow storage box
    a.at("Reserve parts box", (21.35, -32.0, 0), (0, 0, radians(6.0 - a.num % 5)))
    b((0, 0, 3.48), (21.72, 28.25, 6.95), "ash", 0.579)
    b((0, 0, 6.68), (22.88, 29.27, 0.57), "black", 0.243)
    b((0, 0, 7.46), (22.51, 28.91, 1.23), "teal" if a.num % 2 else "blue", 0.396)
    for s in (-1, 1):
        b((0, s * 14.52, 6.263), (9.28, 0.64, 2.78), "light", 0.165)
        for x in (-3.96, 3.96):
            a.screw((x, s * 14.83, 6.54), 0.244, X)
    b((0, -0.3, 8.12), (15.55, 10.59, 0.114), "ivory", 0.049)
    b((0, 3.1, 8.196), (14.42, 2.68, 0.054), "teal", 0.022)
    t("M I L L I     /     " + a.key, (0, 3.1, 8.24), 1.238, "ivory", Z, True)
    t(
        (
            "Lens tissue",
            "Slide mailers",
            "Reference pins",
            "Test adapters",
            "Specimens",
            "Set screws",
        )[a.family],
        (0, 0.21, 8.23),
        1.21,
        "ink",
        Z,
        True,
    )
    for i in range(46):
        b(
            (-5.21 + 0.227 * i, -2.71, 8.22),
            (a.rng.choice((0.074, 0.134, 0.165)), 2.161, 0.043),
            "ink",
            0.012,
        )
