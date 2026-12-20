"""Handwritten margin drawings for thirty different instrument principles.
Coordinates in centimetres on the memo, with slight local variation in the pen.
"""

from math import pi, cos, sin, atan2


def sketch(a):
    n = a.num
    red = "clay"
    lead = "pencil"

    def draw(*points, ink=None, width=0.024):
        assert min(y for x, y in points) > -2.71 and max(y for x, y in points) < 1.96, (
            n,
            points,
        )
        assert min(x for x, y in points) > -4.04 and max(x for x, y in points) < 4.04, (
            n,
            points,
        )
        a.stroke(points, width, ink)

    def box(x, y, w, h, ink=None):
        draw((x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y), ink=ink)

    def ring(x, y, r, ry=None, ink=None, t0=0, t1=2 * pi):
        if ry is None:
            ry = r
        draw(
            *[
                (
                    x + r * cos(t0 + (t1 - t0) * j / 33),
                    y + ry * sin(t0 + (t1 - t0) * j / 33),
                )
                for j in range(34)
            ],
            ink=ink,
        )

    def arrow(x, y, u, v, ink=red):
        d = atan2(v - y, u - x)
        draw((x, y), (u, v), ink=ink)
        draw(
            (u - 0.28 * cos(d - 0.56), v - 0.28 * sin(d - 0.56)),
            (u, v),
            (u - 0.28 * cos(d + 0.56), v - 0.28 * sin(d + 0.56)),
            ink=ink,
        )

    def dash(x, y, u, v, count=8):
        for j in range(count):

            def z(t):
                return x + t * (u - x) / count, y + t * (v - y) / count

            draw(z(j), z(j + 0.57), ink=lead, width=0.012)

    def lens(x, y, w=0.27, h=1.66):
        ring(x, y, w, h)
        dash(x, -2.19, x, 1.82, 8)

    def ticks(x, y, count, space, h=0.29):
        for j in range(count):
            xx = x + j * space
            draw((xx, y), (xx, y + (h if j % 5 == 0 else 0.56 * h)), width=0.015)

    if n == 1:
        ring(-0.74, -0.26, 1.92)
        ring(-0.74, -0.26, 0.21)
        for j in range(6):
            t = j * pi / 3
            ring(
                -0.74 + 1.26 * cos(t),
                -0.26 + 1.26 * sin(t),
                0.46,
                ink=red if j == 0 else None,
            )
        arrow(3.04, -0.26, 1.16, -0.26)
        ring(-0.74, -0.26, 2.2, t0=2.45, t1=3.54, ink=lead)
    elif n == 2:
        for i, y in enumerate((0.65, -1.18)):
            ink = red if not i else None
            arrow(-3.44, y, 3.16, y, ink or "ball")
            box(0.46 - i * 1.25, y - 0.73, 0.41, 1.46)
            draw((-2.65, y - 0.72), (2.28, y - 0.72), ink=lead)
            box(3.31, y - 0.37, 0.37, 0.74)
    elif n == 3:
        box(-2.61, -2.13, 5.12, 0.35)
        box(-1.03, -1.78, 2.14, 2.15)
        box(-0.43, 0.37, 0.91, 1.13)
        ring(0.015, 1.5, 0.45, 0.12)
        box(1.11, -0.87, 0.87, 0.29)
        box(1.98, -1.15, 0.39, 0.88)
        arrow(-1.67, 0.42, -1.67, 1.57)
        dash(-2.06, 1.54, 1.17, 1.54)
    elif n == 4:
        draw((-3.41, 1.57), (-3.41, -1.83), (3.53, -1.83))
        draw(
            *[
                (-3.41 + j * 0.136, -1.83 + 3.13 * cos(j * pi / 50) ** 2)
                for j in range(51)
            ]
        )
        dash(-0.01, -1.92, -0.01, 1.62, 6)
        arrow(1.31, -1.1, 0.08, -1.79)
    elif n == 5:
        # Two 45 degree mirror faces produce a displaced, parallel beam.
        draw((-3.54, -1.34), (-0.89, -1.34), (-0.89, 1.02), (3.63, 1.02), ink=red)
        for base in (-1.34, 1.02):
            draw((-1.73, base - 0.84), (-0.05, base + 0.84), width=0.041)
        for x in (0.96, 2.8):
            draw((x, 0.32), (x, 1.66), ink=lead)
            ring(x, 1.02, 0.119, ink=lead)
        arrow(-3.36, -1.34, -2.13, -1.34)
        arrow(-0.89, -0.92, -0.89, 0.35)
        arrow(1.37, 1.02, 2.32, 1.02)
    elif n == 6:
        for sign in (-1, 1):
            draw(
                (-3.41, sign * 1.04),
                (-0.9, sign * 1.04),
                (2.26, 0),
                (3.1, -sign * 0.31),
                ink=red,
            )
        draw((-3.6, 0), (3.7, 0), ink=lead, width=0.013)
        lens(-0.68, 0, 0.34, 1.60)
        draw((2.26, -1.49), (2.26, 1.55))
    elif n == 7:
        ring(-0.02, 1.03, 3.04, 0.61)
        for i, x in enumerate((-1.85, 0, 1.88)):
            h = [1.1, 2.15, 1.64][i]
            box(x - 0.47, 0.62 - h, 0.94, h)
            box(x - 0.31, 0.4 - h, 0.62, 0.22)
            draw((x - 0.47, 0.81 - h), (x + 0.47, 0.81 - h), ink=red)
        draw((-2.88, -2.1), (2.8, -2.1))
    elif n == 8:
        ring(-0.31, -0.25, 2.29, 1.94)
        for x, y, step in [(-2.27, -0.49, 0.184), (-2.17, -0.03, 0.176)]:
            draw((x, y), (x + 20 * step, y))
            ticks(x, y, 21, step)
        dash(-0.43, -1.71, -0.43, 1.3)
        arrow(3.04, 1.21, 1.07, 0.41)
    elif n == 9:
        ring(-0.41, -0.32, 1.73)
        draw((-2.87, -0.32), (2.14, -0.32))
        draw((-0.41, -2.31), (-0.41, 1.51))
        ring(-0.41, -0.32, 0.25)
        ring(-1.01, 0.41, 0.22, ink=red)
        arrow(-0.88, 0.29, -0.38, -0.31)
        ring(-0.41, -0.32, 2.04, ink=lead, t0=-0.48, t1=0.66)
    elif n == 10:
        ring(-0.53, -0.27, 1.92)
        draw(
            *[
                (-0.53 + 1.27 * cos(t * pi / 4), -0.27 + 1.27 * sin(t * pi / 4))
                for t in range(9)
            ]
        )
        for j in range(4):
            u, v = cos(j * pi / 2), sin(j * pi / 2)
            arrow(
                -0.53 + 1.83 * u, -0.27 + 1.83 * v, -0.53 + 1.41 * u, -0.27 + 1.41 * v
            )
        ring(-0.53, -0.27, 0.12, ink=lead)
    elif n == 11:
        ring(-0.42, 0.36, 1.41)
        for i in range(18):
            t = i * pi / 9
            draw(
                *[(-0.42 + q * cos(t), 0.36 + q * sin(t)) for q in (1.23, 1.41)],
                width=0.013,
            )
        arrow(-0.42, 0.36, -0.75, 1.43)
        box(-0.52, -1.63, 0.2, 0.55)
        ring(-0.42, -1.76, 0.13)
        draw((-2.62, -1.91), (2.81, -1.91))
    elif n == 12:
        ring(-1.36, 0.31, 1.93, 2.03, t0=pi, t1=2 * pi)
        box(-3.48, 0.29, 0.63, 0.77)
        box(-2.85, 0.52, 0.64, 0.28)
        box(-1.69, 0.51, 2.14, 0.28)
        box(0.44, 0.23, 2.85, 0.87)
        ticks(0.73, 1.11, 15, 0.158)
        box(-2.21, -0.15, 0.52, 1.62, red)
        arrow(3.51, -0.83, 1.14, -0.83)
    elif n == 13:
        draw((0.37, 0.71), (-2.72, 0.71), (-2.72, -1.76), (0.55, -1.76), (0.55, -0.83))
        ring(0.34, 0.98, 0.75)
        box(0.17, -0.54, 0.36, 0.76)
        box(-1.37, -0.82, 4.32, 0.28, red)
        arrow(1.87, 0.93, 1.87, -0.37)
    elif n == 14:
        box(-3.34, -1.91, 6.31, 0.87)
        box(-3.34, -1.03, 6.31, 0.26, red)
        box(-0.74, -0.69, 1.16, 2.19)
        draw((-0.72, 0.12), (0.39, 0.12))
        for j in range(4):
            ring(-0.17, -1.27, 1.36 - 0.23 * j, 0.29 - 0.052 * j, ink=lead)
        arrow(1.76, 1.3, 1.76, -0.53)
    elif n == 15:
        draw(
            (-3.41, -1.98),
            (-3.41, -0.81),
            (0.12, -0.81),
            (0.12, 0.08),
            (2.61, 0.08),
            (2.61, -1.98),
            (-3.41, -1.98),
        )
        draw((-2.88, 1.59), (-2.88, 0.65), (-2.54, -0.71), (-2.27, 0.65), (-2.27, 1.62))
        draw((1.02, 1.61), (1.06, 0.94), (1.3, 0.17), (1.61, 0.94), (1.65, 1.61))
        dash(0.27, -0.81, 3.51, -0.81)
        arrow(3.08, 0.08, 3.08, -0.78)
    elif n == 16:
        box(-3.17, -1.84, 6.12, 1.23)
        for i in range(5):
            x = -2.14 + i * 1.04
            ring(x, -1.27, 0.214, ink=red if i == 0 else None)
        for x, c in ((-2.14, red), (2.02, lead)):
            sign = -1 if x > 0 else 1
            draw(
                (x + 0.18 * sign, 1.76),
                (x + 0.08 * sign, 0.44),
                (x, -1.2),
                (x + 0.69 * sign, 0.44),
                (x + 0.76 * sign, 1.74),
                ink=c,
            )
    elif n == 17:
        # A lipped wire hook closing over a bridge wire.
        box(-1.48, 0.29, 2.63, 1.33)
        ring(0.08, -0.57, 0.69, ink=red)
        draw(
            (-1.12, 0.27),
            (-1.12, -1.28),
            (-0.77, -1.64),
            (0.69, -1.64),
            (1.05, -1.31),
            (1.05, -0.28),
            (0.8, -0.28),
            (0.8, -1.16),
            (0.61, -1.36),
            (-0.62, -1.36),
            (-0.86, -1.17),
            (-0.86, 0.27),
        )
        arrow(2.33, -1.4, 2.33, 0.14)
        dash(-2.34, 0.32, 2.69, 0.32)
    elif n == 18:
        box(-1.03, -0.69, 2.06, 0.73)
        for j in (-1, 1):
            draw((1.03 * j, -0.31), (3.52 * j, -0.31))
            draw((2.88 * j, -0.31), (2.88 * j, 1.12), (3.62 * j, 1.12), ink=red)
            draw((1.51 * j, -0.31), (1.51 * j, -1.57), (0.52 * j, -1.57))
            for x in (1.51, 2.88):
                ring(j * x, -0.31, 0.09)
        ring(0, -1.57, 0.52)
        draw((-0.19, -1.31), (0.01, -1.8), (0.22, -1.32))
    elif n == 19:
        box(-2.48, 0.83, 1.54, 0.51)
        box(0.94, 0.83, 1.54, 0.51)
        draw((-0.94, 1.08), (0.94, 1.08))
        draw(
            (-2.48, 1.08), (-3, 1.08), (-3, -1.55), (3, -1.55), (3, 1.08), (2.48, 1.08)
        )
        draw((0, 1.08), (0, 0.38))
        ring(0, -0.14, 0.51)
        draw((-0.16, -0.24), (0.22, 0.09))
        draw((0, -0.65), (0.35, -0.95))
        arrow(0.35, -0.95, 0.35, -1.56)
        ticks(-3, -2.16, 31, 0.2, 0.24)
    elif n == 20:
        dash(-3.42, -1.48, 3.61, -1.48)
        paths = [(-3.54, -1.41)]
        for j in range(3):
            x = -3 + j * 2.26
            paths.extend([(x, -1.41), (x, 1.14), (x + 1.17, 1.14), (x + 1.17, -1.41)])
        draw(*paths, (3.27, -1.41), width=0.028)
        dash(-3.35, 1.21, 3.45, 1.21)
    elif n == 21:
        box(-3.36, -0.68, 6.72, 0.28)
        ring(0, 0.05, 0.45)
        arrow(0, 1.72, 0, 0.58)
        for x in (-2.33, 2.33):
            ring(x, -1.02, 0.34)
            draw((x, -1.36), (x - 0.73, -2.08), (x + 0.73, -2.08), (x, -1.36))
    elif n == 22:
        for j in (-1, 1):
            pts = [
                (x, 0.65 * f - 0.21)
                for x, f in ((0, 0.21), (0.96, 0.21), (1.53, 0.67), (2.62, 0.67))
            ]
            draw(*[(u * j, v) for u, v in pts])
            draw(*[(u * j, -v - 0.42) for u, v in pts])
            box(1.91 * j, -0.97, 0.88 * j, 1.51)
            arrow(2.81 * j, -0.22, 3.65 * j, -0.22)
        dash(-1.61, -0.21, 1.61, -0.21)
    elif n == 23:
        box(-3.39, -1.83, 6.63, 1.41)
        for j in range(6):
            ring(-2.81 + 1.03 * j, -1.12, 0.25)
        box(-1.95, -0.25, 0.46, 1.34, red)
        draw((-1.71, 1.1), (-1.71, 1.51), (-3.21, 1.51))
        arrow(-1.18, 0.36, 2.85, 0.36)
    elif n == 24:
        theta = 0.373
        draw((-3.38, -1.83), (3.18, -1.83), (3.18, 0.74), (-3.38, -1.83))
        draw(
            *[
                (
                    u * cos(theta) - v * sin(theta),
                    -0.51 + u * sin(theta) + v * cos(theta),
                )
                for u, v in [
                    (-0.86, 0),
                    (0.92, 0),
                    (0.92, 0.96),
                    (-0.86, 0.96),
                    (-0.86, 0),
                ]
            ]
        )
        arrow(-1.13, 0.12, -2.51, -0.41)
        ring(-3.38, -1.83, 1.41, t1=theta, ink=lead)
    elif n == 25:
        for y in (-2.07, 1.02):
            box(-1.65, y, 3.31, 0.26)
        draw(
            *[
                (
                    0.97 * cos(0.13 * pi * i),
                    0.146 * sin(0.13 * pi * i) - 1.77 + i * 2.76 / 92,
                )
                for i in range(93)
            ],
            width=0.025,
        )
        arrow(0, 1.83, 0, 1.37)
        arrow(2.17, 0.91, 2.17, -1.55, lead)
    elif n == 26:
        ring(-0.26, -0.34, 1.99)
        for x, y in ((0, 0), (1.0, -0.8), (1.0, 0.8), (-1.0, 0.8), (-1.0, -0.8)):
            ring(x - 0.26, y - 0.34, 0.34, ink=red if x == 0 and y == 0 else None)
        arrow(-2.95, 1.21, -1.65, 0.59)
    elif n == 27:
        for i, x in enumerate((1.4, -1.4, -0.1)):
            y = 0.83 - i * 1.11
            box(-2.83, y, 5.62, 0.22)
            box(x, y - 0.16, 0.78, 0.56, red)
            ticks(-2.71, y + 0.23, 21, 0.251, 0.21)
        draw((-2.86, 1.51), (-2.86, -1.91))
    elif n == 28:
        box(-1.04, 1.48, 2.09, 0.22)
        ring(0, 1.47, 2.83, t0=-2.31, t1=-0.83, ink=lead)
        draw((0, 1.45), (-1.65, -0.8))
        ring(-1.65, -0.8, 0.29)
        dash(0, 1.46, 0, -1.31)
        draw((-0.39, -0.84), (-0.39, -1.99), (0.49, -1.99), (0.49, -0.84))
        dash(-0.38, -1.33, 0.49, -1.33, 4)
    elif n == 29:
        box(-3.29, -0.45, 6.58, 0.27)
        ring(0.01, -0.31, 0.42)
        for j in (-1, 1):
            box(j * 1.92, -0.94, j * 0.88, 1.26)
            arrow(0.34 * j, 1.12, 2.38 * j, 1.12)
        ring(0, -0.31, 1.44, t0=pi * 1.02, t1=pi * 1.79, ink=lead)
    elif n == 30:
        ring(-0.53, -0.32, 2.05)
        ring(-0.53, -0.32, 0.83)
        ring(0.23, 0.19, 0.63, ink=red)
        arrow(2.44, 1.38, 0.96, 0.41)
        dash(-2.43, -0.32, 1.31, -0.32)
        dash(-0.53, -2.18, -0.53, 1.41)
    else:
        raise KeyError(a.key)
