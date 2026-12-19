"""Milled sockets in the felt-backed reference trays, including the two vacant seats."""

from .atelier import (
    Y,
    arraymesh,
    black,
    bolt,
    box,
    cos,
    cyl,
    felt,
    group,
    ivory,
    label,
    math,
    now,
    pi,
    radians,
    ring,
    rng,
    sin,
    steel,
    written,
    zero,
)
from .cases import lining, gold, polished, etched, walnut
from .equipment import steel2, arminset, brass


def rectloop(x, y, wx, wy):
    return [(x + wx * i, y + wy * j) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]


def recess(x, y, z, edges, rx, ry, depth, base, round_socket=False, empty=False):
    # A closed cell of the insert. Shared edges abut without a positive overlap.
    left, r, d, u = edges
    if not (left <= x - rx and r >= x + rx and d <= y - ry and u >= y + ry):
        raise ValueError((x, y, edges, rx, ry))
    if not round_socket:
        outer = rectloop(0.5 * (left + r), 0.5 * (d + u), 0.5 * (r - left), 0.5 * (u - d))
        ring1 = rectloop(x, y, rx, ry)
        ring2 = rectloop(x, y, rx - 0.035, ry - 0.035)
    else:
        outer = []
        ring1 = []
        ring2 = []
        # Include the four corners explicitly so the tiled region is watertight.
        angles = sorted(
            [2 * pi * i / 48 for i in range(48)]
            + [math.atan2(Y - y, X - x) % (2 * pi) for X in (left, r) for Y in (u, d)]
        )
        for a in angles:
            p, q = cos(a), sin(a)
            dx = (r - x if p > 0 else x - left) / max(abs(p), 1.0e-9)
            dy = (u - y if q > 0 else y - d) / max(abs(q), 1.0e-9)
            outer.append((x + min(dx, dy) * p, y + min(dx, dy) * q))
            ring1.append((x + rx * p, y + ry * q))
            ring2.append((x + (rx - 0.046) * p, y + (ry - 0.046) * q))
    loops = ((outer, z - base), (outer, z), (ring1, z), (ring2, z - 0.049), (ring2, z - depth))
    v = [(X, Y, Z) for loop, Z in loops for X, Y in loop]
    f = []
    idx = []
    n = len(outer)
    # Outside, top, lip and inside.
    for k, material in enumerate((0, 0, 1, 2)):
        for i in range(n):
            a = i + k * n
            b = (i + 1) % n + k * n
            f.append((a, b, b + n, a + n))
            idx.append(material)
    f.append(tuple(reversed(range(n))))
    idx.append(0)
    f.append(tuple(range(n * 4, n * 5)))
    idx.append(2 if not empty else 0)
    o = arraymesh("Velvet recess", v, f, idx, [lining, felt, arminset])
    if round_socket:
        for i in range(n * 2, n * 4):
            o.data.polygons[i].use_smooth = True
    return o


def seats(key, w, d, h):
    z = h - 0.359
    lo, hi = (-w * 0.5 + 0.732, w * 0.5 - 0.732)
    near, far = (-d * 0.5 + 0.725, d * 0.5 - 0.725)
    if key == "S26":
        pts = [
            (-8.0, 2.19, 200),
            (-3.29, 2.19, 100),
            (1.09, 2.19, 50),
            (5.14, 2.19, 20),
            (8.42, 2.19, 20),
            (-8.23, -2.39, 10),
            (-5.36, -2.39, 5),
            (-3.18, -2.39, 2),
            (-1.17, -2.39, 2),
            (0.919, -2.39, 1),
        ]
        for row in (0, 1):
            line = pts[row * 5 : row * 5 + 5]
            for j, (x, y, m) in enumerate(line):
                r = 1.23 * (m / 100.0) ** (1 / 3)
                hole = max(0.51, r + 0.177)
                left = lo if j == 0 else (x + line[j - 1][0]) / 2
                right = (hi if not row else 1.826) if j == 4 else (x + line[j + 1][0]) / 2
                bounds = (left, right, near if row else -0.11, -0.11 if row else far)
                # Set each mass into a pocket deep enough to accommodate the closed lid.
                top = z + 0.258 - r * 0.89
                recess(
                    x,
                    y,
                    z,
                    bounds,
                    hole,
                    hole,
                    3.81 if m == 100 else (z - top) + 1.061,
                    4.0,
                    True,
                    m == 100,
                )
                ring((x, y, z + 0.008), hole, 0.023, lining, zero)
                written(str(m) + " g", x, y - hole - 0.473, z + 0.0065, 0.383, ivory, 0, True)
                if m == 100:
                    written("OUT", x, y, z - 3.799, 0.487, label, 0, True)
                    continue
                cyl((x, y, top - 0.506), r, 1.110, polished, edge=0.071)
                cyl((x, y, top + 0.06), r * 0.944, 0.118, steel2, edge=0.034)
                cyl((x, y, top + 0.118 + r * 0.182), r * 0.423, r * 0.370, polished, edge=0.03)
                cyl((x, y, top + 0.118 + r * 0.540), r * 0.616, r * 0.37, polished, edge=0.067)
                ring((x, y, top + 0.117 + r * 0.725), r * 0.467, 0.012, steel2, zero)
                written(str(m), x, y, top + 0.126 + r * 0.725, r * 0.39, etched, 0, True)
        recess(6.14, -2.39, z, (1.826, hi, near, -0.11), 4.24, 1.05, 0.23, 4.0)
        for dy in (-1.0, 1.0):
            a = dy * 0.073
            box((6.1, -2.39 + dy * 0.267, z - 0.079), (7.46, 0.125, 0.274), steel, 0.052, (0, 0, a))
            box(
                (9.48, -2.39 + dy * 0.502, z - 0.051),
                (0.925, 0.178, 0.363),
                ivory,
                0.061,
                (0, 0, a),
            )
            for i in range(20):
                box(
                    (3.2 + i * 0.139, -2.39 + dy * (0.267 + (0.139 * i - 2.9) * 0.073), z + 0.063),
                    (0.037, 0.116, 0.016),
                    etched,
                    0.0,
                    (0, 0, a),
                )
        cyl((2.49, -2.39, z - 0.054), 0.17, 0.337, steel)
        written("FORCEPS", 6.18, -3.946, z + 0.012, 0.315, ivory, 0, True)
        box((0, 0, (z - 4.0 + 0.654) * 0.5), (hi - lo, far - near, z - 4.0 - 0.654), lining, 0.083)
        return
    sizes = (
        [
            1.0,
            1.01,
            1.02,
            1.03,
            1.04,
            1.05,
            1.06,
            1.07,
            1.08,
            1.09,
            1.10,
            1.11,
            1.12,
            1.13,
            1.14,
            1.15,
        ],
        [1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0],
        [6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0, 16.0],
    )
    for row, values in enumerate(sizes):
        y = 4.72 - 4.69 * row
        widths = [max(1.18, t / 10 + 0.46) for t in values]
        x = -0.5 * sum(widths)
        for k, (v, w) in enumerate(zip(values, widths)):
            mid = x + w / 2
            bounds = (
                x if k else lo,
                x + w if k + 1 < len(widths) else hi,
                y - 2.345 if row != 2 else near,
                y + 2.345 if row else far,
            )
            th = v / 10.0
            recess(mid, y, z, bounds, th / 2 + 0.133, 1.86, 0.822, 1.31, empty=v == 10.0)
            if v != 10:
                dz = rng.uniform(-0.046, 0.036)
                box(
                    (mid, y, z - 0.348 + dz),
                    (th, 3.51, 0.92),
                    polished,
                    0.016,
                    (0, 0, rng.uniform(-0.009, 0.009)),
                )
                box((mid, y + 0.841, z + 0.114 + dz), (th * 0.9, 1.51, 0.004), steel2, 0.002)
                if th > 0.345:
                    written(f"{v:g}", mid, y - 0.653, z + 0.124 + dz, 0.286, etched, pi / 2)
            else:
                written("10 mm", mid, y, z - 0.812, 0.312, label, pi / 2, True)
            written(f"{v:g}", mid, y - 2.116, z + 0.006, 0.301, ivory, 0, True)
            x += w
    for x in (-11.934, 11.934):
        box((x, 0.2, z + 0.138), (0.326, 13.6, 0.283), walnut, 0.041)
        for y in (-5.83, 5.89):
            bolt((x, y, z + 0.278), 0.122)
    box((0, 0, (z - 1.31 + 0.654) * 0.5), (hi - lo, far - near, z - 1.31 - 0.654), lining, 0.083)


def hinge(x, d, h):
    for side in (-1, 1):
        g = now()
        box((x, side * 0.395, 0.008), (2.55, 0.79, 0.078), gold, 0.047)
        for sign in (-1, 1):
            cyl((x + sign * 0.766, side * 0.484, 0.051), 0.16, 0.067, brass, edge=0.024)
            box(
                (x + sign * 0.766, side * 0.484, 0.087),
                (0.257, 0.032, 0.013),
                black,
                0.004,
                (0, 0, rng.random() * pi),
            )
        group(g, (0, d * 0.5 - 0.251, h), (0.0 if side < 0 else radians(102), 0, 0))
    for i in range(5):
        cyl(
            (x + 0.489 * (i - 2), d * 0.5 - 0.231, h + 0.083),
            0.173,
            0.479,
            gold if i % 2 else brass,
            Y,
        )
