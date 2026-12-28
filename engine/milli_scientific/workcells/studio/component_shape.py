"""Closed CAD-like side profiles for the registered instrument primitives.

Input and output are in mm. Box and cylinder support planes stay fixed, and
every tool path is inset from the original envelope. Fillets replace the prior
Blender edge modifier so the finished seams are never bevelled a second time.
"""

import itertools
from math import cos, pi, sin

# Half-width, depth of the cosmetic recess (mm). These are manufacturing
# estimates. They do not imply a new tolerance, clearance or contact offset.
TOOLS = {
    "turn": (0.145, 0.024),  # circumferential lathe relief
    "edge": (0.21, 0.031),  # machined reveal on a plate
    "joint": (0.26, 0.048),  # moulded case parting line
    "rib": (0.39, 0.067),  # recessed grip channels
}


def profile(half, radius, kind, locations):
    """Increasing axial stations, inward offsets and material on preceding span."""
    width, depth = TOOLS[kind]
    if (
        not locations
        or sorted(set(locations)) != list(locations)
        or max(map(abs, locations)) >= 1.0
    ):
        raise ValueError("Unordered surface cuts or cut outside part")
    cuts = [half * v for v in locations]
    clearance = min(half - radius - abs(v) for v in cuts)
    width = min(
        width, 0.7 * clearance, *(0.36 * (b - a) for a, b in itertools.pairwise(cuts))
    )
    if width <= 0:
        raise ValueError("Cut enters edge radius")
    depth = min(depth, 0.38 * width)
    rows = []
    for j in range(5):
        t = j * pi / 8
        rows.append((-half + radius * (1 - cos(t)), radius * (1 - sin(t)), 0))
    # Use two sloping lands and a central valley, never an intersecting solid.
    flat = {"turn": 0.26, "edge": 0.44, "joint": 0.63, "rib": 0.39}[kind]
    for z in cuts:
        rows.extend(
            [
                (z - width, 0.0, 0),
                (z - width * flat, depth, 0),
                (z + width * flat, depth, 1),
                (z + width, 0.0, 0),
            ]
        )
    rows.extend([(-z, d, 0) for z, d, _ in reversed(rows[:5])])
    return rows


def perimeter(typ, size, radius, inset):
    if typ == 5:
        r = size[0] - inset
        for i in range(96):
            a = i * pi / 48
            yield r * cos(a), r * sin(a)
    elif typ == 6:
        # Rounded rectangle. Keep the last section finite at the flat end.
        x, y = size[0] - inset, size[1] - inset
        r = max(0.03 * radius, radius - inset)
        for j, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
            for k in range(7):
                a = (j + k / 6) * pi / 2
                yield sx * (x - r) + r * cos(a), sy * (y - r) + r * sin(a)
    else:
        raise ValueError("Expected a cylinder or box")


def machine(typ, size, radius, part):
    """Return one closed mesh, including the original end planes."""
    dims = size[:2] if typ == 5 else size
    if min(dims) <= 0:
        raise ValueError("Degenerate component")
    half = dims[-1]
    shoulder = half * (1 - max(map(abs, part.locations)))
    radius = min(max(0.02, radius), 0.45 * min(dims), 0.78 * shoulder)
    verts, faces, indices = [], [], []
    for level, (z, inward, finish) in enumerate(
        profile(half, radius, part.operation, part.locations)
    ):
        start = len(verts)
        verts.extend((x, y, z) for x, y in perimeter(typ, size, radius, inward))
        n = len(verts) - start
        if level == 0:
            faces.append(tuple(reversed(range(n))))
            indices.append(0)
        else:
            for j in range(n):
                a, b = start + j, start + (j + 1) % n
                faces.append((a - n, b - n, b, a))
                indices.append(finish)
    faces.append(tuple(range(start, start + n)))
    indices.append(0)
    return verts, faces, indices
