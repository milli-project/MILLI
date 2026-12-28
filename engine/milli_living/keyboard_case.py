"""Nominal MIMKB-83 ISO sections in millimetres, relative to the board centre.

The measurements are from the four case drawings in keycap_assets/sources.md.
No imported mesh, keyboard pose, selected cap or evaluation state is needed.
"""
from math import cos, pi, sin

# Through-slots measured in the 3.9 mm section. The ISO return slots run across
# the keyboard. The other pairs sit under the space bar and backspace.
SLOTS = (
    (-71.28, -53.94, 3.30, 14.0), (28.78, -53.97, 3.30, 14.0),
    (102.52, 22.21, 3.20, 14.0), (126.42, 22.21, 3.20, 14.0),
    (121.16, 6.20, 14.0, 3.30), (121.16, -17.90, 14.0, 3.30),
)


def _corner(x, y, quadrant):
    angles = [(quadrant + i / 8) * pi / 2 for i in range(9)]
    return [(x + 5 * cos(t), y + 5 * sin(t)) for t in angles]


def sections(half_width, half_depth, rear_start):
    """Counterclockwise outlines for two shells, two plates and rear shoulders."""
    w, d = half_width, half_depth
    front_left = _corner(-w + 5, -d + 5, 2)
    front_right = _corner(w - 5, -d + 5, 3)
    back_left = _corner(-w + 5, d - 5, 1)
    back_right = _corner(w - 5, d - 5, 0)
    bottom = (
        front_left + [(4.93, -d), (4.93, d)] + back_left,
        [(5.05, -d)] + front_right + back_right + [(5.05, d)],
    )

    top = d - 9.0
    shoulder = [(-78.32, top), (-80.82, top + 0.67), (-87.93, d - 1.46),
                (-90.17, d - 0.17), (-91.46, d)]
    # The interlocking edges step between rows rather than cutting the sockets.
    left = [(4.91, -d), (4.91, -24.89), (-4.62, -24.89), (-4.62, -5.87),
            (-9.39, -5.87), (-9.39, 13.23), (0.11, 13.23), (0.11, top)]
    right = [(0.22, top), (0.22, 13.21), (-9.31, 13.21), (-9.31, -5.84),
             (-4.55, -5.84), (-4.55, -24.87), (4.96, -24.87), (4.96, -d)]
    upper_right = _corner(w - 5, top - 5, 0)
    plate = (
        front_left + left + shoulder + back_left,
        front_right + upper_right + right,
    )

    # The installed rear guard in the benchmark is continuous across the board.
    # Fill the recessed strip in the dark resin of the housing, retaining that
    # contact envelope. Keep the exposed FDM plate and backing faces separate.
    rear = (
        [(-w, rear_start), (0.11, rear_start), left[-1]] + shoulder + back_left,
        [(0.22, rear_start), (w, rear_start)] + upper_right + [right[0]],
        [(x, y + 0.08) for x, y in reversed(upper_right)] + back_right
        + [(-91.0, d), (-90.0, d - 0.13), (-87.8, d - 1.42),
           (-80.72, top + 0.76), (-78.32, top + 0.08)],
    )
    return bottom, plate, rear


def iso_return(upper, lower):
    """Single ISO return cap over the two existing collision lobes."""
    x, y, _ = upper["pos"]
    a, b, _ = upper["size"]
    u, v, _ = lower["pos"]
    c, d, _ = lower["size"]
    # The straight right edge follows the narrower of the two envelopes.
    right = min(x + a, u + c)
    verts, faces = [], []
    for height, inset, radius in (
        (0, 0.12, 1.0), (0.18, 0, 1.2), (1.18, 0.15, 1.3),
        (3.64, 0.64, 1.5), (6.34, 1.55, 1.6), (7.62, 2.26, 1.5),
        (7.99, 2.54, 1.4), (8.10, 2.97, 1.3),
    ):
        left, stem = x - a + inset, u - c + inset
        top, bottom = y + b - inset, v - d + inset
        step = y - b + inset
        r = radius
        start = len(verts)
        for ox, oy, quadrant, direction in (
            (right - inset - r, top - r, 0, 1),
            (left + r, top - r, 1, 1),
            (left + r, step + r, 2, 1),
            (stem - 0.50, step - 0.50, 1, -1),
            (stem + r, bottom + r, 2, 1),
            (right - inset - r, bottom + r, 3, 1),
        ):
            # Limit the concave fillet to the gap between the two contact lobes.
            corner = r if direction == 1 else 0.50
            for i in range(9):
                theta = (quadrant + direction * i / 8) * pi / 2
                verts.append((ox + corner * cos(theta), oy + corner * sin(theta), height))
        count = len(verts) - start
        if not start:
            faces.append(tuple(reversed(range(count))))
        else:
            for i in range(count):
                a0, a1 = start + i, start + (i + 1) % count
                faces.append((a0 - count, a1 - count, a1, a0))
    faces.append(tuple(range(start, start + count)))
    return verts, faces
