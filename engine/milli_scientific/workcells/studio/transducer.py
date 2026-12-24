"""TAL220 in the Hubbard–Pearce balance.

80 x 12.7 x 12.7 and the M4/M5 hole pattern are dimensioned. The double bore, film,
potted joint and wire ends follow the outline/photo, not manufacturing dimensions.
The stock rigid beam envelope and compliant degrees of freedom remain in MuJoCo.
"""

from .atelier import (
    Euler,
    Y,
    al,
    black,
    box,
    coal,
    cut,
    cyl,
    group,
    label,
    mat,
    now,
    pi,
    ring,
    txt,
    void,
    wire,
    zero,
)
from .equipment import steel2, arminset


def beam():
    center = (-2.8, 35.25, 1.965)
    start = now()
    slab = box((0, 0, 0), (1.27, 8.0, 1.27), al, 0)
    slab.name = "TAL220 • parallel beam"
    for dy in (-0.31, 0.31):
        cut(slab, cyl((0, dy, 0), 0.487, 1.72, void, Y, edge=0.0, n=80))
    # Drill both ends. Screw threads are represented by fine annular witnesses.
    for side in (1.0, -1.0):
        radius = 0.202 if side > 0 else 0.25
        for y in (2.0 * side, 3.5 * side):
            cut(slab, cyl((0, y, 0), radius, 1.56, void, zero, edge=0.0, n=64))
            # The supplied balance shows heads below the boss and a shank down to
            # the top of the beam. Continue the fasteners through their own bores.
            if side < 0:
                cyl((0, y, -0.510), 0.242, 1.916, steel2, edge=0.008)
            else:
                cyl((0, y, 0.176), 0.195, 0.931, steel2, edge=0.006)
            for j in range(13):
                ring((0, y, -0.596 + j * 0.095), radius - 0.002, 0.006, steel2, zero, 36)
    edge = slab.modifiers.new("Drawn stock edges", "BEVEL")
    edge.width = 0.008
    edge.segments = 2
    edge.harden_normals = True
    edge.angle_limit = 0.59
    slab.modifiers.new("Split edge normals", "WEIGHTED_NORMAL")
    porcelain = mat("Gauge overlay", "E9ECEB", 0.12, 0.5, 52)
    for d in (-1, 1):
        box((0, 0, d * 0.637), (1.24, 2.014, 0.009), porcelain, 0.005)
        box((0, 0.044, d * 0.645), (1.151, 1.54, 0.0048), al, 0.002)
    for side in (-1.0, 1.0):
        box((0.636 * side, -1.949, 0), (0.014, 1.874, 1.275), porcelain, 0.026)
        box((0.636 * side, 2.917, 0), (0.009, 1.531, 0.635), label, 0.032)
        # Printed on both broad flanks. No capacity/accuracy certification.
        rot = Euler((pi / 2, 0, pi / 2 * side))
        txt("TAL220", (0.642 * side, 2.918, 0.079), 0.284, coal, rot, True)
        txt("MILLI   •   S26", (0.642 * side, 2.918, -0.146), 0.151, black, rot)
        for z in (-0.531, 0.531):
            box((0.632 * side, 1.56, z), (0.009, 1.108, 0.015), steel2, 0)
    for j, colour in enumerate(("1A2627", "E0DBCF", "227A52", "B03927")):
        m = mat("Bridge lead " + colour, colour, 0, 0.45, 32)
        z = (j - 1.5) * 0.095
        wire(
            [
                (0.67, -2.32, z),
                (0.688, -2.788, z),
                (0.721, -3.474, z),
                (0.768, -3.972, z - 0.035),
                (0.561, -4.256, z - 0.074),
                (-0.477, -4.49, z - 0.322),
                (-0.927, -4.49, z - 0.372),
            ],
            0.0384,
            m,
        )
    box((0.66, -2.313, 0), (0.14, 1.06, 0.813), porcelain, 0.061)
    wire(
        [(-0.866, -4.49, -0.384), (-1.35, -4.484, -0.379), (-1.706, -4.117, -0.466)],
        0.194,
        arminset,
    )
    return group(start, center)
