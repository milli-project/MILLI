"""MIMKB case and row-3 DSA caps. Geometry comes from the visible switch plate.

Each actual half of the split loose socket remains in its own physical frame.
The rendering packet need not include the evaluator's choice of vacant key.
"""

import os

from artkit import disc, extrude, frame, mesh, paint, perforate, rounded, slab, typeface

LEGENDS = (
    "Esc F1 F2 F3 F4 F5 F6 F7 F8 F9 F10 F11 F12 Prt Del",
    "` 1 2 3 4 5 6 7 8 9 0 - = Back Home",
    "Tab Q W E R T Y U I O P [ ] PgUp",
    "Caps A S D F G H J K L ; ' # PgDn",
    "Shift \\ Z X C V B N M , . / Shift ↑ End",
    "Ctrl Win Alt _ Alt Fn Ctrl ← ↓ →",
)
INK = "dsa carbon"
CREAM = "dsa pearl"
SLATE = "dsa teal"
GOLD = "dsa yolk"
DECK = "keyboard plate"
CORAL = "case filament"
GRAPHITE = "cap graphite"


def shell(root, color, p, extra=0.0, legend="", hollow=False):
    # Successive rounded profiles share a vertex count. A dished face and
    # fine rolled edge catch the window reflection even on a blank cap.
    rings = [
        (18.05, 0.02, 1.06),
        (18.21, 0.07, 1.18),
        (18.24, 0.22, 1.24),
        (17.94, 1.18, 1.35),
        (16.96, 3.64, 1.58),
        (15.15, 6.34, 1.66),
        (13.72, 7.62, 1.58),
        (13.28, 7.95, 1.47),
        (12.8, 8.08, 1.39),
        (12.24, 8.1, 1.34),
        (11.69, 8.06, 1.31),
        (10.1, 7.88, 1.24),
        (8.28, 7.73, 1.15),
        (6.21, 7.65, 1.1),
        (4.9, 7.63, 1.04),
    ]
    faces, verts = [], []
    n = 32

    def ring(d, h, r):
        verts.extend((x, y, h) for x, y in rounded(0.0, 0.0, d + extra, d, r, 7))

    def join(i, j):
        for k in range(n):
            t = (k + 1) % n
            faces.append((i + k, i + t, j + t, j + k))

    for d, h, r in rings:
        if verts:
            join(len(verts) - n, len(verts))
        ring(d, h, r)
    faces.append(tuple(range(len(verts) - n, len(verts))))
    if hollow:
        first = len(verts)
        for d, h, r in (
            (9.36, 6.63, 0.61),
            (11.28, 6.55, 0.62),
            (12.41, 6.13, 0.72),
            (14.04, 3.4, 0.73),
            (15.24, 0.21, 0.85),
            (15.42, 0.02, 0.91),
        ):
            if len(verts) > first:
                join(len(verts) - n, len(verts))
            ring(d, h, r)
        faces.append(tuple(reversed(range(first, first + n))))
        join(len(verts) - n, 0)
    else:
        faces.append(tuple(reversed(range(n))))
    cap = mesh(root, color, verts, faces, p, smooth=55.0)
    if legend and legend != "_":
        x, y, z = p
        size = 4.62 if len(legend) == 1 else (3.44 if len(legend) < 3 else 2.96)
        ink = INK if color in (CREAM, GOLD) else CREAM
        if color in (GRAPHITE, CORAL):
            # Conform the print to the DSA dish. A flat marking is clipped at
            # the sides of the glyph as soon as it enters the raised rim.
            mark = typeface(root, legend, "cap print" if color == GRAPHITE else INK,
                            (x, y, z + 8.2), size, weight=0.06)
            wrap = mark.modifiers.new("Dished surface", "SHRINKWRAP")
            wrap.wrap_method = "PROJECT"
            wrap.target = cap
            wrap.use_project_z = True
            wrap.use_negative_direction = True
            wrap.use_positive_direction = False
            wrap.offset = 0.000012
        else:
            typeface(root, legend, ink, (x, y, z + 7.656), size, weight=0.046)
        if legend in ("F", "J"):
            slab(root, color, (x, y - 4.17, z + 7.818), (3.38, 0.61, 0.32), 0.27, 0.11)


def filament(name, colour):
    # Keep the projected FDM texture attached to the local build plane.
    # A 0.2 mm layer and shallow relief are appearance assumptions.
    from math import tau

    mat = paint(name, colour, 0.41, grain=0.012, scale=0.29, coat=0.10)
    nodes, link = mat.node_tree.nodes, mat.node_tree.links.new
    bs = nodes.get("Principled BSDF")
    split = nodes.new("ShaderNodeSeparateXYZ")
    link(nodes.new("ShaderNodeTexCoord").outputs["Object"], split.inputs["Vector"])
    phase = nodes.new("ShaderNodeMath")
    phase.operation = "MULTIPLY"
    phase.inputs[1].default_value = tau / 0.0002
    link(split.outputs["Z"], phase.inputs[0])
    ribs = nodes.new("ShaderNodeMath")
    ribs.operation = "SINE"
    link(phase.outputs[0], ribs.inputs[0])
    relief = nodes.new("ShaderNodeBump")
    relief.inputs["Strength"].default_value = 0.27
    relief.inputs["Distance"].default_value = 0.000014
    link(ribs.outputs[0], relief.inputs["Height"])
    link(bs.inputs["Normal"].links[0].from_socket, relief.inputs["Normal"])
    link(relief.outputs[0], bs.inputs["Normal"])


def split_case(base, items):
    from keyboard_case import SLOTS, iso_return, sections

    parts = {item["label"]: item for item in items}
    w, d, h = parts["keyboard/case"]["size"]
    rear = parts["keyboard/rear"]
    bottom, plates, shoulders = sections(w, d, rear["pos"][1] - rear["size"][1])
    # Register every surface to the existing support and switch planes.
    for outline in bottom:
        extrude(base, "keyboard edge", outline, 10, (0, 0, 5), 0.45)
    for side, outline in enumerate(plates):
        holes = [rounded(x, y, a, b, 0.32, 4) for x, y, a, b in SLOTS if (x > 0) == side]
        perforate(base, CORAL, (0, 0, h + 5), outline, holes, 2 * h - 10, 0.17)
    for i, outline in enumerate(shoulders):
        z0 = 10 if i == 2 else 2 * h
        z1 = rear["pos"][2] + rear["size"][2]
        extrude(base, "keyboard edge" if i == 2 else CORAL, outline, z1 - z0,
                (0, 0, (z1 + z0) / 2), 0.46)
    # The ISO return is one key, even though its contact proxy has two lobes.
    upper, lower = parts["keyboard/return0"], parts["keyboard/return1"]
    x, y, z = lower["pos"]
    seat = z - lower["size"][2]
    verts, faces = iso_return(upper, lower)
    mesh(base, GOLD, verts, faces, (0, 0, seat), smooth=55)
    typeface(base, "Enter", INK, (x, y, seat + 8.12), 3.52, weight=0.07)
    typeface(base, "MIMKB-83", GOLD, (-123, 61.4, z1 + 0.01), 8.7, weight=0.13)
    for y in (55.95, 66.85):
        slab(base, GOLD, (-123, y, z1 + 0.09), (56, 1.4, 0.18), 0.6, 0.05)


def build(items):
    reference = os.environ.get("MILLI_VISUAL_PROFILE") == "reference"
    finishes = reference or os.environ.get("MILLI_VISUAL_PROFILE") == "reference-r1"
    for k, t, r in [
        (CREAM, "ebe7d8", 0.47),
        (SLATE, "37525e", 0.46),
        (GOLD, "e39a39", 0.44),
        (DECK, "25363c", 0.51),
        (INK, "162a30", 0.46),
        ("keyboard edge", "17252b", 0.49),
        ("switch housing", "28292a", 0.42),
        ("switch stem", "bc3b37", 0.34),
    ]:
        paint(k, t, r, grain=0.016, scale=0.127, coat=0.047)
    paint("plate accent", "cba570", 0.29, 0.86)
    base = frame("keyboard")
    if any(item["label"].startswith("keyboard/pad/") for item in items):
        paint("keyboard foot", "28272a", 0.71, grain=0.024, scale=0.17)
    if finishes:
        # Public MIMKB build uses a coral plate, dark alphas and yellow accents.
        # Preserve the MX cross and loose key of the benchmark.
        filament(CORAL, "e35443")
        filament("keyboard edge", "212838")
        paint(GRAPHITE, "262735", 0.37, grain=0.014, scale=0.16, coat=0.08)
        paint("cap print", "b9b9b3", 0.43)
        if reference:
            split_case(base, items)
    for item in items:
        name = item["label"]
        if reference and name in ("keyboard/case", "keyboard/rear", "keyboard/return0", "keyboard/return1"):
            continue
        x, y, z = item["pos"]
        a, b, c = item["size"]
        parent = frame(item["frame"])
        if name == "keyboard/case":
            slab(base, "keyboard edge", (x, y, 4.88), (2 * a, 2 * b, 9.76), 4.66, 1.23)
            slab(base, SLATE, (x, y, 11.91), (2 * a, 2 * b, 4.18), 4.71, 0.57)
            slab(base, DECK, (x, -6.0, 14.02), (311.0, 116.2, 0.31), 1.91, 0.086)
        elif name == "keyboard/rear":
            slab(base, SLATE, (x, y, z - 0.5), (2 * a, 2 * b, 2 * c + 1), 3.6, 1.02)
            slab(base, "plate accent", (135.0, 61.36, 20.0), (32.0, 7.88, 0.21), 1.15, 0.083)
            typeface(base, "MIMKB   83", INK, (135.0, 61.36, 20.12), 3.54, weight=0.033)
        elif name.startswith("keyboard/pad/"):
            # Cylinders in the standalone support study carry radius and half-height.
            disc(parent, "keyboard foot", (x, y, z), a, 2 * b, 0.15, n=48)
        elif name.startswith("keyboard/return"):
            shell(base, SLATE, (x, y, z - c), 2 * a - 14.24, "Enter" if name.endswith("1") else "")
        elif name.startswith("keyboard/rim"):
            slab(base, "switch housing", (x, y, z), (2 * a, 2 * b, 2 * c), 0.23, 0.083)
        elif name.startswith("keyboard/") and name.endswith("/0"):
            _, row, col, _ = name.split("/")
            row, col = int(row), int(col)
            legend = LEGENDS[row].split()[col]
            wide = 2 * a - 18.24
            color = SLATE if row == 0 or col == 0 or wide > 0.05 or col == 14 or row == 5 else CREAM
            if row == 5 and col == 3:
                color = CREAM
            if finishes:
                dark = (color == CREAM) or (row == 0 and (1 <= col <= 4 or 9 <= col <= 12))
                color = GRAPHITE if dark else CORAL
            if row == 0 and col == 0:
                color = GOLD
            slab(parent, "switch housing", (x, y, 16.78), (13.98, 13.98, 5.565), 1.0, 0.43)
            shell(parent, color, (x, y, z - c), wide, legend)
        elif name == "switch/stop":
            slab(parent, "switch stem", (x, y, z), (2 * a, 2 * b, 2 * c), 0.1, 0.049)
        elif name == "switch/horizontal":
            # One outline avoids coincident, black top faces at the bar crossing.
            u, v = 0.675, 0.575
            cross = [
                (u, v),
                (u, a),
                (-u, a),
                (-u, v),
                (-a, v),
                (-a, -v),
                (-u, -v),
                (-u, -a),
                (u, -a),
                (u, -v),
                (a, -v),
                (a, v),
            ]
            extrude(parent, "switch stem", cross, 2 * c, (x, y, z), 0.037)
        elif name.startswith("keycap/cheek") or name == "keycap/socket":
            slab(parent, GOLD, (x, y, z), (2 * a, 2 * b, 2 * c), 0.052, 0.028)
    shell(frame("keycap"), GOLD, (0.0, 0.0, 0.0), hollow=True)
