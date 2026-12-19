"""The rear service wall. None of these objects are in the motion or scoring volume."""

import random
from math import sin, cos, radians, pi
from .atelier import (
    b,
    s,
    now,
    group,
    txt,
    box,
    wire,
    ring,
    cyl,
    rect,
    radial,
    bolt,
    knurl,
    area,
    paper,
    ivory,
    porc,
    tape,
    pet,
    al,
    steel,
    inkblue,
    black,
    char,
    coal,
    amber,
    void,
    mat,
    felt,
    rubber,
    lilac,
    leather,
    vellum,
    tab,
    label,
    buff,
    X,
    Y,
    zero,
    rgb,
)
from .architecture import rail, shadow, fjord, pine
from .cards import FAMILIES, CARDS, lab
from .surfaces import jet, oxide, steelblue, hard, ivor, bronze, slide, acryl, sea, indigo
from .equipment import brass, bluegreen
from .finishing import relief


def archive_folder(x, y, z, width, h, lean, title, serial, ink, c, rng):
    # A separate bowed back, book block, rear cover and binding rail. The index is a paper slip.
    start = now()
    dep = 14.45
    box((0, dep * 0.5, 0.5 * h), (width - 0.29, dep - 0.26, h - 0.31), vellum, 0.109)
    for u in (-1, 1):
        box((u * (width - 0.09) * 0.5, dep * 0.5, h * 0.5), (0.1, dep, h), c, 0.047)
        for k in range(3):
            box(
                (u * (width - 0.24) * 0.5, dep - 0.21, h - 0.84 - 0.39 * k),
                (0.037, 0.69, 0.088),
                porc,
                0.042,
            )
    verts = []
    faces = []
    for j in range(13):
        r = j / 12.0
        v = -0.164 - 0.143 * sin(r * pi)
        xj = (r - 0.5) * (width - 0.076)
        verts.extend([(xj, v, 0), (xj, v, h), (xj, v + 0.204, h), (xj, v + 0.204, 0)])
        if j:
            for k in range(4):
                r0 = 4 * j - 4
                faces.append((r0 + k, r0 + k + 4, r0 + (k + 1) % 4 + 4, r0 + (k + 1) % 4))
    from .atelier import arraymesh

    faces.extend([(3, 2, 1, 0), (48, 49, 50, 51)])
    plate = arraymesh("Bookcloth • curved back", verts, faces, [0] * len(faces), [c])
    for f in plate.data.polygons:
        f.use_smooth = True
    for j in range(15):
        xp = rng.uniform(-0.37, 0.37) * width
        yp = rng.uniform(0.57, dep - 2.5)
        box((xp, yp, h - 0.147), (0.016, rng.uniform(0.7, 3.5), 0.027), buff, 0.005)
    if int(serial) % 3 == 2:
        px = width * 0.23
        for j, dt in enumerate((0.0, 0.66)):
            box(
                (px, 0.94 + dt, h - 0.12),
                (0.074, 1.86, 1.92),
                tab if j == 0 else paper,
                0.036,
                (0.13, -0.066, 0),
            )
    for sx in (-1, 1):
        box((sx * (width * 0.5 - 0.207), -0.198, h / 2), (0.077, 0.055, h - 0.14), shadow, 0.024)
    for j in (-1, 1):
        cyl((0, -0.317, h * 0.34 + 0.494 * j), 0.103, 0.063, rail, X, 0.023, 20)
    # Rolled metal lip with a shadowed interior, lined with darker board.
    radial("Nickel eyelet", 0, -0.405, 3.28, 0.681, 0.936, 0.31, hard, n=44, bevel=0.048)
    cyl((0, -0.319, 3.28), 0.716, 0.062, void, X, 0.012, 48)
    ring((0, -0.416, 3.28), 0.801, 0.078, al, X, 44)
    front = -0.371
    offset = rng.uniform(-0.026, 0.026)
    rect("Label pocket", 0, h * 0.702, width - 0.678, 10.93, 0.145, front, 0.09, al)
    box((offset, front - 0.018, h * 0.702), (width - 0.79, 0.044, 10.74), paper, 0.021)
    box((0, front - 0.061, h * 0.702 + 4.664), (width - 0.76, 0.033, 1.166), ink, 0.013)
    txt(serial, (0, front - 0.099, h * 0.702 + 4.617), 0.67, paper, X, True)
    txt(title, (0, front - 0.069, h * 0.702 + 0.18), 0.828, char, (pi / 2, pi / 2, 0), True)
    txt("2026 / " + serial, (0, front - 0.078, h * 0.702 - 4.13), 0.467, inkblue, X)
    if serial in ("02", "04", "06"):
        box((0.22, -0.357, 7.27), (width * 0.72, 0.073, 1.71), tape, 0.036, (0.014, 0.062, 0))
        o = txt(
            {"02": "CHECK", "04": "REV. 3", "06": "ARCHIVE"}[serial],
            (0.28, -0.403, 7.29),
            0.437,
            inkblue,
            (pi / 2, 0.062, 0),
            True,
        )
        from .atelier import italic

        o.data.font = italic
        o.data.shear = 0.11
    for a in (-3.39, 3.83):
        box((0, front - 0.077, h * 0.702 + a), (width - 1.1, 0.016, 0.063), rail, 0.005)
    box((-0.047, front - 0.089, h * 0.702 - 0.03), (width - 0.828, 0.017, 10.59), pet, 0.008)
    for i in range(7):
        box(
            (rng.uniform(-0.41, 0.41) * width, -0.312, rng.choice([0.146, h - 0.13])),
            (rng.uniform(0.067, 0.317), 0.023, 0.052),
            buff,
            0.013,
        )
    t = group(start, (x, y, z + abs(sin(lean)) * width * 0.5), (0, lean, 0))
    t.name = "Working copy • " + title


def folded_pack(x, y, z, w, d, h, c, name, code):
    box((x, y + d * 0.5, z + 0.5 * h), (w, d, h), c, 0.084)
    box((x, y - 0.009, z + h * 0.78), (w + 0.012, 0.042, h * 0.23), rail, 0.023)
    box((x, y - 0.066, z + h * 0.76), (0.88 * w, 0.027, h * 0.18), pine, 0.012)
    txt(code, (x, y - 0.092, z + h * 0.76), min(h * 0.184, w * 0.081), paper, X, True)
    txt(name, (x, y - 0.061, z + h * 0.388), min(h * 0.151, w / (len(name) * 0.792)), char, X, True)
    for u in (-1, 1):
        box(
            (x + u * (0.5 * w - 0.093), y - 0.02, z + 0.5 * h),
            (0.097, 0.037, h - 0.18),
            buff,
            0.014,
        )
    box((x, y + 0.48 * d, z + h + 0.013), (0.94 * w, 0.083, 0.029), buff, 0.014)
    box((x, y + 0.47 * d, z + h + 0.027), (w * 0.215, d * 0.98, 0.074), tape, 0.025)
    for i in range(12):
        box(
            (x + w * (0.222 + i * 0.016), y - 0.041, z + h * 0.137),
            (0.05 + i % 3 * 0.025, 0.024, 0.114 * h),
            jet,
            0.006,
        )


def service_library(key):
    i = lab(key)
    a = int(key[1:])
    rng = random.Random(519 + a)
    subjects = [
        ("MOUNTS", "FILTERS", "OPTICS", "SPECTRA", "LASERS", "POLARISERS"),
        ("OBJECTIVES", "STAGES", "MICROSCOPY", "BRIGHTFIELD", "CALIBRATION", "RETICLES"),
        ("GAUGES", "BLOCKS", "SURFACES", "STYLUS", "TRANSFER", "UNCERTAINTY"),
        ("PROBES", "FIXTURES", "COAXIAL", "SENSING", "REFERENCE", "CIRCUITS"),
        ("SAMPLES", "FIXTURES", "STRAIN", "TENSION", "SPRINGS", "SCANS"),
        ("BALANCES", "LEVELLING", "MOTION", "INERTIA", "ALIGNMENT", "MASS"),
    ][i]
    cloth = [
        mat("Book cloth · " + str(j), c, 0, 0.61, 21)
        for j, c in enumerate(("1F4144", "B6B9B0", "203A44", "8A3F2F", "34574D", "2D3845"))
    ]
    # One wall bay above alternating sides of the worktop.
    bay = cupboard(key)
    cx = -120.0 + bay * 41.22
    # Recessed field behind the lips.
    # The lip projects from the closed cabinet. A task light is concealed under its front edge.
    z = 54.07
    box((cx, 78.31, z), (40.99, 17.84, 1.34), pine, 0.172)
    for side in (-1, 1):
        box((cx + 19.91 * side, 78.31, 73.07), (1.06, 17.86, 38.5), pine, 0.142)
        for j in range(6):
            cyl((cx + 19.374 * side, 72.1, 59.71 + 4 * j), 0.165, 0.039, shadow, Y, 0.018, 20)
    box((cx, 78.01, 92.43), (41.02, 18.11, 1.47), pine, 0.154)
    box((cx, 78.32, 82.91), (39.25, 17.91, 1.16), pine, 0.125)
    box((cx, 86.94, 72.31), (39.0, 0.27, 38.77), shadow, 0.081)
    x = cx - 18.66
    order = [0, 0, 1, 2, 4, 5]
    for j, w in enumerate((4.21, 4.13, 3.83, 5.37, 4.47, 4.76)):
        x += w * 0.5
        y = 71.19 + rng.uniform(-0.62, 0.47)
        h = 24.2 + rng.uniform(-1.23, 1.15)
        archive_folder(
            x,
            y,
            z + 0.68,
            w,
            h,
            rng.uniform(-0.008, 0.008) if j < 5 else 0.114,
            subjects[j],
            "0" + str(j + 1),
            pine if j != 3 else leather,
            cloth[order[(j + a) % len(order)]],
            rng,
        )
        x += w * 0.5 + rng.uniform(0.21, 0.479)
    for j in range(2):
        folded_pack(
            cx + 15.34,
            71.69,
            54.77 + j * 4.98,
            6.5,
            13.0,
            4.9,
            vellum,
            "M6 SET" if i == 0 else "PARTS",
            "04 · " + str(j + 2),
        )
    for j, n in enumerate((subjects[0], subjects[2], subjects[3])):
        folded_pack(
            cx + 12.86 * (j - 1),
            71.33 + rng.uniform(-0.61, 0.59),
            83.53,
            12.1,
            13.0,
            6.99,
            buff if j == 1 else paper,
            n,
            "REF  0" + str(j + 2),
        )
    area((cx, 68.4, 84.43), (cx, 77, 67), (35, 2.1), 1184, "FFE5C6")
    # The service counter identifies its discipline without a floating graphic.
    tagx = 9.6 if i in (0, 1, 4) else -46.8
    if key == "S12":
        tagx = -49
    rect("Enamel laboratory sign", tagx, 37.5, 33.22, 7.1, 0.44, 97.52, 0.5, rail, 0.053)
    rect("Set enamel", tagx, 37.5, 32.78, 6.7, 0.33, 97.458, 0.153, fjord, 0.038)
    box((tagx - 12.96, 97.343, 37.5), (6.32, 0.09, 6.57), pine, 0.08)
    txt(f"{i + 1:02d}", (tagx - 12.94, 97.267, 37.49), 3.43, paper, X, True)
    txt(FAMILIES[i], (tagx + 3.17, 97.371, 38.26), 2.23, paper, X, True)
    txt("SCIENTIFIC    •    INSTRUMENT BAY", (tagx + 3.16, 97.37, 36.31), 0.739, ivory, X)
    for x in (-15.71, 15.71):
        for z in (-2.77, 2.77):
            bolt((tagx + x, 97.31, 37.49 + z), 0.167, X)


def cupboard(key):
    a = int(key[1:])
    return 3 if (a % 3 == 0 or a in (4, 7, 11, 19, 21, 27, 29)) else 2


def set_finish(m, colour):
    m.node_tree.nodes.get("Principled BSDF").inputs["Base Color"].default_value = rgb(colour)


def tint(key):
    # Controlled daylight for the viewing bays. All six retain the green instrument wall.
    i = lab(key)
    group = (
        ("194440", "35615B", "F4EFE6"),
        ("27524E", "547974", "FFF8F1"),
        ("204646", "475F5F", "E8EFF0"),
        ("193D43", "305B60", "EBF2F3"),
        ("203F3D", "49605A", "E3E3DA"),
        ("234E45", "42695B", "FFF6E8"),
    )[i]
    set_finish(pine, group[0])
    set_finish(fjord, group[1])
    from .architecture import wall

    set_finish(wall, group[2])
    rng = random.Random(int(key[1:]) * 53)
    s.view_settings.exposure += (-0.065, 0.013, -0.09, -0.16, -0.102, -0.07)[i] + rng.uniform(
        -0.045, 0.045
    )
    # Tall soft reflection in polished cylindrical heads; warm reflected ceiling light.
    area((36.0, 68.0, 38.0), (0, 43, 11), (5.46, 43), 5210, "FFE7BD")
    area((-48.0, -2.0, 48.0), (0, 36, 17), (36.0, 42.0), 8126, "CBE8FF")
    for m in [pine, fjord, wall]:
        relief(m, 9.0, 0.0027, 0.032, (1.6, 0.57, 0.77))
