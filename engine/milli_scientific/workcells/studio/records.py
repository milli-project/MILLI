"""Printed job sheets and reference books. Illustrative lab paperwork, distinct from scoring."""

from .atelier import (
    X,
    Y,
    al,
    arraymesh,
    b,
    black,
    blue,
    box,
    buff,
    char,
    coal,
    copper,
    cos,
    cyl,
    felt,
    fine,
    group,
    inkblue,
    ivory,
    knurl,
    label,
    leather,
    lilac,
    now,
    paper,
    pet,
    pi,
    porc,
    radians,
    ring,
    rng,
    rubber,
    s,
    sin,
    steel,
    stroke,
    tab,
    tape,
    txt,
    vellum,
    wire,
    written,
    zero,
)
from .placement import PAPERS, BOOKS, DUST

ink = char
warm = porc
tx = al


def sheet(x, y, z, w, h, d, m, rot=0, warp=0):
    # shallow upward curl near the outer edge of loose sheets
    if not warp:
        return box((x, y, z + d / 2), (w, h, d), m, 0.0032, (0, 0, rot))
    v = []
    f = []
    N = 96 if warp == 0.26 else 24
    for j in range(N + 1):
        t = j / N
        for sy, dz in ((-1, 0), (-1, d), (1, d), (1, 0)):
            xx = (t - 0.5) * w
            yy = sy * h * 0.5
            v.append(
                (
                    x + xx * cos(rot) - yy * sin(rot),
                    y + xx * sin(rot) + yy * cos(rot),
                    z
                    + dz
                    + warp
                    * max(0, 1 - (1 - t) * (18 if warp == 0.26 else 7)) ** 2
                    * (0.78 - 0.22 * sy),
                )
            )
        if j > 0:
            u = j * 4 - 4
            for k in range(4):
                next_index = (k + 1) % 4
                f.append((u + k, u + k + 4, u + next_index + 4, u + next_index))
    f.extend([(0, 1, 2, 3), (N * 4 + 3, N * 4 + 2, N * 4 + 1, N * 4)])
    return arraymesh("Curled page", v, f, [0] * len(f), [m])


def book(x, y, z, W, H, D, angle, m, caption, code, key=None):
    a = now()
    for t in (z + 0.071, z + D - 0.071):
        box((0, 0, t), (W, H, 0.142), m, 0.06)
    # Rounded bookcloth spine, gilt bands and two impressed hinges.
    box((0, -H * 0.5 + 0.064, z + D * 0.5), (W, 0.332, D), m, 0.163)
    for dz in (0.125, D - 0.125):
        box((0, -H * 0.5 - 0.064, z + dz), (W - 0.287, 0.063, 0.032), tx, 0.014)
    for px in (-1, 1):
        box(
            (px * (W * 0.5 - 0.341), -H * 0.5 - 0.098, z + D * 0.5),
            (0.036, 0.017, D - 0.292),
            tx,
            0.012,
        )
    box((0, 0, z + D * 0.5), (W - 0.38, H - 0.35, D - 0.255), paper, 0.049)
    for j in range(30):
        t = z + 0.162 + (D - 0.322) * (j / 29)
        w = W - 0.26 + rng.uniform(-0.051, 0.077)
        sheet(
            rng.uniform(-0.037, 0.038),
            0.014,
            t,
            w,
            H - 0.17 + rng.uniform(-0.10, 0.067),
            0.029,
            rng.choice([paper, ivory, vellum]),
            rng.uniform(-0.004, 0.004),
        )
    for j in [-1, 1]:
        for dx in (0.728, 0.853):
            box(
                (j * (W * 0.5 - dx), -H * 0.5 - 0.102, z + D * 0.5),
                (0.038, 0.012, D - 0.19),
                copper,
                0.005,
            )
    txt(
        caption,
        (-1.473, -H * 0.5 - 0.112, z + D * 0.504),
        0.56 if D > 1.45 else 0.408,
        paper,
        X,
        True,
    )
    box(
        (W * 0.5 - 2.487, -H * 0.5 - 0.116, z + D * 0.5),
        (2.372, 0.023, min(1.05, D * 0.725)),
        vellum,
        0.011,
        (0, -0.039, 0),
    )
    txt(
        code,
        (W * 0.5 - 2.487, -H * 0.5 - 0.132, z + D * 0.5),
        0.395,
        char,
        (pi / 2, -0.039, 0),
        True,
    )
    for i in range(15):
        xp = rng.uniform(-0.45, 0.45) * W
        box(
            (xp, -H * 0.5 - 0.101, z + rng.choice([0.145, D - 0.155])),
            (rng.uniform(0.04, 0.352), 0.015, 0.017),
            tx,
            0.005,
        )
    if D > 1.3:
        for i, le in enumerate([1, 2]):
            sheet(
                W * 0.5,
                2.36 - i * 4.23,
                z + D * (0.67 - i * 0.292),
                1.682,
                1.386,
                0.034,
                tab if i else tape,
            )
            written(
                str(i + 2),
                W * 0.5 + 0.401,
                2.36 - i * 4.23,
                z + D * (0.67 - i * 0.292) + 0.04,
                0.282,
                char,
                -pi / 2,
                True,
            )
    if m == leather:
        # An accordion-fold photocopy left between the pages, poking out of the fore-edge.
        for j in range(3):
            sheet(
                3.914,
                H * 0.5 - 0.431,
                z + 0.801 + j * 0.046,
                8.7 - j * 0.181,
                5.31 - j * 0.206,
                0.041,
                ivory if j else vellum,
                0.063 - j * 0.021,
                0.115 + 0.042 * j,
            )
        written(
            (
                "DARK ZERO    /    19 DEC"
                if not key or key not in CARDS
                else "BENCH " + key + "   /   CAL"
            ),
            4.035,
            H * 0.5 + 1.297,
            z + 0.949,
            0.311,
            felt,
            pi + 0.024,
            True,
        )
        stroke(0.437, H * 0.5 + 0.781, 7.124, H * 0.5 + 0.96, z + 0.946, 0.016, fine)
        wire(
            [
                (0.943, H * 0.5 + 1.666, z + 0.964),
                (1.007, H * 0.5 + 2.318, z + 0.956),
                (1.287, H * 0.5 + 2.415, z + 0.941),
                (1.467, H * 0.5 + 1.21, z + 0.711),
                (1.055, H * 0.5 + 0.85, z + 0.704),
                (0.874, H * 0.5 + 1.578, z + 0.711),
            ],
            0.035,
            steel,
        )
        for pos, zc in [(-5.3, z + 0.91), (-1.676, z + 1.522)]:
            sheet(
                pos,
                H * 0.5 - 0.15,
                zc,
                2.16,
                1.817,
                0.033,
                tab if pos < 0 else tape,
                0.06,
            )
            written(
                "CAL" if pos < 0 else "2026",
                pos,
                H * 0.5 + 0.421,
                zc + 0.035,
                0.322,
                char,
                pi + 0.06,
                True,
            )
    group(a, (x, y, 0), (0, 0, angle))


def worksheet(z):
    # All readings are simulated. The five sample values agree with the display and extrema.
    written(
        "MILLI     /     SCIENTIFIC                                         OPTICS     •     S01",
        -6.47,
        8.87,
        z,
        0.294,
        felt,
        0,
        True,
        True,
    )
    written("BENCH  07", 5.33, 8.87, z, 0.294, char, 0, True)
    stroke(-6.48, 8.53, 6.35, 8.53, z, 0.047, felt)
    written("Filter power check", -6.55, 7.62, z, 1.085, char, 0, True, True)
    written(
        "Power check   /   19 Dec 2026                                  Run  05",
        -6.49,
        6.723,
        z,
        0.396,
        char,
        0,
        False,
        True,
    )
    for j, (field, content) in enumerate(
        [
            ("RECEIVER", "S120C    /    silicon"),
            ("CONSOLE", "PM100D"),
            ("WAVELENGTH", "633 nm"),
            ("FILTER", "56-658    /    slot  05"),
        ]
    ):
        y = 5.62 - j * 0.86
        written(field, -6.48, y, z, 0.303, felt, 0, True, True)
        written(content, -3.78, y, z, 0.42, char, 0, False, True)
        stroke(-6.51, y - 0.344, 0.572, y - 0.344, z, 0.014, fine)
    # A small register diagram of this wheel. Rings, spanner clearance and selected station.
    for i in range(6):
        a = pi / 2 - i * pi / 3
        x = 3.65 + 1.51 * cos(a)
        y = 4.287 + 1.51 * sin(a)
        ring((x, y, z + 0.003), 0.438, 0.02, felt, zero, 48)
        if i == 4:
            cyl((x, y, z + 0.003), 0.405, 0.004, tab, zero, 0.001, 44)
        written(str(i + 1), x, y, z + 0.007, 0.315, char, 0, True)
    ring((3.65, 4.287, z + 0.003), 1.996, 0.011, fine, zero)
    ring((3.65, 4.287, z + 0.003), 0.271, 0.022, char, zero)
    written("OUTPUT POWER     /     mW", -6.51, 1.559, z, 0.351, felt, 0, True, True)
    written("Iris    Ø 6.5 mm", 4.5, 1.56, z, 0.396, inkblue, 0.021, hand=True)
    stroke(-6.51, 1.192, 6.35, 1.192, z, 0.038, char)
    last = None
    values = [0.4818, 0.4823, 0.4831, 0.4829, 0.4826]
    for i in range(6):
        y = 0.644 - i * 0.82
        cells = (
            ["Pass", "Time", "Reading"]
            if not i
            else [str(i), "16 : 23 : " + str(12 + i), "%.4f" % values[i - 1]]
        )
        for idx, (field, x) in enumerate(zip(cells, [-6.24, -5.07, -2.5])):
            written(
                field,
                x,
                y,
                z,
                0.334 if i == 0 else 0.424,
                char if i == 0 else inkblue,
                rng.uniform(-0.025, 0.037) if i else 0,
                i == 0,
                True,
                i != 0,
            )
        stroke(-6.5, y - 0.392, -0.784, y - 0.392, z, 0.013, fine)
    for i in range(5):
        y = 0.004 - i * 0.83
        stroke(0.806, y, 6.28, y, z, 0.013, fine)
        written("%.4f" % (0.4832 - i * 0.0004), 0.11, y, z, 0.234, char)
        x = 0.849 + 1.346 * i
        stroke(x, 0.031, x, -3.35, z, 0.013, fine)
        written(str(i + 1), x, -3.689, z, 0.255, char)
        q = (x, (values[i] - 0.4832) * 2075)
        if last is not None:
            stroke(last[0], last[1], q[0], q[1], z + 0.003, 0.035, inkblue)
        cyl((q[0], q[1], z + 0.008), 0.077, 0.008, inkblue, zero, 0.001, 28)
        last = q
    written("Repeated insertion", 3.55, 0.658, z, 0.306, char, 0, True)
    stroke(-6.51, -4.55, 6.35, -4.55, z, 0.032, char)
    written("ALIGNMENT   /   NOTES", -6.48, -5.11, z, 0.331, felt, 0, True, True)
    for j in range(3):
        stroke(-6.49, -6.419 - j * 0.983, 6.35, -6.419 - j * 0.983, z, 0.014, fine)
    written(
        "Re-seat 05.    Check zero before next set.",
        -6.186,
        -6.095,
        z,
        0.531,
        inkblue,
        0.009,
        False,
        True,
        True,
    )
    written(
        "Keep the detector on axis.",
        -6.188,
        -7.04,
        z,
        0.51,
        inkblue,
        0.014,
        False,
        True,
        True,
    )
    for dx in [0, 0.043]:
        wire(
            [
                (-6.12 + dx, -7.98, z + 0.007),
                (-5.91 + dx, -8.171, z + 0.007),
                (-5.37 + dx, -7.714, z + 0.007),
            ],
            0.016,
            inkblue,
        )
    written(
        "SIMULATED READINGS     /     TRAINING LOG",
        -6.46,
        -9.473,
        z,
        0.291,
        char,
        0,
        True,
        True,
    )
    written("05  /  06", 5.554, -9.473, z, 0.33, char, 0, True)


def clipboard(key):
    x0, y0, deg = PAPERS[key]
    bottom = now()
    start = now()
    box((0, 0, 0.12), (16.32, 22.97, 0.24), felt, 0.16)
    box((0, 0, 0.268), (16.09, 22.7, 0.06), buff, 0.028)
    z = 0.298
    for j in range(17):
        m = rng.choice([vellum, paper, ivory, vellum])
        sheet(
            rng.uniform(-0.21, 0.2),
            rng.uniform(-0.42, 0.23),
            z,
            14.82,
            21,
            0.028,
            m,
            rng.uniform(-0.053, 0.032),
            0.013 + j * 0.006,
        )
        z += 0.028
        if j in (4, 11, 14):
            x = 7.41
            y = {4: -4.83, 11: -1.29, 14: 2.62}[j]
            sheet(x, y, z + 0.013, 2.85, 2.16, 0.033, {4: tab, 11: lilac, 14: label}[j])
            written(
                {4: "03", 11: "04", 14: "05"}[j],
                8.384,
                y,
                z + 0.051,
                0.433,
                char,
                -pi / 2,
                True,
            )
    # A copy of the reference check in a clear pocket, tucked under the working page.
    other = now()
    sheet(0, 0, z, 14.81, 21, 0.018, lilac)
    written(
        key + "   /   BENCH  LOG      •      DEC  2026",
        -6.92,
        9.58,
        z + 0.023,
        0.285,
        char,
        0,
        True,
        True,
    )
    for k in range(22):
        stroke(-7, 8.8 - k * 0.8, 7.11, 8.8 - k * 0.8, z + 0.026, 0.013, fine)
    written("REF   /   07", 6.69, 5.26, z + 0.029, 0.31, char, -pi / 2, True)
    sheet(0, 0, z + 0.03, 15.24, 21.59, 0.017, pet, 0, 0.198)
    group(other, (0.52, 0, 0), (0, 0, -0.083))
    z += 0.06
    sheet(0, 0, z, 14.8, 21, 0.014, ivory, 0, 0.26)
    z += 0.018

    if key == "S01":
        worksheet(z)
    else:
        logsheet(key, z)
    # Spring binder clip with bent wire ears and rolled edges
    box((-0.348, 10.764, z + 0.232), (3.28, 1.339, 0.145), black, 0.065)
    box((-0.348, 10.072, z + 0.077), (3.234, 0.176, 0.157), rubber, 0.063)
    box((-0.348, 11.374, (z + 0.245) / 2), (3.241, 0.178, z + 0.245), coal, 0.041)
    for u in [-1, 1]:
        cyl((-0.348 + u * 1.125, 10.194, z + 0.33), 0.111, 0.882, coal, Y)
    wire(
        [
            (-1.766, 10.19, z + 0.337),
            (-1.176, 10.19, z + 0.337),
            (-0.964, 9.47, z + 0.173),
            (-1.19, 8.333, z + 0.124),
            (-0.349, 8.072, z + 0.101),
            (0.486, 8.333, z + 0.124),
            (0.271, 9.47, z + 0.173),
            (0.479, 10.19, z + 0.337),
            (1.061, 10.19, z + 0.337),
        ],
        0.052,
        steel,
    )

    clamp = group(start, (-0.76, 0.0, 0))
    clamp.scale = (1.213, 1.213, 1.0)
    # The metal grip rings support the pencil beside the board.
    start = now()
    cyl((0, 0.28, 0.418), 0.418, 11.97, blue, X, 0.04, 72)
    for i in range(4):
        cyl((0, 5.859 + i * 0.318, 0.418), 0.411 - 0.09 * i, 0.369, steel, X)
    cyl((0, 6.99, 0.418), 0.074, 0.55, coal, X)
    cyl((0, 7.39, 0.418), 0.032, 0.41, black, X)
    knurl(0, 3.858, 0.418, 0.429, 3.89, al, X, 48)
    for y in (1.884, 2.143, 5.572, 5.84, -4.315, -4.693):
        ring((0, y, 0.418), 0.401, 0.044, al)
    cyl((0, -6.099, 0.418), 0.307, 0.935, al, X, 0.072)
    cyl((0, -6.59, 0.418), 0.242, 0.151, black, X, 0.03)
    box((0.06, -3.897, 0.987), (0.301, 3.446, 0.089), steel, 0.039)
    box((0.06, -5.61, 0.827), (0.284, 0.236, 0.338), al, 0.083)
    cyl((0.061, -2.195, 0.879), 0.127, 0.262, steel, Y)
    written("0.5     •     HB", 0, 0.073, 0.845, 0.251, paper, pi / 2, True)

    group(start, (10.34, -2.1, 0.027), (0, 0, -0.071))
    group(bottom, (x0, y0, 0), (0, 0, radians(deg)))


def shelf(key):
    bx, by, ang = BOOKS[key]
    start = now()
    for x in (7.38, 31.63):
        for y in (26.36, 38.15):
            cyl((x, y, 0.175), 0.849, 0.35, rubber)
            cyl((x, y, 0.598), 0.513, 0.496, steel)
    box((19.5, 32.25, 1.35), (27.87, 15.935, 1.02), warm, 0.187)
    book(
        19.956,
        32,
        1.86,
        23.26,
        14.352,
        2.633,
        -0.037,
        felt,
        (FAMILIES[lab(key)] + "     •     TECHNIQUES")
        if key in CARDS
        else ("OPTICAL   MEASUREMENTS" if key in ("S01", "S05") else "MEASUREMENT   RECORDS"),
        "04",
    )
    book(
        18.742,
        31.51,
        4.493,
        21.347,
        14.285,
        2.072,
        pi + 0.072,
        leather,
        "Calibration   records",
        "2026",
        key=key,
    )
    book(
        19.51,
        32.385,
        6.565,
        19.706,
        13.04,
        1.141,
        -0.097,
        black,
        GUIDES[key][0],
        GUIDES[key][1],
    )
    a = now()
    sheet(0, 0, 7.706, 18.697, 12, 0.031, vellum, 0, 0.031)
    stroke(-8.217, 4.995, 8.37, 4.995, 7.745, 0.079, leather)
    written(
        key + "     •     FIELD NOTES",
        -8.161,
        4.187,
        7.752,
        0.406,
        leather,
        0,
        True,
        True,
    )
    written(GUIDES[key][2], -8.163, 2.997, 7.75, 0.785, char, 0, True, True)
    for i, t in enumerate(GUIDES[key][4]):
        written(t, -8.036, 0.96 - i * 1.006, 7.75, 0.472, char, 0, False, True)
        stroke(-8.14, 0.516 - i * 1.006, -0.163, 0.516 - i * 1.006, 7.75, 0.018, fine)
    if key in CARDS:
        icon(key, 7.756, 4.29, -0.24, 1.473)
        stroke(1.298, -3.156, 7.311, -3.156, 7.758, 0.029, char)
    else:
        for rr in (0.744, 1.73, 2.097):
            ring((4.405, -0.479, 7.757), rr, 0.036, char, zero)
        for j in [-1, 1]:
            stroke(4.409 + j * 2.204, -3.565, 4.409 + j * 2.204, 1.931, 7.753, 0.021, char)
        stroke(2.199, -3.156, 6.61, -3.156, 7.758, 0.029, char)
    written(GUIDES[key][3], 4.406, -3.928, 7.761, 0.371, char)
    # A ring-bound bench guide lying open to a photocopied sensor note.
    for j in range(19):
        x = -8.41 + j * 0.918
        cyl((x, 5.745, 7.752), 0.145, 0.012, coal, zero, 0.008, 28)
        ring((x, 6.318, 7.288), 0.725, 0.053, steel, Y, 32)
    # Side flags between individual leaves, a folded corner strip
    sheet(7.542, 3.31, 7.765, 2.295, 1.424, 0.026, tab, 0.053, 0.124)
    written(GUIDES[key][1], 7.58, 3.357, 7.796, 0.536, ink, 0.104, False, False, True)
    group(a, (19.51, 32.385, 0), (0, 0, -0.097))

    # Lower book rests on the raised shelf. All four feet meet the table.
    T = group(start, (0, 0, 0))
    T.location = (-19.5, -32.25, 0)
    U = b.data.objects.new("Reference stack", None)
    s.collection.objects.link(U)
    T.parent = U
    U.location = (bx, by, 0)
    U.rotation_euler = (0, 0, radians(ang))


def paperwork(key):
    shelf(key)
    clipboard(key)
    if key != "S01":
        return
    for j, (x, y) in enumerate(DUST):
        cyl((x, y, 0.638), 2.205, 1.274, rubber, zero, 0.187, 92)
        knurl(x, y, 1.475, 2.288, 0.529, black, zero, 85)
        cyl((x, y, 1.78), 2.201, 0.164, black, zero, 0.073, 96)
        cyl((x, y, 1.869), 1.817, 0.031, label if j else ivory, zero, 0.013, 84)
        ring((x, y, 1.89), 1.639, 0.024, ink, zero)
        written("Ø 25 mm", x, y + 0.706, 1.901, 0.303, ink, 0, True)
        written("ND 0.3" if j else "ND 1.0", x, y, 1.902, 0.616, ink, 0, True)
        written("SPARE", x, y - 0.762, 1.901, 0.314, ink)


GUIDES = {
    "S01": (
        "Power sensors    /    Reference",
        "Si",
        "Silicon power sensor",
        "Ø 30.5 mm",
        (
            "400 to 1100 nm",
            "Aperture    Ø 9.5 mm",
            "S120C silicon sensor",
            "DB9     /     PM100D",
        ),
    ),
    "S05": (
        "Beam steering    /    Alignment",
        "XY",
        "Kinematic mounts",
        "M3 × 0.5",
        (
            "Two 45° reflections",
            "Front surface mirror",
            "Mirror    30 × 30 mm",
            "M3     /     fine adjust",
        ),
    ),
    "S11": (
        "Dial indicators    /    Service",
        "DI",
        "Dial indicator",
        "Ø 57 mm",
        ("Model    2046A", "Scale   0.01 mm", "Range   0 – 10 mm", "Stem   Ø 8 mm"),
    ),
    "S26": (
        "Mass comparator    /    Checks",
        "M",
        "Eccentricity check",
        "Ø 25 mm",
        (
            "Check mass   100 g",
            "Single point beam",
            "Foot   Ø 25 mm",
            "5 point sequence",
        ),
    ),
}


from .cards import CARDS, FAMILIES, lab, shelf_labels, sheet_for, icon

GUIDES.update({k: shelf_labels(k) for k in CARDS})


def logsheet(key, z):
    spec = (
        {
            "S05": (
                "Mirror alignment",
                "OPEN UC2  /  TWO MIRRORS",
                "Near and far centring",
                (
                    "Pitch   /   A",
                    "Yaw   /   A",
                    "Pitch   /   B",
                    "Yaw   /   B",
                    "Passive seats",
                ),
                ("M3", "M3", "M3", "M3", "6 ×"),
                "3.0 mm",
                "Check the near plane first",
            ),
            "S11": (
                "Zero repeatability",
                "2046A  /  COMPARATOR",
                "Reference displacement",
                ("Standard", "Resolution", "Preload", "Zero", "Repeat"),
                ("10 mm", "0.01 mm", "0.85 mm", "±1.8°", "0.01 mm"),
                "10 mm",
                "Read the revolution counter",
            ),
            "S26": (
                "Eccentric load",
                "TAL220  /  MASS",
                "Load positions",
                ("Centre", "Right front", "Right rear", "Left rear", "Left front"),
                ("0, 0", "+25, −20", "+25, +20", "−25, +20", "−25, −20"),
                "100 g",
                "Return to zero between tests",
            ),
        }[key]
        if key not in CARDS
        else sheet_for(key)
    )
    title, model, topic, items, refs, standard, note = spec

    def labelat(t, x, y, size=0.33, m=char, strong=False, hand=False):
        written(t, x, y, z + 0.002, size, m, 0, strong, True, hand)

    labelat("MILLI   /   SCIENTIFIC       •       " + key, -6.49, 8.92, 0.313, felt, True)
    labelat(
        (FAMILIES[lab(key)] if key in CARDS else "METROLOGY") + "     07",
        3.58,
        8.92,
        0.288,
        felt,
        True,
    )
    stroke(-6.51, 8.52, 6.32, 8.52, z, 0.042, felt)
    labelat(title, -6.56, 7.59, 1.03, char, True)
    labelat("Bench record    /    19 Dec 2026", -6.5, 6.68, 0.428)
    for i, (k, v) in enumerate(
        [
            ("SETUP", model),
            ("REFERENCE", standard),
            ("BAY", key + "   /   BENCH 07"),
            ("OPERATOR", "MILLI LAB"),
        ]
    ):
        y = 5.63 - 0.862 * i
        labelat(k, -6.46, y, 0.291, felt, True)
        labelat(v, -3.97, y, 0.345)
        stroke(-6.5, y - 0.37, 0.72, y - 0.37, z, 0.013, fine)
    if key in CARDS:
        icon(key, z)
    elif key == "S26":
        for i, (u, v) in enumerate([(0, 0), (1, -1), (1, 1), (-1, 1), (-1, -1)]):
            x, y = 3.63 + 1.17 * u, 4.34 + 0.965 * v
            ring((x, y, z + 0.002), 0.49, 0.026, felt, zero, 38)
            written(str(i) if i else "C", x, y, z + 0.006, 0.38, inkblue, 0, True)
        for u in (1, -1):
            stroke(1.63, 4.34 + 1.77 * u, 5.63, 4.34 + 1.77 * u, z, 0.023, char)
            stroke(3.63 + 2 * u, 2.57, 3.63 + 2 * u, 6.11, z, 0.023, char)
    elif key == "S11":
        for r in (1.61, 1.82):
            ring((3.6, 4.33, z + 0.002), r, 0.015, char, zero)
        for j in range(50):
            t = j * pi / 25
            stroke(
                3.6 + 1.61 * cos(t),
                4.33 + 1.61 * sin(t),
                3.6 + 1.47 * cos(t),
                4.33 + 1.47 * sin(t),
                z,
                0.021,
                black,
            )
        stroke(3.6, 4.33, 2.61, 5.12, z, 0.041, inkblue)
        ring((3.6, 3.58, z + 0.002), 0.38, 0.016, black, zero)
    else:
        for x, y in ((2.0, 3.63), (5.03, 3.63)):
            stroke(x - 0.47, y - 0.47, x + 0.47, y + 0.47, z, 0.086, black)
        for x1, y1, x2, y2 in (
            (2.0, 6.0, 2.0, 3.63),
            (2.0, 3.63, 5.03, 3.63),
            (5.03, 3.63, 5.03, 6.0),
        ):
            stroke(x1, y1, x2, y2, z, 0.034, leather)
        for y in (4.72, 5.46):
            ring((5.03, y, z + 0.002), 0.25, 0.029, felt, zero)
    labelat(topic, -6.5, 1.82, 0.48, felt, True)
    for i, row in enumerate(
        zip(
            ("POINT", "01", "02", "03", "04", "05"),
            ("TASK", *items),
            ("NOMINAL", *refs),
            ("NOTE", "", "", "", "", ""),
        )
    ):
        y = 1.04 - i * 0.93
        stroke(
            -6.48,
            y - 0.43,
            6.31,
            y - 0.43,
            z,
            0.021 if not i else 0.014,
            black if not i else fine,
        )
        for x, t in zip((-6.39, -4.71, -0.18, 3.81), row):
            labelat(t, x, y, 0.32 if not i else 0.406, felt if not i else char, not i)
    for x in (-4.9, -0.44, 3.56):
        stroke(x, 1.33, x, -4.03, z, 0.012, fine)
    labelat("OBSERVATIONS", -6.44, -4.99, 0.29, felt, True)
    stroke(-6.48, -6.31, 6.31, -6.31, z, 0.012, fine)
    labelat(note, -6.29, -5.88, 0.536, inkblue, False, True)
    for y in (-7.38, -8.24, -9.21):
        stroke(-6.48, y, 6.31, y, z, 0.014, fine)
    labelat("REFERENCE     •     WORKING COPY", -6.43, -9.58, 0.252, felt, True)
    labelat(key + "    /    01", 4.65, -9.58, 0.252, char, True)
