"""Surface and cable detail on the existing fixed MILLI camera and robot mounting flanges."""

from .atelier import (
    Matrix,
    Vector,
    X,
    Y,
    al,
    black,
    bolt,
    box,
    cable,
    coal,
    cos,
    cyl,
    group,
    knurl,
    label,
    mat,
    now,
    paper,
    pi,
    radians,
    ring,
    rubber,
    sin,
    steel,
    txt,
    void,
    wire,
    written,
    zero,
)
from .equipment import WORLD, arminset, steel2, navy, lens, emerald, bluegreen
from .architecture import rail


def strap(x, y, z):
    box((x, y, z), (2.52, 0.089, 0.56), arminset, 0.039)
    box((x - 0.81, y - 0.089, z), (0.39, 0.22, 0.67), black, 0.047)
    box((x - 0.81, y - 0.206, z), (0.21, 0.04, 0.441), rubber, 0.024)


def camera_support(rig):
    dual = rig.ep["robot"] == "dual_piper"
    x, y, w, d, h = (0, 0.6, 3.4, 3.0, 43.1) if dual else (-5.4, 1.6, 2.4, 2.5, 43.2)
    # Narrow T-channel cap strips on all four faces of the actual rectangular post.
    for j in range(4):
        ref = now()
        D = (d if j % 2 == 0 else w) / 2
        W = w if j % 2 == 0 else d
        box((0, -D - 0.003, h / 2), (0.596, 0.012, h - 0.12), arminset, 0.003)
        box((0, -D - 0.018, h / 2), (0.221, 0.024, h - 0.12), void, 0.006)
        for sign in (-1, 1):
            box((sign * 0.324, -D - 0.011, h / 2), (0.061, 0.028, h - 0.17), al, 0.016)
            box(
                (sign * (W * 0.5 - 0.129), -D - 0.012, h / 2),
                (0.081, 0.027, h - 0.09),
                rail,
                0.013,
            )
            box((sign * 0.43, -D - 0.003, h / 2), (0.023, 0.012, h - 0.10), steel, 0.004)
        if j in (0, 3):
            yy = -D - 0.062
            box((0, yy, 30.41), (1.826, 0.056, 5.74), bluegreen, 0.061)
            txt("RGB   01", (0, yy - 0.046, 32.53), 0.322, paper, X, True)
            txt("MILLI", (0, yy - 0.041, 28.12), 0.348, paper, X, True)
            for i in range(14):
                box(
                    (0, yy - 0.041, 28.82 + i * 0.074),
                    (1.056, 0.009, 0.029 if i % 3 else 0.071),
                    paper,
                    0.001,
                )
            txt(
                "H E A D",
                (0, yy - 0.047, 31.095),
                0.512,
                paper,
                (pi / 2, -pi / 2, 0),
                True,
            )
        for off in (2.25, 40.45):
            cyl((0, -D - 0.051, off), 0.343, 0.132, steel2, X)
            cyl((0, -D - 0.126, off), 0.168, 0.011, void, X, n=6)
        group(ref, (x, y, 0), (0, 0, j * pi / 2))
    # Table foot with four counterbored sockets and two clamping shoes.
    box((x, y, 0.266), (7.81, 6.84, 0.53), black, 0.18)
    box((x, y, 0.844), (w + 0.62, d + 0.64, 0.72), rail, 0.14)
    for dx in (-3.061, 3.061):
        for dy in (-2.38, 2.38):
            cyl((x + dx, y + dy, 0.546), 0.55, 0.036, rubber)
            bolt((x + dx, y + dy, 0.636), 0.376)
        box((x + dx * 0.747, y, 0.739), (0.78, 1.18, 0.408), steel2, 0.089)
    box((x, y, 42.87), (w + 0.09, d + 0.08, 0.635), rail, 0.07)
    box((x, y, 43.19), (w + 0.135, d + 0.124, 0.139), arminset, 0.061)
    if not dual:
        box((x, 3.405, 46.235), (2.55, 6.63, 0.171), arminset, 0.081)
        for dy in (1.174, 3.995):
            bolt((x, dy, 46.419), 0.352)
    # Single RGB port. Camera frame comes from the MILLI rig, including its cant.
    head = next(c for c in rig.ep["observations"]["0"]["cameras"] if c["name"] == "head")
    P = WORLD @ Vector(head["xyz"]) * 100
    R = WORLD @ Matrix(head["R"])
    start = now()
    for side in (-1, 1):
        for v in (-1.041, 1.041):
            cyl((side * 3.948, v, 0.138), 0.144, 0.051, rail, edge=0.008)
            cyl((side * 3.948, v, 0.111), 0.077, 0.009, rubber, n=6)
        box((side * 4.502, 0, 1.847), (0.031, 2.13, 0.587), black, 0.018)
        for j in range(4):
            box(
                (side * 4.524, 0.28 * (j - 1.5), 1.851),
                (0.023, 0.082, 0.39),
                void,
                0.016,
            )
        for j in range(9):
            box((side * (2.26 + j * 0.214), 0, 2.423), (0.079, 1.5, 0.02), void, 0.008)
        for v in (-1.0, 1.0):
            bolt((side * 3.96, v, 2.429), 0.134)
    for r, t, mt in [
        (0.735, 0.141, rail_mat),
        (0.613, 0.135, al),
        (0.512, 0.029, navy),
        (0.459, 0.02, rail),
    ]:
        ring((0.0, 0.0, t), r, 0.026, mt, zero)
    cyl((0, 0, 0.016), 0.386, 0.018, lens)
    cyl((-1.469, 0.42, 0.122), 0.131, 0.093, emerald)
    box((2.61, -0.2, 2.43), (2.87, 1.145, 0.042), coal, 0.06)
    written("RGB    /    01", 2.61, -0.061, 2.456, 0.295, paper, 0, True)
    written("MILLI      CAM", 2.61, -0.439, 2.456, 0.166, al)
    for j in range(19):
        box(
            (-3.46 + 0.119 * j, 0.12, 2.437),
            (0.063 if j % 3 else 0.098, 1.22, 0.024),
            arminset,
            0.008,
        )
    group(start, P, R.to_euler())
    # Short strain relief, two clips and shielded cable to the back of the bench.
    p = P + R @ Vector((-3.35, -0.844, 2.463))
    tip = p + R @ Vector((0, 0, 0.69))
    a = R.to_euler()
    box(p, (0.897, 0.56, 0.39), black, 0.081, a)
    cyl(tip, 0.259, 1.08, rubber, a)
    xx = x - (w * 0.5 + 0.229)
    yy = y - 0.61
    pts = [
        tip,
        tip + R @ Vector((0, 0, 1.4)),
        (x - 3.94, y - 0.876, 47.7),
        (xx - 0.38, yy - 0.62, 43.06),
        (xx, yy, 40.81),
        (xx, yy, 35.1),
        (xx - 0.015, yy, 19.7),
        (xx, yy, 5.51),
        (xx - 0.04, yy, 2.72),
        (xx - 1.11, yy - 0.2, 1.395),
        (x - 5.24, yy - 0.48, 0.266),
        (x - 7.95, yy - 1.33, 0.179),
        (x - 10.75, yy - 6.51, 0.179),
        (x - 11.56, yy - 22.7, 0.179),
        # Clear the 42 mm slab before the first bend. The controller shelf
        # projects a further 75 mm, so the tail cannot drop straight down.
        (x - 13.93, -29.78, 0.182),
        (x - 14.24, -32.68, 0.185),
        (x - 14.65, -34.73, -0.32),
        (x - 15.11, -36.95, -1.62),
        (x - 15.56, -39.24, -3.09),
        (x - 16.06, -40.84, -4.81),
        (x - 16.52, -41.42, -6.98),
        (x - 16.66, -41.43, -9.12),
        (x - 16.61, -41.18, -12.28),
    ]
    wire(pts, 0.148, cable)
    for z in (6.55, 21.32, 39.04):
        box((xx + 0.111, yy, z), (0.61, 0.79, 0.48), coal, 0.099)
        cyl((xx - 0.197, yy, z), 0.131, 0.182, al, Y, edge=0.015)
    for i in range(5):
        ring(
            tip + (tip - p).normalized() * (0.1 + i * 0.096),
            0.244 - i * 0.018,
            0.043,
            coal,
            a,
        )


rail_mat = mat("Gunmetal cap", "62676A", 0.63, 0.33, 45)


def bench_drives(rig):
    # Connectors face the operator aisle. The visible base is the original casting.
    dual = rig.ep["robot"] == "dual_piper"
    if rig.ep["robot"] == "panda":
        for x, y in ((0.7, -12.3), (16.7, -12.3), (4.5, -25.0), (12.9, -25.0)):
            cyl((x, y, 0.779), 0.761, 0.089, al)
            cyl((x, y, 1.167), 0.627, 0.754, steel2, edge=0.056)
            cyl((x, y, 1.545), 0.336, 0.0041, coal, edge=0, n=6)
            ring((x, y, 1.491), 0.597, 0.014, al, zero)
        # External controller lead, strain relief and crimp at the fixed base only.
        wire(
            [
                (8.7, -22.87, 4.45),
                (8.7, -26.43, 4.45),
                (8.66, -30.39, 3.95),
                (9.22, -35.95, 1.76),
                (10.14, -39.977, -1.58),
                (11.12, -41.49, -7.5),
                (10.8, -41.63, -12.3),
            ],
            0.545,
            arminset,
        )
        cyl((8.7, -24.655, 4.45), 0.925, 3.06, black, X)
        for i in range(8):
            ring((8.7, -25.93 - 0.168 * i, 4.45), 0.802 - i * 0.031, 0.058, rubber)
        knurl(8.7, -24.57, 4.45, 0.939, 0.576, rail_mat, X, 30)
        terminals = [(10.8, 1.092)]
    else:
        terminals = []
        poses = (
            [(-21.6, 7.9, radians(-22.345354)), (21.6, 7.9, radians(22.345354))]
            if dual
            else [(7.0, 6.7, 0.0)]
        )
        for i, (x, y, angle) in enumerate(poses):
            g = now()
            for sx in (-1, 1):
                for sy in (-1, 1):
                    xc, yc = 4.72 * sx, 4.72 * sy
                    cyl((xc, yc, 4.218), 0.476, 0.071, rail_mat)
                    bolt((xc, yc, 4.318), 0.308)
            box((0.0, -5.917, 1.627), (6.2, 0.08, 1.562), rail, 0.067)
            txt(
                ("L" if i == 0 else "R") if dual else "01",
                (-2.453, -5.967, 1.662),
                0.641,
                black,
                X,
                True,
            )
            txt("PiPER   /   MILLI", (0.63, -5.968, 1.881), 0.379, black, X, True)
            txt("BASE   •   " + rig.key, (0.625, -5.966, 1.348), 0.261, coal)
            for xx in (-2.819, 2.814):
                for zz in (1.03, 2.2):
                    bolt((xx, -5.993, zz), 0.066, X)
            cyl((1.86, -6.42, 3.29), 0.545, 1.306, steel2, X)
            cyl((1.86, -7.861, 3.29), 0.419, 1.845, arminset, X)
            for j in range(6):
                ring((1.86, -7.82 - 0.166 * j, 3.29), 0.449 - 0.014 * j, 0.049, rubber)
            cyl((-1.83, -5.968, 3.266), 0.402, 0.221, steel, X)
            cyl((-1.83, -6.09, 3.266), 0.282, 0.047, void, X)
            cyl((-1.83, -6.13, 3.266), 0.216, 0.035, emerald, X)
            group(g, (x, y, 0), (0, 0, angle))
            Xp = x + 1.86 * cos(angle) + 8.68 * sin(angle)
            Yp = y + 1.86 * sin(angle) - 8.68 * cos(angle)
            Xb = x * 1.24
            wire(
                [
                    (Xp, Yp, 3.29),
                    (Xp + 2.22 * sin(angle), Yp - 2.15 * cos(angle), 3.14),
                    (Xp + 4.28 * sin(angle), Yp - 6.59, 1.13),
                    (Xp + 0.58, Yp - 12, 0.36),
                    (Xb, -18.74, 0.356),
                    (Xb + 1.19, -27.0, 0.356),
                    (Xb, -32.68, 0.356),
                    (Xb, -35.24, -0.328),
                    (Xb, -38.11, -2.058),
                    (Xb, -40.61, -4.487),
                    (Xb, -41.47, -6.91),
                    (Xb, -41.2, -10.0),
                    (Xb, -41.2, -12.3),
                ],
                0.309,
                cable,
            )
            terminals.append((Xb, 0.74))
    cx = 0 if dual else -5.4
    for x, r in terminals + [(cx - 16.61, 0.539)]:
        # Folded receiver bracket under the return edge and a cable gland.
        box((x, -38.76, -9.655), (5.21, 2.426, 0.41), rail, 0.067)
        box((x, -38.73, -10.96), (4.49, 1.46, 2.224), rail, 0.131)
        for side in [-1, 1]:
            bolt((x + side * 1.74, -39.48, -10.87), 0.2, X)
        box((x, -39.79, -16.48), (5.19, 4.65, 8.87), coal, 0.304)
        cyl((x, -41.18, -12.02), r, 1.48, rail_mat)
        cyl((x, -41.19, -11.55), r * 0.87, 0.55, arminset)
        for j in range(3):
            ring(
                (x, -41.19, -11.36 + j * 0.165),
                r * (0.76 - 0.083 * j),
                0.078,
                rubber,
                zero,
                32,
            )
        box((x, -42.127, -16.27), (3.7, 0.087, 2.58), label, 0.084)
        txt("MILLI", (x, -42.189, -15.94), 0.64, black, X, True)
        txt("CAM" if r < 0.6 else "DRIVE", (x, -42.19, -16.926), 0.44, black, X, True)
