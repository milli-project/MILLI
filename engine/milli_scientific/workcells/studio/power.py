"""Detailed readout and probe from PM100D/S120C reference drawings and user guide."""

from .atelier import (
    Euler,
    Vector,
    X,
    Y,
    al,
    amber,
    arraymesh,
    black,
    blue,
    bolt,
    box,
    cable,
    coal,
    copper,
    cos,
    cyl,
    finish,
    group,
    knurl,
    label,
    mat,
    math,
    now,
    paper,
    pi,
    profile,
    radial,
    radians,
    rect,
    ring,
    rng,
    rubber,
    sin,
    steel,
    txt,
    void,
    wire,
)


def meter():
    outer = now()
    red = mat("Instrument boot", "AF2630", 0, 0.52, 46)
    reds = mat("Moulded rubber ribs", "701822", 0, 0.53, 52)
    keypad = mat("Silicone", "B8BCB5", 0.04, 0.64, 55)
    screen = mat("Transflective LCD", "CED9CF", 0, 0.31, 0, 0.28)
    ink = mat("LCD dark", "203236", 0.05, 0.48)
    film = mat("Key panel", "303639", 0.1, 0.45, 32)
    warm = mat("Shell", "D9D5C7", 0.18, 0.4, 44)
    tx = mat("Machined recess", "494F51", 0.25, 0.33)
    start = now()

    # Protective boot, split mould and die-cut front panel
    def boot(front, depth, material, scale):
        pts = []
        for i in range(144):
            a = i * 2 * pi / 144
            xx = math.copysign(abs(cos(a)) ** 0.186, cos(a))
            zz = math.copysign(abs(sin(a)) ** 0.186, sin(a))
            pts.append((xx * 9.145 * scale, zz * 5.45 * scale))
        return profile("Red protective boot", pts, depth, front, material, 0.067)

    boot(-1.96, 0.415, red, 1)
    boot(-1.545, 0.035, reds, 0.991)
    boot(-1.51, 3.45, red, 0.999)
    rect("Extruded bezel", 0, 0, 17.27, 9.95, 0.49, -1.984, 0.152, reds)
    rect("Front glass surround", 0, 0, 17.10, 9.83, 0.44, -2, 0.17, warm)
    # Chamfer below the keypad, distinctive angled lower-right cutout
    profile(
        "Key membrane",
        [
            (-7.33, -3.79),
            (-6.9, -4.02),
            (3.78, -4.02),
            (7.10, -2.08),
            (7.33, -1.81),
            (7.33, 3.51),
            (7.05, 3.86),
            (-7, 3.86),
            (-7.33, 3.49),
        ],
        0.06,
        -2.06,
        film,
        0.022,
    )
    rect("LCD lip", -2.26, 0, 8.56, 6.49, 0.115, -2.109, 0.076, void)
    box((-2.26, -2.110, 0), (8.14, 0.019, 6.10), screen, 0.008)

    def display(t, x, z, size=0.28, m=ink, strong=False):
        o = txt(t, (-2.26 + x, -2.135, z), size, m, X, strong)
        o.data.space_character = 1.0
        return o

    def line(x, z, w, h, m=ink):
        box((x - 2.26, -2.124, z), (w, 0.008, h), m, 0)

    line(0, 2.798, 8, 0.42, ink)
    display("S120C", -3.33, 2.804, 0.325, screen, True)
    display("12-19-2026    16:23:17", 0.425, 2.8, 0.269, screen)
    line(3.46, 2.80, 0.65, 0.22, screen)
    for x in (3.22, 3.39, 3.56):
        box((x - 2.26, -2.132, 2.80), (0.112, 0.006, 0.166), ink, 0)
    line(3.84, 2.8, 0.083, 0.11, screen)
    display("0.4826", -0.515, 1.292, 2.63).scale = (0.986, 1.14, 1)
    display("mW", 3.355, 0.815, 0.795)
    display("Min    0.4818 mW", -2.54, -0.194, 0.365, ink, True)
    display("Max    0.4831 mW", 2.50, -0.194, 0.365, ink, True)
    for x in [-3.98, 3.98]:
        line(x, -0.755, 0.024, 0.29)
    for z in (-0.61, -0.90):
        line(0, z, 7.96, 0.022)
    line(-2.045, -0.751, 3.835, 0.22)
    for i in range(21):
        line(-3.98 + 7.96 * i / 20, -0.50, 0.023, 0.13 if i % 5 == 0 else 0.058)
    line(0, -1.207, 7.99, 0.411)
    display("HOLD     Reference   633 nm", -1.28, -1.207, 0.315, screen)
    for i, row in enumerate(
        [
            ["Rng   AUTO", "Meas Config", "Units", "Meas View"],
            ["λ   633 nm", "MAX RESET", "TUNE", "System Menu"],
        ]
    ):
        for j, words in enumerate(row):
            x = -3 + j * 2.0
            z = -1.83 - i * 0.748
            if i + j == 0:
                line(x, z, 1.91, 0.623)
            display(
                words,
                x,
                z,
                0.241 if len(words) > 9 else 0.29,
                screen if i + j == 0 else ink,
                True,
            )
            line(x - 0.98, z, 0.014, 0.636)
            for q in (-0.321, 0.321):
                line(x, z + q, 1.94, 0.014)
    # Four arched arrow keys and the central Enter cap
    for k in range(4):
        a = k * pi / 2
        for R, r, y, d, m in [
            (1.79, 0.838, -2.112, 0.073, coal),
            (1.693, 0.908, -2.242, 0.18, keypad),
        ]:
            radial("Membrane arrow", 4.603, y, 1.26, r, R, d, m, a - 0.645, 1.29, 36, 0.034)
        v = []
        for q, p in [(1.168, -0.229), (1.448, 0), (1.168, 0.229)]:
            v.append((4.603 + q * cos(a) - p * sin(a), -2.247, 1.26 + q * sin(a) + p * cos(a)))
        arraymesh("Arrow", v, [(0, 1, 2)], [0], [ink])
    for R, y, m in [(0.756, -2.126, coal), (0.629, -2.187, keypad)]:
        cyl((4.603, y, 1.26), R, 0.17, m, X, 0.079)
    txt("OK", (4.603, -2.276, 1.26), 0.53, ink, strong=True)
    for x, z, caption in ((3.579, -1.346, "λ"), (5.516, -1.346, "Δ"), (3.579, -2.729, "☼")):
        rect("Key well", x, z, 1.713, 1.028, 0.24, -2.103, 0.055, coal)
        rect("Switch", x, z, 1.512, 0.865, 0.17, -2.203, 0.153, keypad)
        txt(caption, (x, -2.214, z), 0.71, ink, strong=True)
    txt("PM100D", (5.941, -2.015, -3.619), 0.517, black, (pi / 2, -0.51, 0), True)
    # Lab inventory tape applied below the bezel.
    box((-4.789, -2.017, -4.444), (4.952, 0.022, 0.614), label, 0.01, (0, -0.02, 0))
    txt("OPTICS    /    07", (-5.298, -2.037, -4.45), 0.28, ink, (pi / 2, -0.02, 0), True)
    for j in range(19):
        box(
            (-3.366 + j * 0.046, -2.041, -4.406),
            (rng.choice([0.018, 0.035, 0.012]), 0.008, 0.387),
            coal,
            0,
        )
    # Lateral panel, connector recesses, jack and DB9 squeeze latch
    box((9.123, 0, 0), (0.132, 3.32, 9.27), reds, 0.056)
    box((9.192, 0, 0), (0.045, 2.98, 8.98), warm, 0.019)

    def side(t, y, z, size):
        txt(t, (9.224, y, z), size, ink, (0, pi / 2, 0), True)

    for z, top, rad, m in [
        (-3.56, 0.56, 0.295, rubber),
        (-2.007, -0.58, 0.321, steel),
        (-0.57, -0.58, 0.28, copper),
    ]:
        cyl((9.239, -top, z), rad, 0.124, m, Y)
        if top < 0:
            cyl((9.313, -top, z), rad * 0.67, 0.08, coal, Y)
    side("5V DC", 0.567, -3.216, 0.219)
    side("USB", -1.032, -2.02, 0.223)
    side("ANALOG OUT", -0.686, -0.474, 0.204)
    side("SENSOR", 0.569, 2.231, 0.27)
    box((9.249, -0.508, -2.02), (0.109, 0.383, 0.686), steel, 0.043)
    box((9.312, -0.508, -2.02), (0.019, 0.207, 0.54), black, 0.014)
    box((9.248, -0.462, 2.14), (0.19, 1.079, 2.34), steel, 0.078)
    for z in [0.894, 3.40]:
        cyl((9.393, -0.462, z), 0.266, 0.317, al, Y, 0.024, 6)
    box((9.54, -0.462, 2.14), (0.63, 1.09, 2.31), copper, 0.09)
    for dx, w, h, m in [
        (10.165, 2.04, 3.79, red),
        (10.521, 2.07, 3.81, reds),
        (10.938, 2.03, 3.789, red),
    ]:
        box((dx, -0.462, 2.14), (0.771, w, h), m, 0.137)
    for z in (0.285, 3.996):
        box((10.517, -0.462, z), (1.10, 1.47, 0.17), black, 0.07)
        for i in range(7):
            box(
                (10.135 + 0.122 * i, -0.462, z + (0.08 if z > 2 else -0.08)),
                (0.067, 1.12, 0.035),
                rubber,
                0.01,
            )
    for i in range(6):
        cyl((11.4 + i * 0.168, -0.462, 2.14), 0.466 - i * 0.04, 0.179, red, Y, 0.031, 36)
    txt("DB9", (10.574, -1.512, 2.14), 0.331, paper, (pi / 2, -pi / 2, 0), True)
    # The moulded support unfolds behind the case.
    beta = -radians(17)
    m_origin = (-21, -4.33, 5.452 * cos(beta) - 2 * sin(beta))
    rotation = Euler((beta, 0, 0)).to_matrix()

    def mp(point):
        return Vector(m_origin) + rotation @ Vector(point)

    # Service side of the lab unit. Pivot washers, recessed battery cover and identity label.
    box((0, 1.971, 0), (16.74, 0.104, 9.39), reds, 0.14)
    box((0, 2.025, -0.026), (16.572, 0.087, 9.234), red, 0.124)
    box((0, 2.082, -1.854), (8.41, 0.057, 4.006), rubber, 0.065)
    box((0, 2.115, -1.854), (8.31, 0.041, 3.933), tx, 0.061)
    for i in range(5):
        box((0, 2.141, -2.911 + i * 0.127), (1.932, 0.035, 0.037), al, 0.012)
    for sg in (-1, 1):
        for dz in (-3.82, 3.82):
            cyl((sg * 7.426, 2.084, dz), 0.322, 0.073, reds, X, edge=0.012)
            bolt((sg * 7.426, 2.115, dz), 0.166, (-pi / 2, 0, 0))
        cyl((sg * 3.1, 2.102, 1.85), 0.624, 0.45, coal, X)
        bolt((sg * 3.1, 2.372, 1.85), 0.262, (-pi / 2, 0, 0))
        for j in range(6):
            box((sg * 5.638, 2.071, -1.491 + j * 0.491), (1.75, 0.031, 0.181), reds, 0.071)
    box((0, 2.086, 3.27), (7.3, 0.043, 1.57), label, 0.027)
    a = (pi / 2, 0, pi)
    txt("OPTICAL POWER METER", (0, 2.115, 3.61), 0.47, ink, a, True)
    txt("PM100D    /    BENCH   07", (0.786, 2.115, 2.942), 0.312, ink, a)
    for i in range(16):
        box((-2.995 + i * 0.08, 2.113, 2.972), (0.021 if i % 3 else 0.057, 0.009, 0.375), ink, 0.0)
    db = mp((12.3, -0.462, 2.14))
    group(start, m_origin, (beta, 0, 0))
    for x in (-24.1, -17.9):
        p = mp((x + 21, 1.8, 1.88))
        q = Vector((x, 2.545, 0.196))
        leg = box((p + q) / 2, (1.2, 0.337, (p - q).length), tx, 0.081)
        leg.rotation_euler = (p - q).to_track_quat("Z", "Y").to_euler()
        box((x, 2.545, 0.123), (1.26, 0.685, 0.244), rubber, 0.085)
    box((-21, 2.545, 0.419), (6.302, 0.373, 0.481), tx, 0.051)
    # Separate non-slip bench wedges following the meter's inclined bottom plane.
    for px in (-27.41, -14.59):
        verts = []
        for sy in (-7.031, -4.127):
            zt = (-3.981 - sy) * 0.30573 + 0.041
            for dx, h in [(-0.854, 0), (0.854, 0), (0.854, zt), (-0.854, zt)]:
                verts.append((px + dx, sy, h))
        f = [
            (0, 1, 2, 3),
            (7, 6, 5, 4),
            (1, 0, 4, 5),
            (3, 2, 6, 7),
            (0, 3, 7, 4),
            (2, 1, 5, 6),
        ]
        finish(arraymesh("Bench wedge", verts, f, [0] * len(f), [rubber]), None, 0.049)
        for n in range(3):
            box((px, -7.033, 0.228 + n * 0.192), (1.31, 0.049, 0.054), tx, 0.022)

    shift = Vector((-7, 39, 0))
    group(outer, shift)
    return db + shift


def optics():
    base = now()
    ax = 2.5 - 5.08 * cos(pi / 6) - 0.00657
    az = 13.4 - 5.08 * 0.5
    radial("iris housing", ax, 9.61, az, 1.57, 2.04, 0.78, black)
    radial("iris diaphragm", ax, 9.77, az, 0.325, 1.59, 0.31, coal)
    for j in range(12):
        a = j * pi / 6
        b1 = a + pi / 6
        pts = [
            (ax + u * cos(q), az + u * sin(q))
            for u, q in [(0.32, a), (1.595, a - 0.47), (1.595, b1 - 0.47), (0.32, b1)]
        ]
        profile("iris leaf", pts, 0.055, 9.711, coal if j % 2 else black)
    ring((ax, 9.58, az), 1.956, 0.042, steel)
    for j in range(22):
        a = pi * j / 21
        box(
            (ax + 1.745 * cos(a), 9.59, az + 1.745 * sin(a)),
            (0.15 if j % 3 == 0 else 0.083, 0.015, 0.037),
            paper,
            0,
            (0, -a, 0),
        )
    cyl((ax + 2.422, 10, az), 0.104, 1.13, al, Y)
    knurl(ax + 2.9, 10, az, 0.264, 0.404, black, Y, 20)
    # S120C photodiode, diameter 30.5 mm, 12.7 depth, 9.5 clear, rear side towards the camera.
    cyl((ax, -12.625, az), 1.525, 1.02, al, X, 0.057, 96)
    cyl((ax, -13.15, az), 1.373, 0.068, black, X)
    radial("SM1 thread", ax, -12.135, az, 0.475, 1.307, 0.254, black)
    for j in range(5):
        ring((ax, -12.115 + 0.05 * j, az), 1.301, 0.019, coal)
    cyl((ax, -12.114, az), 0.468, 0.022, blue, X)
    txt("S120C", (ax, -13.192, az + 0.283), 0.456, paper, strong=True)
    txt("Si    /   9.5 mm", (ax, -13.192, az - 0.106), 0.216, paper)
    txt("400 - 1100 nm", (ax, -13.192, az - 0.426), 0.184, al)
    for dz in (-1.105, 1.105):
        bolt((ax, -13.193, az + dz), 0.116, X)

    group(base, (-5.3, 39.6306, 0))
    db = meter()
    from .placement import METER_LEAD, FIBRE

    wire([db, *METER_LEAD[1:]], 0.155, cable)
    wire(FIBRE, 0.145, amber)
