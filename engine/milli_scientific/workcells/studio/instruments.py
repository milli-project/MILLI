"""Instrument finishes. All moving decoration is attached in the measured body frame."""

from .spot import spot_state
from .atelier import (
    X,
    Y,
    al,
    amber,
    black,
    bolt,
    box,
    cable,
    coal,
    cos,
    cyl,
    group,
    knurl,
    mat,
    math,
    now,
    paper,
    parent,
    pi,
    radial,
    ring,
    rubber,
    sin,
    steel,
    txt,
    wire,
    zero,
)
from .power import optics
from .lcd import segments
from .equipment import steel2, brass, navy, paint, arminset


def scale(rig):
    from .transducer import beam

    beam()
    p = rig.byname["weight/crown/visible"]
    parent(txt("100", (0, 0.119, 0.1507), 0.64, coal, zero, True), p)
    parent(txt("g    /    06", (0, -0.285, 0.1509), 0.231, black, zero), p)
    for r in (0.854, 0.884):
        parent(ring((0, 0, 0.1497), r, 0.0041, steel2, zero), p)
    p = rig.byname["weight/foot/visible"]
    for k in (0.015, 0.072, 0.88, 0.90):
        parent(ring((0, 0, k - 0.485), 1.249, 0.0047, al, zero), p)
    p = rig.byname["weight/handle/visible"]
    parent(txt("M · 100", (0, -0.702, 0.092), 0.249, coal, X, True), p)
    parent(txt("S26  014", (0, -0.702, -0.155), 0.133, black), p)
    # Display markings use the local 30 degree LCD plane, not a camera facing plane.
    lcd = rig.byname["display/window"]
    for code, x, y, size, m in [
        ("g", 2.91, -0.42, 0.47, coal),
        ("NET", 2.67, 0.633, 0.152, coal),
        ("0.01 g", 2.67, 0.367, 0.141, black),
    ]:
        parent(txt(code, (x, y, 0.0506), size, m, zero, True), lcd)
    cap = rig.byname["tare/cap"]
    parent(txt("T", (0, 0, 0.131), 0.37, paint, zero, True), cap)
    parent(ring((0, 0, 0.12), 0.251, 0.009, steel, zero), cap)
    parent(txt("TARE", (0, -0.559, -0.048), 0.243, paper, zero, True), cap)
    # Thin adhesive equipment tag bonded to the front of the lower enclosure.
    box((-1.91, 26.986, 0.55), (6.22, 0.026, 0.561), coal, 0.02)
    txt(
        "MILLI    /    TAL220     •    26-014",
        (-1.91, 26.967, 0.55),
        0.212,
        paper,
        X,
        True,
    )
    # The texture lines are shallow turned bands. Markers flank, never cover, each seat.
    labelx = [(0, 0), (-2.5, 2.0), (2.5, 2.0), (2.5, -2.0), (-2.5, -2.0)]
    for j, (x, y) in enumerate(labelx):
        name = f"guide/{j}/0"
        parent_mark = rig.byname[name]
        side = 1 if j not in (1, 2) else -1
        parent(
            txt(
                "C" if not j else str(j),
                (1.41, side * -1.54, 0.00089),
                0.214,
                paper,
                zero,
                True,
            ),
            parent_mark,
        )
    # Silkscreened fiducials flush with the pan, with gaps outside the load footprint.
    for i in range(5):
        mark = rig.byname["guide/%d/0" % i]
        for j in range(4):
            angle = (j + 0.5) * pi / 2.0
            arc = [
                (
                    1.41 + 1.41 * cos(angle + 0.020 * k),
                    1.41 * sin(angle + 0.020 * k),
                    0.000895,
                )
                for k in range(-9, 10)
            ]
            parent(wire(arc, 0.00137, al), mark)
    # Pressed joint line, adjustment port and serial strip. Leave the printed chassis intact.
    for sign in (-1, 1):
        q = -2.8 + 5.501 * sign
        for z in (0.251, 0.324):
            box((q, 34.943, z), (0.006, 14.569, 0.018), rail_mat, 0.003)
        for yy in (28.652, 39.927):
            cyl((q, yy, 0.891), 0.134, 0.021, coal, Y)
            cyl((q + sign * 0.012, yy, 0.891), 0.086, 0.019, steel2, Y, 0.005, n=6)
        box((q, 33.55, 1.47), (0.009, 3.801, 0.753), rail_mat, 0.018)
        for j in range(28):
            box(
                (q + sign * 0.0067, 32.055 + j * 0.067, 1.48),
                (0.012, 0.017 if j % 3 else 0.052, 0.44),
                coal,
                0.0,
            )
    for q in (-7.837, 2.237):
        bolt((q, 27.018, 0.55), 0.153, X)

    def display(k):
        active = segments(k.measure["weigh"])
        for n, o in k.byname.items():
            if n.startswith("LCD/"):
                o.hide_render = n not in active
                o.hide_viewport = n not in active

    rig.aux.append(display)
    # Braided load-cell lead and boot behind the scale.
    wire(
        [
            (-4.9, 41.75, 1.8),
            (-5.0, 44.4, 1.78),
            (-6.89, 47.7, 0.74),
            (-12.0, 51.0, 0.175),
            (-12.8, 61, 0.17),
            (-15, 69, 0.17),
            (-12, 80, 0.17),
            (-17.38, 90.19, 0.163),
            (-19.87, 92.08, 0.949),
            (-21.41, 92.68, 3.298),
            (-21.6, 92.8, 4.89),
            (-21.6, 92.8, 6.24),
        ],
        0.148,
        cable,
    )
    cyl((-4.9, 42.43, 1.8), 0.34, 1.45, rubber, X)
    for i in range(5):
        ring((-4.9, 42.6 + i * 0.118, 1.8), 0.34 - i * 0.013, 0.026, arminset)
    # Moulded AC adapter, rear collar, lower boot and crimp. The outer
    # housing seats against the cable raceway in the same aperture as the plug.
    box((-21.6, 91.91, 9.5), (4.3, 5.55, 6.8), rubber, 0.45)
    box((-21.6, 90.26, 9.5), (4.316, 0.094, 6.816), coal, 0.041)
    cyl((-21.6, 95.12, 9.49), 1.771, 1.51, arminset, X, 0.072)
    txt("5 V", (-21.6, 89.111, 9.73), 0.59, paper)
    txt("DC    /    S26", (-21.6, 89.111, 9.09), 0.277, paper)
    cyl((-21.6, 92.8, 6.27), 0.44, 1.8, coal)
    for i in range(5):
        ring(
            (-21.6, 92.8, 5.84 - 0.183 * i),
            0.41 - 0.051 * i,
            0.061,
            arminset,
            (0, 0, 0),
            32,
        )


def indicator(rig):
    # Fine machining tracks on the lifting knob, cap, and feed grip.
    knob = rig.byname["s11_pull"]
    for i in range(16):
        parent(ring((0, 0, -0.36 + i * 0.047), 0.449, 0.0038, rail_mat, zero), knob)
    parent(txt("LIFT", (0, 0, 0.626), 0.226, paper, zero, True), knob)
    grab = rig.byname["s11_feed_tab"]
    parent(txt("IN", (0, 0, 1.004), 0.337, paper, zero, True), grab)
    for z in (0.48, 0.58, 0.68):
        parent(box((0, -0.70045, z), (1.4, 0.001, 0.018), steel2, 0), grab)
    # Metrology markings, outside the optical region and the gauge face.
    block = rig.byname["s11_block_view"]
    h = 11 if rig.ep.get("layout", {}).get("tall") else 10
    z = 2.1 + (h - 10) * 0.05
    tag = txt(f"{h}.000    mm", (2.15, 34.398, z), 0.233, coal, X, True)
    tag2 = txt(f"GB  {h}", (1.42, 34.398, z - 0.254), 0.136, black)
    for o in (tag, tag2):
        o.parent = block
        o.matrix_parent_inverse = block.matrix_world.inverted()
    box((-6.45, 28.873, 0.836), (10.33, 0.052, 0.82), black, 0.06)
    txt(
        "GAUGE  STAND     •     S11   /   03",
        (-6.45, 28.839, 0.851),
        0.344,
        paper,
        X,
        True,
    )
    for x in (-11.18, -1.66):
        bolt((x, 28.852, 0.853), 0.124, X)
    box((12.45, 32.62, 0.85), (7.3, 0.055, 0.75), navy, 0.044)
    txt("FEED   48 mm     ◀", (12.45, 32.581, 0.84), 0.34, paper, X, True)
    for x in (8.61, 16.4):
        for y in (33.2, 36.8):
            cyl((x, y, 1.674), 0.157, 0.028, coal, n=6)
    for z in (4.54, 5.56, 6.56, 7.56, 8.56, 9.56, 10.56, 11.56, 12.56):
        ring((-6.90, 38.30, z), 0.7501, 0.0035, black, zero)
    for i in range(78):
        z = 4.563 + i * 0.10
        box((-6.9, 37.55, z), (0.184 if i % 5 else 0.33, 0.002, 0.0068), steel2, 0)
    # The closed crystal is retained, with Fresnel reflection and a polished inner edge.
    rim = rig.byname["s11_glass"]
    parent(ring((0.0, 0.0, 0.023), 2.424, 0.011, steel, zero), rim)


rail_mat = mat("Ground edge / satin", "5F6970", 0.71, 0.34, 32)


def post_mount(x, y, letter, sign=1.0, lock=4.3):
    """Split collar and captive fork on the threaded optical table."""
    # Use the nearest available grid hole on the fork side.
    holes = [(2.5 * i + 1.25, 2.5 * j + 1.25) for i in range(-8, 9) for j in range(8, 36)]
    hole = min(
        (p for p in holes if sign * (p[0] - x) > 0.9 and math.dist((x, y), p) > 2.18),
        key=lambda p: math.hypot(x + sign * 2.89 - p[0], y - p[1]),
    )
    along = math.atan2(hole[1] - y, hole[0] - x)
    L = math.hypot(hole[0] - x, hole[1] - y)
    ref = now()
    if L > 1.82:
        for dy in [-0.84, 0.84]:
            box(((L + 1.15) / 2, dy, 0.685), (L - 0.82, 0.53, 0.352), black, 0.075)
        box((L + 0.277, 0, 0.69), (1.06, 2.19, 0.362), coal, 0.102)
        box((L + 0.394, 0, 0.277), (0.796, 2.13, 0.555), black, 0.105)
        cyl((L, 0, 0.912), 0.775, 0.102, rail_mat, edge=0.025)
        cyl((L, 0, 1.182), 0.518, 0.489, steel2, edge=0.058)
        cyl((L, 0, 1.424), 0.273, 0.012, coal, edge=0, n=6)
        group(ref, (x, y, 0), (0, 0, along))
    for z, r in ((0.513, 1.16), (0.757, 0.945), (4.42, 0.946), (4.79, 0.997)):
        ring((x, y, z), r, 0.024, rail_mat, zero)
    cyl((x, y, 0.595), 1.124, 0.176, coal, edge=0.053)
    ring((x, y, 4.912), 0.727, 0.017, steel, zero)
    knurl(x + sign * 1.548, y, 3.69, 0.518, 0.632, coal, Y, 38)
    cyl((x + sign * 0.99, y, 3.69), 0.243, 1.109, steel, Y, 0.017)
    bolt((x + sign * 1.896, y, 3.69), 0.23, (0, sign * pi / 2, 0))
    txt(letter, (x, y - 0.956, 2.63), 0.286, paper, strong=True)
    for j in range(8):
        box(
            (x, y - 0.634, 5.38 + j * 0.18),
            (0.24 if j % 5 else 0.44, 0.004, 0.017),
            rail_mat,
            0,
        )


def optical_line(rig):
    optics()
    x = -7.205982
    for k, (y, side) in enumerate(((27.13, -1), (49.63, 1), (57.13, -1))):
        post_mount(x, y, ("DET", "AP", "IN")[k], side)
    for y in (55.19, 55.28, 55.37, 55.46):
        ring((x, y, 10.86), 0.55, 0.019, coal)
    for i in range(8):
        ring((x, 59.08 + 0.073 * i, 10.86), 0.507, 0.014, black)
    for y in (55.764, 55.846, 58.121, 58.209):
        ring((x, y, 10.86), 1.429, 0.018, al)
    radial("Front reducer", x, 55.72, 10.86, 0.56, 1.14, 0.054, coal)
    # Two real M6 hold-downs, centred on the tapped grid on each side of the shoe.
    for x0, sg in ((-6.25, -1), (1.25, 1)):
        y = 38.75
        box((x0 + 0.508 * sg, y, 0.297), (0.494, 1.116, 0.571), coal, 0.033)
        box((x0 - 0.37 * sg, y, 0.778), (2.703, 1.225, 0.356), black, 0.101)
        cyl((x0, y, 1.001), 0.512, 0.096, rail_mat)
        bolt((x0, y, 1.148), 0.379)
    knurl(-1.25, 39.6, 3.23, 0.478, 0.69, coal, Y, 36)
    cyl((-1.794, 39.6, 3.23), 0.24, 0.931, steel, Y)
    ring((-2.8, 39.63, 4.22), 0.999, 0.022, al, zero)
    ring((-2.8, 37.342, 13.4), 0.946, 0.009, rail_mat)
    # A fixed optical-axis index on the detector stand.
    txt("S01", (-2.8, 38.676, 2.24), 0.261, paper, strong=True)
    cyl((x - 1.613, 27.0, 10.86), 0.224, 0.54, rubber, Y)
    for j in range(4):
        ring((x - 1.62 - j * 0.106, 27, 10.86), 0.21 - j * 0.015, 0.027, cable, Y)
    for k in range(2):
        r = 1.978 + 0.014 * k
        # Rotationally symmetric satin witness on the face surrounding the shaft.
        ring((-2.8, 37.981, 13.4), r, 0.0054, rail_mat)


def mirror_controls(rig):
    for letter in "AB":
        for kind, code in (("yaw", "Y"), ("pitch", "P"), ("datum", "0")):
            shank = rig.byname[letter + "/shank_" + kind]
            head = rig.byname[letter + "/dial_" + kind]
            delta = shank.matrix_world.inverted() @ head.matrix_world.translation
            for q in (-0.406, 0.341):
                parent(ring((0, 0, delta.z + q), 0.447, 0.0052, al, zero), shank)
            for i in range(44):
                a = 2 * pi * i / 44
                # The fine longitudinal machining is a finish, inside the 9 mm envelope.
                parent(
                    box(
                        (0.4499 * cos(a), 0.4499 * sin(a), delta.z - 0.045),
                        (0.0012, 0.008, 0.673),
                        rail_mat,
                        0.0,
                        (0, 0, a),
                    ),
                    shank,
                )
            # End-face socket surround and the pitch / yaw legend.
            parent(ring((0, 0, delta.z + 0.4651), 0.361, 0.0068, brass, zero), shank)
            parent(
                txt(code, (0, -0.327, delta.z + 0.4664), 0.132, paper, zero, True),
                shank,
            )
            # Fine thread witness bands behind the real helical M3 mesh.
            for j in range(3):
                parent(ring((0, 0, -0.22 + 0.05 * j), 0.139, 0.0033, black, zero), shank)
    # White diffusing screens. The beam spot exists only on the first illuminated surface.
    spot = mat("633 nm scatter", "EC1C12", 0, 0.3, 0, 3.23)
    core = mat("633 nm centre", "FF4B2A", 0, 0.28, 0, 5.2)
    dot = cyl((0, 0, 0), 0.050, 0.0015, spot, X, 0, 48)
    hot = cyl((0, 0, 0), 0.019, 0.0025, core, X, 0, 48)

    for obj in (dot, hot):
        obj["aperture_spot"] = True

    def update(k):
        xyz, hidden = spot_state(k.measure)
        for ob in (dot, hot):
            ob.location = xyz
            ob.hide_render = hidden
            ob.hide_viewport = hidden

    rig.aux.append(update)

    for name, x, y, id, sg in (
        ("A_bench", 10.21, 38.71, "A", 1),
        ("B_bench", -9.79, 38.29, "B", -1),
        ("near_stand", -10.0, 47.1, "N", -1),
        ("far_stand", -10.0, 68.5, "F", 1),
        ("target_post", -10.0, 77.9, "T", -1),
        ("source_post", 10.0, 63.8, "IN", 1),
    ):
        post_mount(x, y, id, sg)
    for key, cy, idx in (("near", 47.1, 1), ("far", 68.5, 2)):
        screen = rig.byname[key + "/screen"]
        for r, w in ((0.15, 0.0029), (0.45, 0.0032), (0.9, 0.0058)):
            parent(ring((0.0, 0.0, -0.07515), r, w, rail_mat, zero, 64), screen)
        for j in range(4):
            a = j * pi / 2.0
            parent(
                box(
                    (0.578 * cos(a), 0.578 * sin(a), -0.0752),
                    (0.81, 0.006, 0.0004),
                    black,
                    0,
                    (0, 0, a),
                ),
                screen,
            )
        cyl((-10.0, cy - 3.71, 12.8), 0.342, 0.117, al, X)
        cyl((-10.0, cy - 3.775, 12.8), 0.168, 0.016, black, X, n=6)
        for j in range(5):
            ring((-10.0, cy - 3.25 + 0.101 * j, 12.8), 0.61, 0.026, rail_mat)
        wire(
            [
                (-10.38, cy - 2.97, 12.34),
                (-10.73, cy - 3.1, 11.7),
                (-10.78, cy - 2.17, 10.98),
                (-10.23, cy - 0.82, 9.97),
                (-10.08, cy - 0.767, 6.67),
                (-10.2, cy - 1.19, 4.63),
                (-10.48, cy - 1.17, 2.17),
                (-11.5, cy - 2.0, 0.31),
                (-13.0, cy - 2.0, 0.094),
                (-15.0, cy - 1.0, 0.086),
                (-18.46 - (idx - 1) * 0.63, cy + 2.0, 0.091),
                (-19.0 - idx * 0.46, 81, 0.103),
                (-17.41 - idx * 0.49, 94, 0.12),
                (-17.68 - idx * 0.32, 97, 3.62),
            ],
            0.078,
            cable,
        )
        for z in (6.41, 9.88):
            ring((-10.0, cy, z), 0.811, 0.061, rubber, zero)
        # Identifier on the split collar, leaving the moving leaves untouched.
        txt(str(int(round((cy - 38.5) * 10))), (-10.0, cy - 0.955, 1.8), 0.245, al)
    # Circular target card, real beam dump and concentric graduations.
    for r in (0.2, 0.4, 0.6, 0.8):
        ring((-10.0, 76.498, 15.2), r, 0.0038, rail_mat)
    for r in (0.965, 1.132, 1.427, 1.54):
        ring((-10.0, 76.697, 15.2), r, 0.011, al)
    for y in (76.801, 76.986, 78.284, 78.511, 78.72):
        ring((-10.0, y, 15.2), 1.595, 0.036, rail_mat)
    for i in range(4):
        a = pi / 2 * i + pi / 4
        bolt((-10.0 + 1.32 * cos(a), 76.68, 15.2 + 1.32 * sin(a)), 0.114, X)
    # Fibre launch. Black threaded tube with annular retaining nut and a strain relief.
    for r in (0.84, 0.91, 1.13, 1.4):
        ring((10, 59.975, 15.2), r, 0.025, rail_mat)
    for j in range(13):
        ring((10.0, 60.34 + j * 0.078, 15.2), 1.5, 0.021, steel2)
    for j in range(5):
        ring((10.0, 66.27 + j * 0.29, 15.2), 1.51, 0.054, rail_mat)
    cyl((10, 67.94, 15.2), 0.57, 0.86, steel2, X)
    knurl(10, 68.394, 15.2, 0.512, 0.488, black, X, 27)
    cyl((10, 69.24, 15.2), 0.261, 1.34, rubber, X)
    wire(
        [
            (10, 69.21, 15.2),
            (10.05, 73.69, 15.07),
            (11.0, 78.0, 13.08),
            (13.45, 82.8, 8.24),
            (14.54, 83.3, 2.69),
            (12.11, 85.3, 0.21),
            (7.0, 87.3, 0.158),
            (1.0, 92.0, 0.158),
            (-1.0, 96.0, 0.16),
            (-1.0, 98.0, 1.1),
        ],
        0.138,
        amber,
    )
    for i, code in enumerate(("A", "B")):
        x, y = [(10.21, 38.71), (-9.79, 38.29)][i]
        ring((x, y, 12.72), 2.486, 0.012, steel2, zero)
        txt("M" + code, (x, y - 2.50, 12.86), 0.282, paper, X, True)


def fittings(rig):
    {"S11": indicator, "S26": scale, "S05": mirror_controls, "S01": optical_line}[rig.key](rig)
