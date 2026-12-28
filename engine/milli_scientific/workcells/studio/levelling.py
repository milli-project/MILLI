"""S30: MILLI levelling fixture with a CPA224S envelope.
All drawing planes follow the recorded chassis or individual rotating feet.
213 x 342 x 340. 232 mm clear chamber. Ø80 is an inscribed circle.
"""

from math import sin, cos, pi, radians, atan2, hypot
import numpy as np
from mathutils import Matrix, Vector
from .atelier import (
    mat,
    grain_stone,
    ivory,
    paper,
    void,
    rubber,
    steel,
    al,
    b,
    cable,
    led,
    black,
    coal,
)
from .surfaces import (
    matte,
    jet,
    hard,
    nickel,
    silver,
    oxide,
    steelblue,
    bronze,
    peach,
    leaf,
    azure,
    sea,
    ivor,
    ceram,
    alloy,
    lacquer,
    crystal,
    resin,
)
from .balance import mould, milky, ebony, baize, dark, jade
from .machining import Plane, UNIT, recolor, pos, face, radius, hideone, regular
from .tooling import plate, serial, thread
from .finishing import relief
from .edition import show

stone = grain_stone(
    "Black granite / isolation platform",
    ["12171A", "202528", "303537", "383E41", "666C69", "9B9D97"],
    16.2,
    0.324,
)
relief(stone, 13.23, 0.00069, 0.051, (1.11, 1.389, 1.28))
cream = lacquer("Analytical / light grey", "E6E6DE", 0.061, 0.328)
warm = lacquer("Analytical / base", "C9C7BE", 0.042, 0.389)
ivry = lacquer("Analytical / tray", "F0F0EC", 0.093, 0.329)
sealed = mat("Door runner / graphite", "454849", 0.149, 0.382, 28)
brushed = alloy("Weighing chamber / stainless", "C2C6C3", 0.328, 0, 0.393)
ring = alloy("Weighing pan / rolled edge", "E3E3DC", 0.214, 0, 0.38)
steelpan = alloy("Weighing pan / honed", "D8D9D3", 0.306, 1, 0.494)
windscreen = crystal("Draft shield / low iron", "F5FCFC", 1.0, 0, 1.507, 0.028)
edge = crystal("Draft shield / ground edge", "B2D3CD", 0.864, 0.01, 1.506, 0.107)
lcd = mat("Blue transmissive panel / on", "2D71C0", 0.031, 0.391, 4, 0.414)
sleeping = mat("LCD / inactive segments", "316EBA", 0, 0.417, 0, 0.307)
segment = mat("LCD / active segments", "142F47", 0.047, 0.337, 0, 0.014)
gloss = crystal("Panel / hard coated", "F1F9FE", 0.982, 0, 1.313, 0.076)
blackprint = mat("Film / grey ink", "484D51", 0, 0.411, 0)
label = mat("Film / soft white", "F2F1E9", 0.053, 0.429, 17)
teflon = mat("Cushion / natural PTFE", "E3E3DB", 0.019, 0.459, 44)
fluted = mat("Level wheel / PA", "292E31", 0.079, 0.369, 52)
glass = crystal("Bullseye / borosilicate", "F1FBF1", 1.0, 0.0, 1.466, 0.046)
pool = mat("Vial / yellow green liquid", "B1CB46", 0.083, 0.311, 18, 0.135)
ray = mat("Spirit / optical rim", "324717", 0.149, 0.208, 0)
oil = crystal("Liquid / meniscus", "F1F8AB", 0.739, 0.046, 1.34, 0.081)
lightair = mat("Spirit / air cavity", "F1F1C7", 0.086, 0.213, 0, 0.233)
seal = mat("Vial / blue black ring", "152219", 0.054, 0.384, 0)
moss = lacquer("Dry box / smoke", "354E4A", 0.152, 0.301)
silica = mat("Adsorbent / ceramic", "EFEBE1", 0.032, 0.487, 49)
jar = crystal("Dry box / glass", "F2FAF5", 1, 0.024, 1.48, 0.113)


def antireflection(m, k):
    tree = m.node_tree
    bs = tree.nodes.get("Principled BSDF")
    bs.inputs["Coat Weight"].default_value = 0.015
    out = tree.nodes.get("Material Output").inputs[0]
    original = out.links[0].from_socket
    clear = tree.nodes.new("ShaderNodeBsdfTransparent")
    mix = tree.nodes.new("ShaderNodeMixShader")
    mix.inputs[0].default_value = k
    tree.links.new(original, mix.inputs[1])
    tree.links.new(clear.outputs[0], mix.inputs[2])
    tree.links.new(mix.outputs[0], out)


antireflection(gloss, 0.68)
antireflection(glass, 0.418)
antireflection(windscreen, 0.187)


def R(r, k):
    return Matrix(r.poses[0, r.nodes[k][0], 3:].reshape(3, 3).tolist())


def plane(r, k, side="top"):
    return Plane(r, k, axes=R(r, k) @ UNIT[side])


def reference(r, owner="balance"):
    a = R(r, "balance")
    origin = Vector(pos(r, "balance")) - a @ Vector((168.0, 0.0, 47.0))
    return Plane(r, owner, origin=origin, axes=a @ UNIT["top"])


def granite(r):
    recolor(r, "stone", stone)
    radius(r, "stone", 1.884, 6)
    for i in (-1, 1):
        for j in (-1, 1):
            k = f"isolator{i}{j}"
            recolor(r, k, rubber)
            radius(r, k, 0.882)
            q = Plane(r, k)
            q.sleeve(0, 0, 1.56, 13.762, 14.593, 2.424, steelblue, 0.339)
            q.sleeve(0, 0, -0.326, 13.848, 14.066, 0.573, matte, 0.086)
    q = face(r, "stone", "front")
    plate(
        q,
        -91.74,
        0,
        0.071,
        111.18,
        14.861,
        "M I L L I    /    MASS",
        "LEVELLING    •    30",
        matte,
        paper,
    )
    serial(q, 93.12, 0, 0.066, 88.289, 14.42, "S 30    /    GRANITE    22")
    p = face(r, "stone")
    for j in (-1, 1):
        a = p.shift(147.07 * j, 171.9, 0, 90)
        plate(a, 0, 0, 0.024, 62, 12.761, "V I B R A T I O N", None, steelblue, ivor, False)


def deck(r):
    # The broad phase box is closed. A stepped console and recessed vial leave
    # a real optical path in the manufactured housing. No screen on top of a wall.
    for k in (
        "balance",
        "console",
        "display",
        "bench",
        "spine",
        "back",
        "top",
        "seat",
        "pan",
        "left/nose",
        "right/nose",
    ):
        hideone(r, k)
    p = reference(r)
    for data, m, w in [
        (
            [
                (17.28, 194.33, 303.3, 12.084, 0, 155.12),
                (19.51, 199.7, 315.64, 12.74, 0, 152.71),
                (22.31, 201.624, 316.7, 12.06, 0, 152.81),
            ],
            sealed,
            0.431,
        ),
        (
            [
                (19.57, 202.61, 315.0, 12.0, 0, 153.78),
                (22.51, 209.99, 321.5, 12.88, 0, 152.76),
                (30.221, 212.347, 322.386, 12.82, 0, 152.791),
            ],
            warm,
            0.61,
        ),
        (
            [(30.21, 211.71, 278.0, 10.61, 0, 172.0), (31.35, 211.82, 278.162, 10.74, 0, 172.0)],
            sealed,
            0.211,
        ),
        (
            [
                (31.25, 212.982, 280.7, 10.731, 0, 172.211),
                (54.491, 213.0, 274.8, 10.411, 0, 175.218),
                (57.33, 212.382, 273.7, 10.287, 0, 175.472),
            ],
            cream,
            0.64,
        ),
        (
            [
                (51.337, 212.78, 262.3, 10.3, 0, 181.181),
                (56.887, 212.717, 260.667, 10.866, 0, 181.817),
                (71.57, 210.312, 238.4, 9.137, 0, 192.733),
                (74.43, 209.237, 218.1, 8.472, 0, 202.784),
            ],
            cream,
            1.133,
        ),
        (
            [
                (73.78, 208.132, 216.82, 8.61, 0, 203.577),
                (76.173, 208.147, 216.864, 8.62, 0, 203.57),
            ],
            sealed,
            0.271,
        ),
        (
            [
                (75.014, 209.713, 216.93, 8.613, 0, 203.47),
                (80.942, 208.81, 213.734, 8.631, 0, 204.692),
                (82.5, 206.87, 211.972, 8.739, 0, 205.125),
            ],
            ivry,
            0.56,
        ),
    ]:
        mould(p, data, m, w)
    # Raised wings behind the two independent adjustment feet.
    for j in (-1, 1):
        q = p.shift(j * 86.21, 21.92)
        mould(
            q,
            [
                (17.914, 32.921, 37.883, 6.91, 0, 0),
                (20.618, 35.31, 43.171, 7.69, 0, 0.616),
                (30.221, 36.071, 49.311, 8.263, 0, 2.361),
            ],
            cream,
            0.64,
        )
        u = p.shift(j * 106.342, 238.0, 42.254, bank=90 * j)
        u.box(0, 0, 0, 20.519, 88.833, 0.616, warm, 0.289)
        for i in range(15):
            u.box(-0.613, -38.11 + 5.446 * i, 0.381, 15.44, 1.238, 0.289, sealed, 0.129)
        u = p.shift(j * 106.338, 129.7, 45.534, bank=j * 90)
        plate(
            u.shift(a=90 * j),
            0,
            0,
            0.116,
            62.062,
            18.183,
            "A N A L Y T I C A L" if j > 0 else "M I L L I    /    3 0",
            "M I L L I   /   220    g" if j > 0 else "TYPE  A 220     •     d = 0.1 mg",
            label,
            blackprint,
            False,
        )
    # Service joint and casting relief. Vial sits in front of the rising shoulder.
    q = p.shift(0, 62.508, 64.2285, tilt=33.659)
    q.line(-89.371, 8.251, 89.371, 8.251, 0.073, 0.324, warm)
    q.box(58.229, 0.4, 0.121, 64.2, 12.148, 0.412, ivry, 0.199)
    q.box(33.423, 0.4, 0.369, 9.384, 8.197, 0.192, peach, 0.093)
    q.label("30", 33.423, 0.384, 0.499, 5.691, cream, True)
    q.label("ANALYTICAL    /    220", 63.616, 0.473, 0.393, 4.571, blackprint, True, fit=45.782)
    # Fine membrane seal along the sloping casting.
    for i in (-1, 1):
        q.line(i * 94.69, -8.83, i * 94.69, 8.418, 0.082, 0.312, warm)
    q.label("L E V E L", -40.0, 2.12, 0.117, 3.287, blackprint, True)
    q.strokes(
        [
            (-40.0, -0.29, -40.0, -5.63, 0.318),
            (-40.0, -5.63, -41.33, -4.313, 0.316),
            (-40.0, -5.63, -38.67, -4.313, 0.318),
        ],
        0.133,
        blackprint,
    )
    p.box(0, 204.311, 82.331, 202.353, 204.143, 0.741, brushed, 0.341)
    p.box(0, 182.961, 82.74, 190.477, 157.823, 0.58, brushed, 0.27)
    p.line(-92.265, 110.241, 92.265, 110.241, 83.087, 0.312, oxide)
    for u in (-89.531, 89.531):
        for v in (111.99, 249.11):
            p.bolt(u, v, 83.11, 2.016, oxide, 0.192, "cross")
    # Sloped central console. The two drive flats have room on its sides.
    q = reference(r, "console")
    mould(
        q,
        [
            (16.49, 94.943, 72.933, 10.4, 0, 9.544),
            (19.662, 103.78, 79.113, 10.41, 0, 11.6),
            (30.213, 105.271, 82.738, 10.652, 0, 13.537),
        ],
        warm,
        0.791,
    )
    mould(
        q,
        [(30.162, 105.047, 82.731, 10.721, 0, 13.478), (31.17, 105.287, 82.731, 10.73, 0, 13.478)],
        sealed,
        0.234,
    )
    mould(
        q,
        [
            (31.08, 105.47, 82.731, 10.697, 0, 13.478),
            (41.84, 104.97, 82.45, 10.163, 0, 13.171),
            (44.437, 104.24, 81.78, 10.111, 0, 13.11),
        ],
        cream,
        0.778,
    )
    q = q.shift(0, 3.141, 48.046, tilt=11.76)
    mould(
        q,
        [
            (-8.51, 104.688, 60.541, 8.92, 0, 0.318),
            (-1.543, 105.437, 65.647, 8.974, 0, 0.721),
            (2.071, 104.476, 65.531, 9.341, 0, 0.797),
        ],
        cream,
        0.816,
    )
    # Rear display-to-vial land. This slope terminates below the bubble.
    p.box(0, 38.912, 47.66, 105.234, 27.593, 13.517, cream, 2.748)
    p.box(0, 44.3, 55.331, 107.04, 25.261, 3.264, cream, 1.066)


def panel(r):
    q = reference(r, "display").shift(0, 3.141, 48.046, tilt=11.76)
    # Page 16: paired TARE, function, clear and calibration keys.
    mould(
        q,
        [(1.98, 101.411, 62.161, 8.008, 0, 1.121), (2.744, 99.843, 60.932, 7.742, 0, 1.131)],
        warm,
        0.164,
    )
    q.box(0, 1.7, 2.857, 98.224, 59.707, 0.321, label, 0.152)
    q.box(0, 3.71, 3.088, 77.457, 30.51, 0.267, blackprint, 0.131)
    q.box(0, 3.71, 3.201, 75.122, 28.977, 0.161, lcd, 0.071)
    q.box(0, 3.71, 3.574, 76.054, 29.572, 0.488, gloss, 0.229)
    q.label("Max 220 g      d = 0.1 mg", -23.31, 24.131, 3.061, 3.31, blackprint, False, fit=41.02)
    q.label("M I L L I", 30.947, 24.246, 3.065, 3.911, blackprint, True)
    q.line(15.939, 24.181, 19.443, 24.181, 3.074, 1.443, peach)
    q.label("S 30", 3.348, 24.131, 3.072, 2.984, blackprint, True)
    # Inhibit the mass reading during levelling. No fictitious mass measurement.
    off = []
    on = []
    for i in range(6):
        x = -25.47 + i * 9.254
        for y in (-7.12, 0.0, 7.12):
            (on if y == 0 else off).append((x - 2.901, 4.821 + y, x + 2.901, 4.821 + y, 0.869))
        for v in (-1, 1):
            for a in (-1, 1):
                off.append(
                    (x - 3.49 * v, 4.823 + 0.623 * a, x - 3.49 * v, 4.823 + 6.646 * a, 0.913)
                )
        q.disc(x + 4.462, -2.1, 3.303, 0.473, 0.038, sleeping, 0.016, n=24)
    q.strokes(off, 3.303, sleeping)
    q.strokes(on, 3.303, segment)
    q.label("g", 31.381, 5.054, 3.311, 6.711, sleeping, True)
    q.label("CAL", 26.203, -6.711, 3.322, 2.812, sleeping, True)
    q.label("iso", 16.244, -6.711, 3.322, 2.812, sleeping)
    q.label("NET", 6.111, -6.711, 3.322, 2.812, sleeping)
    q.label("STANDBY", -22.15, -6.642, 3.324, 2.924, segment, True)
    q.sleeve(-32.63, 9.691, 3.31, 1.181, 1.491, 0.037, segment, 0.016, n=30)
    for i in (-1, 1):
        x = i * 43.527
        q.disc(x, 0.031, 3.08, 4.594, 0.127, warm, 0.06)
        q.disc(x, 0.031, 3.238, 4.211, 0.379, ivry, 0.183)
        q.line(x - 2.232, 0.941, x + 2.266, 0.941, 3.471, 0.529, peach)
        q.label("TARE", x, -0.803, 3.48, 2.073, blackprint, True)
    for j, t in enumerate(["", "CF", "CAL", "F", ""]):
        x = (j - 2) * 14.702
        q.disc(x, -19.14, 3.108, 4.869, 0.186, warm, 0.083)
        q.disc(x, -19.14, 3.316, 4.471, 0.411, ivry, 0.193)
        if t:
            q.label(t, x, -19.14, 3.567, 2.711, blackprint, True)
        elif not j:
            q.sleeve(
                x, -19.14, 3.576, 1.614, 1.994, 0.086, blackprint, 0.036, n=32, a=116, span=308
            )
            q.line(x, -16.918, x, -19.19, 3.611, 0.39, blackprint)
        else:
            q.box(x, -19.14, 3.556, 4.16, 2.451, 0.091, blackprint, 0.043)
            q.box(x, -17.649, 3.614, 3.216, 1.973, 0.083, blackprint, 0.04)
            q.box(x, -17.582, 3.701, 2.716, 1.453, 0.081, label, 0.036)
            q.box(x, -20.644, 3.617, 3.211, 1.774, 0.087, blackprint, 0.038)
            q.box(x, -20.551, 3.7, 2.697, 1.341, 0.078, label, 0.036)
            q.disc(x + 1.514, -18.876, 3.655, 0.198, 0.077, ivry, 0.033, n=12)
    # The membrane is below the optical bullseye and follows the case tilt.


def glasshouse(r):
    for k in ["guard/1", "guard/-1", "guard/face"]:
        recolor(r, k, windscreen)
        radius(r, k, 0.31, 3)
    p = reference(r, "back")
    p.box(0, 277.541, 86.7, 200.436, 67.83, 8.584, cream, 2.671)
    p.box(0, 307.23, 205.45, 67.214, 13.413, 249.55, warm, 2.684)
    p.box(0, 297.43, 205.45, 58.694, 8.883, 249.55, cream, 2.071)
    p.box(0, 276.031, 205.45, 44.573, 37.06, 249.823, cream, 3.118)
    p.box(0, 259.238, 205.463, 194.321, 1.981, 246.773, windscreen, 0.281)
    p.box(0, 256.842, 205.413, 39.921, 5.736, 249.522, ivry, 2.495)
    for i in (-1, 1):
        p.box(i * 19.472, 254.119, 205.413, 0.462, 0.581, 245.116, warm, 0.223)
        p.box(i * 97.41, 258.68, 205.466, 1.898, 2.338, 246.49, edge, 0.491)
    p = reference(r, "spine")
    mould(
        p,
        [
            (19.93, 129.011, 29.342, 5.721, 0, 298.006),
            (23.492, 138.919, 30.571, 5.821, 0, 298.02),
            (78.134, 138.787, 30.381, 5.867, 0, 298.18),
            (84.11, 127.467, 26.724, 5.74, 0, 299.51),
        ],
        warm,
        0.611,
    )
    q = p.shift(0, 313.28, 52.19, a=180, tilt=90)
    q.box(0, 0, 0.264, 122.31, 38.612, 1.167, cream, 0.556)
    q.bolts(55.878, 15.712, 1.661, 0.919, m=hard, raised=0.273, drive="cross")
    q.box(-17, 1.381, 1.406, 41.831, 16.441, 1.661, steelblue, 0.793)
    q.box(-17, 1.381, 2.479, 37.14, 13.843, 1.517, matte, 0.74)
    for i in (-1, 1):
        q.bolt(-17 + i * 16.74, 1.381, 3.253, 1.183, hard, 0.32, "slot")
    for v, count in [(1.733, 13), (-1.731, 12)]:
        for j in range(count):
            x = (j - (count - 1) * 0.5) * 2.126 - 17
            q.disc(x, 1.381 + v, 3.319, 0.557, 0.393, bronze, 0.189, n=16)
    q.label("DATA", -17, -11.423, 0.886, 3.851, blackprint, True)
    q.disc(26.21, 0.432, 1.626, 5.767, 2.001, fluted, 0.869)
    q.disc(26.21, 0.432, 2.911, 4.386, 1.43, hard, 0.231)
    q.disc(26.21, 0.432, 3.694, 3.119, 0.229, void, 0.082)
    q.disc(26.21, 0.432, 3.784, 0.976, 0.436, nickel, 0.16)
    q.label("DC", 26.21, -11.423, 0.892, 3.832, blackprint, True)
    # Mount the low-voltage supply below the glass. A short service loop accommodates
    # the sub-mm body tilt without hiding the three contact points.
    p = reference(r, "top")
    p.box(0, 189.32, 331.416, 187.488, 152.281, 2.832, windscreen, 0.44)
    p.box(0, 113.608, 331.416, 184.769, 1.187, 2.293, edge, 0.318)
    p.box(0, 282.872, 335.02, 202.838, 61.707, 9.948, cream, 2.572)
    p.box(0, 252.893, 332.178, 187.961, 8.427, 4.328, ivry, 1.882)
    p.box(0, 142.911, 333.191, 55.216, 9.668, 1.031, warm, 0.487)
    p.box(0, 142.911, 334.187, 52.213, 8.932, 1.572, cream, 0.563)
    for u in (-23.141, 23.141):
        p.disc(u, 142.911, 333.891, 3.141, 3.081, ivry, 0.486, n=40)
    for i in range(-2, 3):
        p.box(0, 142.911 + 1.61 * i, 339.936, 45.331, 0.677, 0.127, warm, 0.055)
    p.box(0, 142.911, 337.177, 61.461, 12.387, 5.631, ivry, 2.497)
    for j in (-1, 1):
        p.box(j * 95.88, 216.872, 334.972, 11.241, 193.867, 10.057, cream, 1.717)
        p.box(j * 90.522, 187.122, 332.614, 1.896, 128.327, 3.611, sealed, 0.432)
        p.box(j * 94.483, 192.866, 339.672, 5.321, 137.473, 0.667, warm, 0.29)
        p.bolt(j * 94.681, 299.37, 339.983, 1.879, oxide, 0.226, "cross")
        for x in (121.62, 258.38):
            p.disc(j * 97.031, x, 328.918, 2.751, 2.612, cream, 0.544)
        p.box(j * 99.932, 212.99, 86.211, 9.21, 188.943, 8.262, cream, 2.754)
        p.box(j * 97.628, 191.073, 89.732, 4.981, 145.264, 2.221, steelblue, 0.571)
        p.box(j * 95.214, 191.337, 90.869, 2.249, 142.417, 1.831, ivry, 0.411)
        k = f"corner/{j}"
        recolor(r, k, edge)
        radius(r, k, 0.54)
        k = f"pull/{j}"
        recolor(r, k, windscreen)
        radius(r, k, 1.232)
        a = reference(r, k)
        # Broad lower backing on the MILLI guard, a vertical finger tab on it.
        a.box(j * 100.88, 148.941, 182.914, 1.97, 9.436, 40.841, warm, 0.762)
        for sign in (-1, 1):
            h0 = a.shift(j * 106.323, 148.914, 183.111 + sign * 17.246, bank=90 * j)
            h0.bolt(0, 0, 0.096, 1.762, hard, 0.226, "slot")
        a.box(j * 103.819, 148.914, 183.111, 5.137, 10.761, 51.44, cream, 2.449)
        a.box(j * 105.991, 148.914, 183.111, 0.931, 8.823, 43.576, ivry, 0.416)
        for h in range(8):
            a.box(j * 106.338, 148.994, 170.972 + 3.474 * h, 0.302, 6.629, 0.754, warm, 0.137)
    p.box(0, 118.162, 87.523, 203.349, 7.311, 9.411, cream, 2.099)
    p.box(0, 121.15, 90.33, 192.487, 2.953, 5.299, warm, 1.165)
    p.box(0, 116.293, 87.713, 184.378, 6.166, 2.137, ivry, 0.981)


def profile(p, m, r, steps, label, curve=4.2, tag=False):
    # Smooth three-sided pressing, strictly convex (h+h''>0). The planar
    # weighing face has three true tangencies to an 80 mm inscribed circle.
    n = 360
    v = []
    f = []
    a = np.arange(n) * (2 * pi / n)
    phi = 3 * (a + pi / 2)
    step = 2 * pi / n
    for j, (z, delta) in enumerate(steps):
        h = r + delta + curve * (1 - np.cos(phi))
        # Intersect adjacent tangents. The planar mesh, not merely its ideal curve, preserves the inscribed circle.
        deriv = (np.roll(h, -1) - cos(step) * h) / sin(step)
        u = h * np.cos(a) - deriv * np.sin(a)
        w = h * np.sin(a) + deriv * np.cos(a)
        v.extend(np.array([u, w, z * np.ones(n)]).T * 0.1)
        if j:
            for i in range(n):
                q = (i + 1) % n
                f.append((n * (j - 1) + i, n * (j - 1) + q, n * j + q, n * j + i))
    f.extend([tuple(reversed(range(n))), tuple(range(len(v) - n, len(v)))])
    o = p.attach(regular(label, v, f, m, 0, True), label)
    if tag:
        o["weighing_surface"] = True
        o["face_vertices"] = n
    return o


def pan(r):
    p = reference(r, "seat").shift(0, 190.0)
    profile(
        p,
        silver,
        46.8,
        [(82.96, 0), (83.28, 1.61), (84.46, 2.19), (86.294, 2.12), (87.38, 1.12), (87.74, 0)],
        "Lower spill trap",
        4.31,
    )
    profile(
        p,
        ring,
        46.8,
        [(87.71, 0), (87.811, 0.24), (88.34, 0.06), (88.481, -0.774)],
        "Polished bezel",
        4.31,
    )
    profile(p, sealed, 43.91, [(88.43, 0), (88.63, 0.316), (89.011, 0.126)], "Labyrinth", 4.31)
    recolor(r, "mount", hard)
    radius(r, "mount", 0.34)
    p = reference(r, "mount").shift(0, 190.0)
    p.sleeve(0, 0, 92.923, 12.891, 26.14, 1.311, oxide, 0.312)
    p = reference(r, "pan").shift(0, 190.0)
    profile(
        p,
        ring,
        40.0,
        [
            (93.49, -1.71),
            (94.06, -0.041),
            (95.97, 0.772),
            (96.32, 1.09),
            (97.27, 1.06),
            (97.72, 0.624),
        ],
        "Drawn rim",
    )
    profile(
        p,
        steelpan,
        40.0,
        [(97.62, 0.63), (97.892, 0.32), (98.0, 0)],
        "Weighing face · 80 inscribed",
        4.2,
        True,
    )
    p = reference(r, "bench")
    p.box(0, 181.91, 82.923, 185.558, 149.065, 0.199, brushed, 0.074)
    p.box(0, 119.811, 87.99, 168.912, 4.994, 1.113, warm, 0.541)


def feet(r):
    recolor(r, "back/toe", rubber)
    recolor(r, "back/land", matte)
    radius(r, "back/land", 0.984, 4)
    p = reference(r, "back/land").shift(0, 282.0)
    p.sleeve(0, 0, 10.391, 5.66, 10.762, 3.178, steelblue, 0.499)
    p.sleeve(0, 0, 18.941, 10.66, 14.617, 2.384, warm, 0.541)
    p.sleeve(0, 0, 9.99, 5.418, 7.377, 2.93, hard, 0.549)
    a = R(r, "balance")
    for j, n in enumerate(("left", "right")):
        side = 2 * j - 1
        for k, m, edge0 in [
            ("handle", jade if j == 0 else sea, 0.996),
            ("rim", fluted, 0.521),
            ("stub", nickel, 0.18),
            ("threads", hard, 0.187),
            ("toe", rubber, 0),
        ]:
            full = n + "/" + k
            recolor(r, full, m)
            if edge0:
                radius(r, full, edge0, 4)
        # Recent foot models use a ring of convex sectors around a real
        # through bore. Rounding each seam would cut gaps into the bearing.
        boss = n + "/bearing"
        if boss in r.byname:
            recolor(r, boss, steelblue)
            radius(r, boss, .667, 4)
        else:
            sectors = sorted(k for k in r.byname if k.startswith(boss + "/"))
            # Match expanded.level.BEARING_SECTORS, including the last sector.
            if sectors != [f"{boss}/{i:02}" for i in range(64)]:
                raise ValueError(f"Incomplete bearing in {n} foot")
            for key in sectors:
                recolor(r, key, steelblue)
            boss = sectors[0]
        q = reference(r, boss).shift(86 * side, 0)
        q.sleeve(0, 0, 23.943, 11.81, 13.827, 12.873, cream, 0.697)
        q.sleeve(0, 0, 30.023, 5.231, 13.937, 2.798, steelblue, 0.397)
        q.sleeve(0, 0, 31.123, 5.345, 12.794, 0.921, nickel, 0.26)
        q.sleeve(0, 0, 17.426, 5.207, 12.264, 2.337, warm, 0.43)
        q.sleeve(0, 0, 16.359, 5.246, 8.143, 1.413, bronze, 0.26)
        q.sleeve(0, 0, 28.724, 13.661, 13.937, 1.421, oxide, 0.131)
        q = q.shift(0, -13.836, 23.192, tilt=90)
        q.box(0, 0.61, -0.231, 7.391, 9.961, 0.599, cream, 0.237)
        q.strokes(
            [
                (-1.721, 3.791, 1.719, 3.791, 0.413),
                (-1.72, 3.791, 0, 5.037, 0.421),
                (1.719, 3.791, 0, 5.037, 0.421),
            ],
            0.113,
            jet,
        )
        q.label("R" if j else "L", 0, -0.492, 0.127, 5.611, blackprint, True)
        # The screw translates in the bearing. The clamping head rotates in place.
        p = Plane(r, n + "/threads", axes=a @ UNIT["top"])
        thread(p, 0, 0, -2.814, 5.119, 5.594, 1.50, nickel, 0.342)
        p.disc(0, 0, 3.026, 4.44, 1.511, hard, 0.18)
        p.disc(0, 0, -2.902, 4.873, 1.671, steelblue, 0.193)
        p.sleeve(0, 0, -3.643, 2.734, 6.214, 1.498, oxide, 0.278)
        f = Plane(r, n + "/toe", axes=a @ UNIT["top"])
        f.sleeve(0, 0, 2.262, 3.416, 6.065, 1.149, fluted, 0.31)
        p = plane(r, n + "/rim")
        p.grip(0, 0, 0, 15.071, 3.728, sealed, 83, 0.251)
        p.sleeve(0, 0, -2.133, 14.66, 14.938, 0.334, nickel, 0.115)
        p.sleeve(0, 0, 2.486, 9.563, 14.763, 0.268, steelblue, 0.12)
        p.graduation(0, 0, 2.681, 14.51, 36, 90, 360, 9, 3, (0.841, 1.158, 1.711), 0.13, ivry)
        p = plane(r, n + "/handle")
        p.box(0, 0, 12.522, 15.281, 15.281, 0.263, fluted, 0.123)
        p.label("R" if j else "L", 0, 0.394, 12.679, 7.17, paper, True)
        p.label("1.5", 0, -4.957, 12.687, 2.684, ivory, True)
        p.strokes(
            [
                (-4.356, 4.777, 4.016, 4.777, 0.527),
                (-4.293, 4.777, -3.128, 5.892, 0.521),
                (-4.293, 4.777, -3.128, 3.642, 0.521),
            ],
            12.701,
            peach,
        )
        f = plane(r, n + "/handle", "front")
        tag = f.line(0, -10.37, 0, 2.412, 9.037, 0.618, peach)
        tag["foot_mark"] = j
        p.label("−", -5.312, 0.473, 12.682, 3.061, paper)
        p.label("+", 5.491, 0.407, 12.678, 3.432, paper, True)
        # Orange witness carried by the rotating shaft, fixed reference opposite.
        p = plane(r, n + "/rim")
        p.line(0, -14.447, 0, -10.353, 2.723, 0.401, peach)


def vial(r):
    # The meniscus, its optical rim and the bullseye are on separate bodies.
    for k in ("window", "vial", "meniscus"):
        hideone(r, k)
    for k in r.byname:
        if k.startswith("bullseye/"):
            hideone(r, k)
    p = reference(r, "vial").shift(-40, 40, 59)
    p.sleeve(0, 0, -1.717, 8.074, 12.5, 5.327, oxide, 0.651)
    p.sleeve(0, 0, -0.971, 7.431, 11.962, 3.762, matte, 0.33)
    p.sleeve(0, 0, 0.806, 10.87, 12.637, 0.886, nickel, 0.263)
    p.sleeve(0, 0, 0.786, 8.148, 11.137, 0.771, hard, 0.143)
    p.sleeve(0, 0, 0.229, 7.171, 8.261, 0.529, seal, 0.156)
    p.disc(0, 0, -1.293, 8.077, 2.278, pool, 0.327, n=120)
    p.sleeve(0, 0, -0.114, 6.641, 7.133, 0.531, leaf, 0.117)
    q = reference(r, "window").shift(-40, 40, 59)
    q.disc(0, 0, 1.213, 10.896, 1.349, glass, 0.342, n=112)
    k = q.sleeve(0, 0, 1.994, 3.40, 3.60, 0.091, seal, 0.027, n=128)
    k["spirit_centre"] = 1
    q.sleeve(0, 0, 1.994, 6.761, 6.927, 0.083, seal, 0.031, n=112)
    for i in range(4):
        a = q.shift(a=i * 90)
        a.line(4.82, 0, 6.63, 0, 2.049, 0.146, seal)
    q.sleeve(0, 0, 1.57, 10.542, 11.61, 1.067, steelblue, 0.318, n=96)
    q.sleeve(0, 0, 1.841, 10.42, 11.334, 0.524, hard, 0.179, n=96)
    q.sleeve(0, 0, 1.412, 11.511, 12.583, 0.741, oxide, 0.269, n=112)
    for j in (-1, 1):
        q.box(j * 11.932, 0, 1.814, 0.739, 0.721, 0.132, jet, 0.061)
    p = Plane(r, "meniscus", axes=R(r, "balance") @ UNIT["top"])
    tag = p.disc(0, 0, -0.137, 2.133, 0.244, lightair, 0.115, n=96)
    tag["spirit_air"] = 1
    p.sleeve(0, 0, -0.077, 1.949, 2.2, 0.318, ray, 0.128, n=104)
    # Convex lens inside the sealed vial. Maximum height is kept below its cover.
    p.lathe(
        0,
        0,
        0,
        [
            (0.017, -0.094),
            (1.88, -0.094),
            (2.107, -0.071),
            (2.16, 0.008),
            (2.12, 0.071),
            (2.024, 0.124),
            (1.849, 0.149),
            (1.512, 0.173),
            (0.947, 0.191),
            (0.031, 0.202),
        ],
        oil,
        n=132,
    )
    p.sleeve(0, 0, 0.011, 2.123, 2.186, 0.123, seal, 0.046, n=100)
    p.sleeve(0, 0, 0.218, 2.036, 2.078, 0.038, oil, 0.013, a=15, span=92, n=33)


def supply(r):
    # Low voltage battery supply behind the guard. The plug tracks the case.
    a = reference(r, "spine").shift(0, 313.28, 52.19, a=180, tilt=90).shift(26.21, 0.432)
    a.disc(0, 0, 8.331, 4.894, 11.89, fluted, 1.111)
    for w in (5.332, 7.113, 8.894, 10.675):
        a.sleeve(0, 0, w, 4.818, 5.024, 0.926, rubber, 0.096, n=36)
    a.disc(0, 0, 16.821, 3.42, 8.773, rubber, 1.16)
    for w in (14.65, 16.23, 17.81, 19.39):
        a.sleeve(0, 0, w, 3.273, 3.69, 0.711, fluted, 0.097, n=36)
    # The strain relief overlaps the cable tail. No taut line across the load cells.
    p = Plane(r, None, "top", (789.0, 4.0, 0.0))
    for j in (-1, 1):
        for k in (-1, 1):
            p.disc(j * 48.3, k * 39.28, 2.137, 6.391, 4.274, rubber, 0.782)
    mould(
        p,
        [
            (4.2, 121.0, 99.0, 8.33, 0, 0),
            (7.0, 126.0, 103.0, 8.741, 0, 0),
            (23.21, 126.0, 103.0, 8.741, 0, 0),
        ],
        fluted,
        0.834,
    )
    p.box(0, 0, 23.68, 125.892, 102.83, 1.111, steelblue, 0.548)
    mould(
        p,
        [
            (24.2, 126.0, 103.0, 8.741, 0, 0),
            (65.1, 125.439, 102.394, 8.641, 0, 0),
            (68.221, 120.774, 98.11, 6.174, 0, 0),
        ],
        fluted,
        0.879,
    )
    p.bolts(52.0, 42.0, 2.346, 68.263, m=oxide, raised=0.356)
    plate(
        p,
        0,
        13.37,
        68.257,
        88.833,
        33.29,
        "DC      /      PACK",
        "M I L L I     •     BALANCE",
        matte,
        ivor,
        False,
    )
    for j in range(11):
        p.box((j - 5) * 6.147, -23.177, 68.211, 2.134, 18.372, 0.491, void, 0.178)
    q = p.shift(0, -51.548, 0, tilt=90)
    q.box(0, 45.881, 0.289, 109.437, 29.141, 0.841, matte, 0.396)
    q.disc(-21.32, 44.281, 2.113, 7.245, 3.691, oxide, 0.672)
    q.disc(-21.32, 44.281, 8.125, 5.44, 9.86, fluted, 0.491)
    q.disc(-21.32, 44.281, 15.475, 3.613, 8.416, rubber, 0.772)
    q.label("DC   OUT", -21.321, 55.31, 0.754, 4.227, ivry, True)
    q.disc(12.74, 44.292, 1.327, 2.462, 2.152, led, 0.811)
    q.box(32.631, 45.262, 1.411, 15.92, 19.21, 2.834, void, 1.141)
    q.box(32.631, 45.262, 3.08, 12.811, 16.321, 3.362, fluted, 1.48)
    q.line(32.63, 47.447, 32.63, 50.64, 4.792, 0.934, ivry)
    w = Plane(r, None, "xyz", (0, 0, 0))
    f = w.wire(
        [
            (650.02, 26.21, 80.622),
            (666.06, 26.21, 80.622),
            (681.15, 27.544, 77.86),
            (698.23, 35.06, 68.74),
            (704.58, 47.74, 44.15),
            (694.09, 43.77, 32.23),
            (691.71, 31.74, 35.37),
            (703.26, 25.32, 44.281),
            (721.123, 25.32, 44.281),
        ],
        1.697,
        cable,
        "DC feed",
    )
    f["supply_tail"] = 1


def desiccator(r):
    # Sealed drying jar on the far side of the plate.
    p = Plane(r, None, "top", (465.6, 411.7, 0.0), turn=7.15)
    p.disc(0, 0, 2.431, 59.491, 4.862, rubber, 1.671)
    p.disc(0, 0, 6.864, 62.44, 6.401, moss, 2.201)
    p.lathe(
        0,
        0,
        0,
        [
            (50.51, 8.147),
            (55.13, 8.147),
            (62.48, 22.37),
            (68.81, 64.31),
            (68.81, 68.51),
            (64.416, 68.51),
            (63.28, 63.043),
            (57.743, 21.631),
        ],
        jar,
        n=116,
        e=0.449,
    )
    p.disc(0, 0, 14.211, 54.617, 10.725, teflon, 1.982)
    rng = np.random.default_rng(3011)
    for j in range(86):
        a = 2 * pi * j / 86
        p.bead(
            55.141 * cos(a),
            55.141 * sin(a),
            20.112 + rng.uniform(-0.53, 0.53),
            1.967,
            sea if j % 7 == 0 else silica,
        )
    p.disc(0, 0, 21.451, 54.199, 6.439, ceram, 1.741)
    p.sleeve(0, 0, 28.475, 56.213, 60.91, 4.542, teflon, 0.711)
    p.disc(0, 0, 33.719, 59.511, 6.173, ceram, 2.172)
    for i in range(-4, 5):
        for j in range(-4, 5):
            if i * i + j * j < 23:
                p.disc(i * 11.47, j * 11.47, 36.817, 2.181, 0.076, sealed, 0.033, n=18)
    p.sleeve(0, 0, 67.331, 64.191, 77.34, 7.618, moss, 1.731, n=128)
    p.sleeve(0, 0, 71.883, 63.621, 77.316, 2.142, teflon, 0.771, n=128)
    p.sleeve(0, 0, 74.371, 63.419, 77.264, 4.813, moss, 1.631, n=128)
    p.lathe(
        0,
        0,
        0,
        [
            (66.151, 74.368),
            (70.17, 74.368),
            (66.471, 81.376),
            (59.884, 89.323),
            (48.611, 97.891),
            (37.474, 102.611),
            (24.663, 105.881),
            (9.487, 107.664),
            (8.522, 102.875),
            (22.39, 101.111),
            (35.013, 98.419),
            (47.882, 92.66),
            (57.147, 85.99),
        ],
        jar,
        n=128,
        e=0.261,
    )
    p.disc(0, 0, 109.163, 9.438, 11.141, moss, 1.711)
    p.disc(0, 0, 117.567, 15.341, 7.931, moss, 2.242)
    p.grip(0, 0, 117.77, 15.407, 4.469, sealed, 71, 0.277)
    p.disc(0, 0, 121.631, 10.276, 1.281, ivor, 0.427)
    p.label("DRY", 0, 0, 122.327, 5.621, jet, True)
    # A pair of forceps in a fitted channel outside the chamber.
    q = p.shift(-28.455, -139.66, 0, a=-12.8)
    q.box(0, 0, 4.481, 173.314, 41.113, 8.962, jade, 3.112)
    q.box(0, 0, 9.191, 166.673, 35.427, 2.047, baize, 0.964)
    for j in (-1, 1):
        g = q.shift(-21.17, j * 3.713, 10.758, a=j * 2.41)
        g.box(0, 0, 0, 91.587, 3.573, 1.213, hard, 0.536)
        for k in range(14):
            g.box(-30.616 + k * 2.12, 0, 0.656, 0.86, 3.023, 0.182, oxide, 0.057)
        t = g.shift(59.017, -j * 2.726, 0, a=-j * 12.12)
        t.box(0, 0, 0, 32.27, 3.07, 1.069, hard, 0.412)
        t.box(17.19, 0, 0, 12.63, 2.693, 1.412, milky, 0.587)
    q.disc(-66.434, 0, 10.853, 3.772, 1.446, steelblue, 0.484)
    q.bolt(-66.434, 0, 11.65, 1.234, hard, 0.162, "slot")
    q.label("M A S S    /    0 1", 53.17, -11.714, 10.291, 3.616, ivry, True)


def levelling(r):
    granite(r)
    deck(r)
    panel(r)
    glasshouse(r)
    pan(r)
    feet(r)
    vial(r)
    supply(r)
    desiccator(r)
