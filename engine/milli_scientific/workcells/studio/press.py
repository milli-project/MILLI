"""S25: registered frame, input wheel, guide, low-force load insert and spring."""

import os
from pathlib import Path
from hashlib import sha256
from math import radians
import numpy as np
from mathutils import Quaternion, Matrix
from .atelier import paper, al, black, mat, ivory, arraymesh
from .machining import Plane, face, pos, radius, recolor, hide, hideone, UNIT
from .tooling import plate, serial, thread
from .surfaces import (
    hard,
    steelblue,
    matte,
    oxide,
    jet,
    silver,
    bronze,
    nickel,
    brass,
    ivor,
    sea,
    crystal,
    alloy,
    resin,
)
from .structure import navy, slate, china, sol, trunk, retouch
from .edition import variable

ink = mat("ES / black anodised coating", "171D22", 0.513, 0.363, 44)
anth = mat("ES / microtexture", "262C31", 0.376, 0.433, 48)
spring = alloy("Oil tempered / shot finish", "737D88", 0.25, 0, 0.379)
cast = mat("ES / powder coat", "202730", 0.243, 0.406, 43)
hydra = mat("Test insert / graphite", "263442", 0.074, 0.432, 61)
pad = mat("Neoprene", "101618", 0.056, 0.51, 55)
cover = crystal("N / coated panel", "CDE5EA", 0.954, 0, 1.416, 0.092)
green = mat("N / wide angle LCD", "AABEB3", 0.029, 0.325, 23, 0.112)
firing = mat("Button / teal", "08746C", 0.013, 0.452, 22)
chuck = alloy("Compression anvils / lapped", "B6BEC2", 0.236, 0, 0.19)

STEP = "e30012f0d626ef7cc8ec1546ded26f82a64977d68221c0be960fc2780e3d5428"
TRANSFER = "2cd3246f443a4c6168c0a6d58db465b43635a257e31ac1bf1a9f393ac893d964"


def _transferred(r, file):
    # Generated on the NAS by station/station25.py using Open Cascade.
    # The two transferred surfaces are checked against robot meshes after assembly.
    # Contact geoms remain in the replay and in the solver unchanged.
    if sha256(file.read_bytes()).hexdigest() != TRANSFER:
        raise RuntimeError("ES30 transfer digest")
    mats = [ink, oxide, nickel, steelblue, anth, hard, pad]
    with np.load(file) as catalog:
        for j, owner in ((0, "ES30/base"), (1, "neck")):
            dz = 0.0 if not j else pos(r, "neck")[2] - 198.05
            q = Plane(r, owner, "xyz", (0, 0, dz))
            v, f, m = (catalog[k + str(j)] for k in "vfm")
            assert len(f) == (137248 if j == 0 else 48754)
            mesh = arraymesh("ES30 / STEP", v * 0.1, f, m, mats)
            mesh.data.polygons.foreach_set("use_smooth", np.ones(len(f), dtype=bool))
            mesh.data.set_sharp_from_angle(angle=0.481)
            q.attach(mesh, "ES30 / " + ("carriage" if j else "frame"))
            mesh["source_sha256"] = STEP
            mesh["milli_asset_index"] = j
            mesh["milli_surface_sha256"] = TRANSFER
    for n in ("ES30/", "bush/", "column", "nut-", "nut1"):
        hide(r, n)
    for n in ("neck", "bridge", "housing", "adapter", "worm"):
        hideone(r, n)


def _registered_frame(r):
    """Use the replay's actual members when the optional conversion is absent."""
    retouch(
        r,
        [
            ("ES30/base ES30/bridge ES30/drive", cast, 1.30),
            ("ES30/plate column-1 column1", nickel, 0.22),
            ("neck bridge", ink, 0.45),
            ("housing", oxide, 0.33),
            ("adapter nut-1 nut1", anth, 0.17),
            (" ".join(f"bush/{i:02d}" for i in range(12)), bronze, 0.08),
        ],
    )
    hideone(r, "worm")
    r.byname["ES30/base"]["milli_frame_source"] = "registered-geoms"
    print("S25: ES30.npz absent, using registered frame geometry", flush=True)


def frame(r):
    file = Path(os.getenv("BASE", ".")) / "assets" / "product" / "ES30.npz"
    transferred = file.exists()
    if transferred:
        _transferred(r, file)
    else:
        _registered_frame(r)
    # Separate keyed ridge inside the 6.85 mm conservative collision radius.
    # Pitch is a reconstruction. Only the conversion at the hand wheel is specified.
    p = Plane(r, "worm", "top", (366.825, 92.0, 131.61))
    o = thread(p, 0, 0, 0, 6.80, 580.045, 1.27, hard, 0.487, "Input screw / lead")
    initial = o.rotation_quaternion.copy()
    o["spindle_zero"] = list(initial)
    o["spindle_revolution_mm"] = 1.27
    variable(
        r,
        o,
        "rotation_quaternion",
        [list(initial @ Quaternion((0, 0, 1), radians(d["rotation"]))) for d in r.readings],
    )
    # Interchangeable cap on the axial plate.
    retouch(
        r,
        [
            ("bottom anvil", chuck, 0.211),
            ("load-post", nickel, 0.176),
            ("force-stem", anth, 0.271),
            ("tray", slate, 1.271),
            ("tray/plate", silver, 0.234),
        ],
    )
    for n in ("anvil", "bottom", "tray/plate"):
        p = Plane(r, n)
        p.sleeve(0, 0, -0.47, 9.962, 10.026, 0.571, steelblue, 0.082)
        p.sleeve(0, 0, 0.68, 9.963, 10.025, 0.202, oxide, 0.058)
    p = face(r, "tray")
    p.bolts(16.47, 16.47, 1.59, -0.076, m=hard, raised=0.17)
    p.sleeve(0, 0, 0.072, 11.432, 11.734, 0.098, ivor, 0.038)
    for j in range(4):
        p.shift(a=j * 90).line(12.05, 0, 14.62, 0, 0.084, 0.442, sol)
    p = face(r, "tray", "front")
    plate(p, 0, 0.92, 0.057, 34.98, 13.691, "COMPRESSION", "SPRING   /   01", trunk, ivor, False)
    # The display stem is centred on the low-range load insert.
    q = Plane(r, "force-stem")
    q.sleeve(0, 0, 24.02, 6.029, 10.33, 5.53, steelblue, 0.389)
    q.sleeve(0, 0, 20.27, 6.011, 8.964, 2.179, hard, 0.24)
    q.grip(0, 0, 21.84, 9.312, 3.083, oxide, 54, 0.233)
    q.sleeve(0, 0, -24.27, 6.075, 7.433, 4.37, matte, 0.52)
    q.sleeve(0, 0, -26.763, 5.042, 6.357, 1.62, bronze, 0.097)
    q.sleeve(0, 0, -19.48, 6.073, 6.383, 0.637, hard, 0.241)
    # Attach markings to the exposed faces of the selected representation.
    q = (
        Plane(r, "ES30/base", "front", (194.105, 92, 8.63))
        if transferred
        else face(r, "ES30/base", "front")
    )
    plate(q, 0, 0, 0.062, 89.39, 10.44, "M I L L I     /     MATERIALS", None, slate, ivory)
    q = (
        Plane(r, "ES30/base", "left", (366.82, 128.6, 72.17))
        if transferred
        else face(r, "ES30/drive", "left")
    )
    serial(q, 0, 0, 0.02, 42.43, 13, "S25    +   03-17")
    # The registered cross member has separate nuts.
    q = Plane(r, "ES30/bridge", "top", (366.825, 92, 744.728))
    for i in (-1, 1):
        if transferred:
            q.bolt(0, 38.1 * i, 0.328, 5.36, hard, 0.376)
        else:
            face(r, f"nut{i}").bolt(0, 0, 0.328, 5.36, hard, 0.376)
    q = (
        Plane(r, "ES30/bridge", "front", (316.66, 92, 728.43))
        if transferred
        else face(r, "ES30/bridge", "front")
    )
    q.label("M I L L I", 0, -1, 0.098, 5.08, paper, True)


def wheel(r):
    # Handwheel radius, pin throw and grip sleeve are the actual contact geoms.
    retouch(
        r,
        [
            ("rim", ink, 3.838),
            ("boss", hard, 0.382),
            ("hub", anth, 0.462),
            ("crank", trunk, 1.81),
            ("rivet", silver, 0.217),
            ("spacer", hard, 0.242),
        ],
    )
    p = Plane(r, "rim", "right")
    p.sleeve(0, 0, 4.973, 36.39, 46.328, 1.34, pad, 0.572)
    p.sleeve(0, 0, 5.591, 45.6, 45.9, 0.263, steelblue, 0.121)
    p.sleeve(0, 0, 5.452, 34.98, 35.56, 0.458, silver, 0.202)
    p.graduation(
        0,
        0,
        5.424,
        32.76,
        100,
        -90,
        360,
        10,
        5,
        (1.34, 2.24, 3.781),
        0.151,
        al,
        lambda j: str(j),
        25.99,
        3.493,
        True,
    )
    p.sleeve(0, 0, 5.389, 19.44, 20.11, 0.262, oxide, 0.105)
    # Printed scale is a turn fraction. The ratio comes from the drive model.
    p = face(r, "hub", "right")
    p.sleeve(0, 0, 0.031, 11.41, 12.03, 0.116, silver, 0.049)
    p.bolt(0, 0, -0.086, 6.23, steelblue, 0.514)
    p.label("1.27", 0, 8.86, 0.084, 3.149, ivory, True)
    p.label("mm / rev", 0, -9.23, 0.086, 2.98, ivory, True)
    p = Plane(r, "spacer", "right")
    p.disc(0, 0, -8.41, 6.784, 3.561, matte, 0.449)
    p.sleeve(0, 0, -6.31, 4.338, 5.29, 1.544, brass, 0.179)
    p.disc(0, 0, 9.86, 4.977, 1.311, slate, 0.25)
    p = face(r, "rivet", "right")
    p.disc(0, 0, 0.032, 1.99, 0.104, steelblue, 0.011, n=6)
    p.sleeve(0, 0, 0.044, 2.98, 3.212, 0.111, oxide, 0.041)
    p = Plane(r, "boss", "right")
    p.disc(0, 0, -2.21, 13.684, 1.562, matte, 0.461)
    p.disc(0, 0, -0.69, 12.131, 1.866, oxide, 0.261)
    p.sleeve(0, 0, 1.376, 9.97, 10.632, 0.831, brass, 0.159)


def head(r):
    # Chamfered exterior shares its front face with the solver. Its back mates
    # with the 60.3885 mm gauge seat of the actual moving STEP carrier.
    hideone(r, "transducer")
    q = face(r, "transducer", "front")
    q.box(0, 0, -15.593, 55, 76, 31.173, china, 3.346)
    q.box(0, 0, -15.67, 55.15, 76.05, 1.58, slate, 0.66)
    q.box(0, 0, -0.12, 50.72, 71.62, 0.491, hydra, 0.234)
    q.bolts(22.61, 32.56, 1.384, 0.067, m=oxide, raised=0.219, drive="cross")
    q.label("M I L L I", 0, 30.54, 0.232, 5.926, paper, True)
    q.label("DIGITAL   FORCE    GAUGE", 0, 23.68, 0.227, 3.756, al, True)
    q.line(-20, 19.37, 20, 19.37, 0.244, 0.488, sea)
    q.label("COMPRESSION", 0, -14.527, 0.225, 3.711, paper, True)
    for j, t in enumerate(("ON", "ZERO", "MODE")):
        x = 13.528 * (j - 1)
        q.box(x, -22.71, 0.37, 12.378, 8.182, 1.212, black, 0.53)
        q.box(x, -22.71, 1.033, 11.872, 7.404, 1.224, firing if j == 1 else resin, 0.572)
        q.label(t, x, -22.71, 1.722, 3.219, ivory, True)
    q.label("S  2 5      /      L O A D", 0, -31.39, 0.247, 3.35, al)
    for j in (-1, 1):
        g = q.shift(27.534 * j, -2.4, -16.03, bank=j * 90)
        for i in range(8):
            g.box(5.1 * j, 12.39 + i * 1.284, 0.023, 6.47, 0.573, 0.155, steelblue, 0.072)
        if j == 1:
            serial(g, -0.11, -14, 0.113, 18.421, 8.389, "S 25  •  02")
        else:
            g.label("LOAD", 0, -12, 0.217, 4.12, jet, True)
    # Use the instrument's real 20 degree rake. The 21 segments and decimal
    # belong to the simulation and are reopened at all 1,626 frames.
    retouch(
        r,
        [("meter/case", navy, 1.056), ("meter/window", green, 0.22), ("meter/decimal", jet, 0.063)],
    )
    n = "meter/window"
    i = r.nodes[n][0]
    p = Plane(r, n, axes=Matrix(r.poses[0, i, 3:].reshape(3, 3)) @ UNIT["top"])
    p.box(0, 0, 1.378, 28.448, 13.956, 0.632, cover, 0.285)
    for sgn in (-1, 1):
        p.box(14.507 * sgn, 0, 0.797, 1.61, 15.28, 1.957, jet, 0.42)
        p.box(0, 7.61 * sgn, 0.797, 29.88, 1.78, 1.957, jet, 0.39)
    p.label("N", 17.481, 1.479, -0.52, 5.44, paper, True)
    p.label("  F  ", -17.811, -0.28, -0.48, 5.139, paper, True)
    for k, o in r.byname.items():
        if k.startswith("segment/"):
            recolor(r, k, jet)
            radius(r, k, 0.049, 2)
    # Two flat ground end turns. The 112 wire elements remain independently
    # addressable, with upper and lower poses driven by the two spring bodies.
    for g in ("base", "top"):
        for i in range(12):
            k = f"spring/{g}/{i:02d}"
            recolor(r, k, spring)
            radius(r, k, 0.042, 3)
    for i in range(112):
        recolor(r, f"wire/{i:03d}", spring)


def stand(r):
    frame(r)
    wheel(r)
    head(r)
    attachments(r)


def attachments(r):
    # Accessories laid out for changeover. Not part of the load measurement.
    from .structure import foam, satin
    from math import pi, cos, sin

    p = Plane(r, None, "top", (438.0, -403.0, 0.0), turn=-7.1)
    for i in (-1, 1):
        for j in (-1, 1):
            p.disc(i * 91, j * 53, 1.63, 8.0, 3.26, pad, 0.49)
    p.box(0, 0, 10.215, 218.33, 136.19, 13.93, slate, 4.08)
    p.box(0, 0, 16.446, 213.04, 131.01, 7.551, satin, 2.17)
    p.box(0, 0, 20.734, 208.11, 126.61, 4.42, foam, 1.34)
    for j in (-1, 1):
        p.box(0, 64.91 * j, 21.19, 211.77, 5.8, 12.62, navy, 2.718)
        p.box(106.826 * j, 0, 21.15, 5.86, 131.77, 12.59, navy, 2.748)
        for i in (-1, 1):
            p.bolt(99.872 * j, i * 57.66, 22.941, 1.64, silver, 0.37)
    p = p.shift(w=22.946)
    p.box(-35, 0, 2.36, 3.74, 123.65, 8.26, slate, 0.72)
    p.box(32.77, 0, 2.36, 3.74, 123.65, 8.26, slate, 0.72)
    q = p.shift(-68.884, 23.281)
    q.disc(0, 0, 0.379, 27.36, 0.762, jet, 0.34)
    q.disc(0, 0, 4.93, 25.4, 8.36, chuck, 0.674, n=108)
    q.sleeve(0, 0, 6.271, 25.311, 25.43, 0.661, steelblue, 0.032)
    q.sleeve(0, 0, 9.135, 21.19, 21.582, 0.113, hard, 0.051)
    q.disc(0, 0, 11.94, 7.251, 5.692, nickel, 0.443, n=6)
    q.disc(0, 0, 19.95, 2.649, 10.46, hard, 0.361)
    thread(q, 0, 0, 15.058, 3.139, 9.962, 0.794, silver, 0.561)
    plate(q, 0, -36.381, 0, 48.34, 10.227, "PLATEN    /    2 in", None, navy, paper, False)
    # Pair of hollow couplers and spare lock nuts.
    for j in range(3):
        q = p.shift(-88.68 + 19.65 * j, -35.468)
        R = [7.48, 8.653, 6.338][j]
        H = [13.51, 17.389, 10.826][j]
        q.disc(0, 0, 0.171, R + 0.31, 0.34, jet, 0.139)
        q.sleeve(0, 0, H * 0.5 + 0.335, 2.694, R - 0.53, H, silver, 0.251, n=64 if j != 2 else 6)
        if j != 2:
            q.grip(0, 0, H * 0.63, R - 0.162, H * 0.426, hard, 49, 0.306)
        q.sleeve(0, 0, H + 0.371, 2.74, 3.563, 0.116, steelblue, 0.052)
    # Compression stock, retained around pins.
    for j in range(2):
        q = p.shift(-14.45 + 27.29 * j, 27.61)
        q.disc(0, 0, 1.41, 10.84, 2.818, satin, 0.256)
        q.disc(0, 0, 12.21, 4.392, 23.41, hard, 0.41)
        q.torus(0, 0, 3.702, 7.43, 0.9, spring)
        q.torus(0, 0, 41.902, 7.43, 0.9, spring)
        q.wire(
            [
                (7.43 * cos(2 * pi * t), 7.43 * sin(2 * pi * t), 4.12 + 37.39 * t / 7)
                for t in np.linspace(0, 7, 99)
            ],
            0.9,
            spring,
        )
        q.label(str(j + 2).zfill(2), 0, -16.611, 0.043, 5.77, ivory, True)
    # Removable tension hook.
    q = p.shift(-1.52, -27.996, 2.392, a=-11)
    q.wire(
        [
            (-0.14, -21.51, 0),
            (-0.14, -4.22, 0),
            (-0.16, 0.82, 0),
            (-6.64, 7.85, 0),
            (-6.923, 15.4, 0),
            (-1.892, 21.67, 0),
            (5.467, 21.28, 0),
            (10.37, 15.98, 0),
            (10.638, 11.17, 0),
        ],
        2.249,
        nickel,
    )
    q.shift(-0.14, -25.54, 0, tilt=-90).disc(0, 0, 4.08, 3.16, 8.177, steelblue, 0.221, n=6)
    q.shift(-0.14, -25.54, 0, tilt=-90).disc(0, 0, 11.38, 2.754, 6.563, hard, 0.37)
    # Three nested hexagonal keys; the bend is forge-formed.
    for j in range(3):
        d = [4.76, 3.97, 3.18][j]
        R = d / 1.732051
        q = p.shift(46.27 + 8.966 * j, -42.29 + 9.33 * j, d / 2 + 0.031)
        q.shift(0, 4.78, 0, tilt=-90).disc(
            0, 0, 43.6 - j * 8.87, R, 87.22 - j * 17.74, oxide, 0.151, n=6
        )
        q.shift(4.78, 0, 0, bank=90).disc(
            0, 0, 17.14 - j * 3.14, R, 34.31 - j * 6.28, oxide, 0.118, n=6
        )
        q.wire(
            [
                (4.81 - 4.81 * cos(t), 4.81 - 4.81 * sin(t), 0.0)
                for t in np.linspace(0, pi * 0.5, 8)
            ],
            d * 0.5,
            oxide,
        )
    p.box(54.41, 4.228, 2.699, 28.89, 9.571, 5.569, firing, 1.246)
    p.label("HEX", 54.41, 4.228, 5.55, 4.966, paper, True)
    p.label("S 25    /    CHANGEOVER", 88.431, 5.164, 0.037, 5.821, paper, True, angle=90)
