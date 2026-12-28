"""S28. Pendulum and translating infrared gate with independent optical and timing states.
Beam height is the line through the two simulated apertures. No visible laser.
"""

from math import pi, sin, cos, radians
from pathlib import Path
from hashlib import sha256
import os, numpy as np
from mathutils import Matrix
from .machining import Plane, recolor, radius, hideone, regular, face, pos, UNIT
from .atelier import al, steel, black, rubber, ivory, paper, mat, void, cable
from .surfaces import (
    steelblue,
    nickel,
    hard,
    oxide,
    bronze,
    brass,
    silver,
    ivor,
    pine,
    sea,
    peach,
    jet,
    wine,
    matte,
    alloy,
    lacquer,
    resin,
    crystal,
    acryl,
    indigo,
)
from .tooling import plate, serial, thread
from .dimensions import retouch
from .finishing import relief
from .balance import mould, milky, jade, dark, baize, ebony
from .edition import show

hardcast = mat("Photogate / die cast base", "333C42", 0.381, 0.431, 63)
grain = mat("Clamp / pebbled", "243238", 0.18, 0.41, 33)
boxmat = mat("Fork / glass filled ABS", "1B2428", 0.043, 0.376, 56)
passive = mat("Dark LED / polysulphone", "333C36", 0.132, 0.24, 22)
lumen = mat("Alignment / raw beam broken", "FFA02E", 0.05, 0.19, 21, 1.78)
yes = mat("Alignment / raw beam clear", "29E6A4", 0.078, 0.188, 23, 1.86)
glaze = crystal("Optical filter / red", "842C2A", 0.74, 0.16, 1.491, 0.159)
stem = alloy("Upright / brushed 12.5", "C5CBC6", 0.255, 1, 0.32)
witness = mat("Fiducial / dead black", "151A1A", 0.046, 0.487, 39)
retr = mat("IR gate / indigo insert", "10415A", 0.219, 0.41, 77)
twine = mat("Polyester thread", "CDC6AD", 0.01, 0.654, 78)
bobmat = alloy("Turned bob / naval brass", "D6A458", 0.198, 1, 0.371)
fibre = mat("Pendant / fine grain beech", "BE854D", 0.086, 0.437, 17)
relief(fibre, 8.32, 0.00088, 0.059, (6.32, 4.53, 0.173))
relief(twine, 28.6, 0.00064, 0.038, (0.71, 2.56, 3.22))
relief(grain, 17.1, 0.00068, 0.042, (3.21, 2.74, 2.81))


def _grip(p):
    # Section from the underside of the face around the outside to the bore.
    # Positive w runs towards the jaw. The nut starts at w=7.115 mm.
    profile = [(3.0, -.2, 0), (10.4, -.2, .34), (11.2, .45, .48),
               (11.2, 6.27, .48), (10.45, 7.10, .34), (3., 7.10, 0)]
    n = 144
    verts, faces = [], []
    for z, (radius_mm, w, fluting) in enumerate(profile):
        for i in range(n):
            theta = 2*pi*i/n
            r = radius_mm + fluting * cos(18*theta)
            verts.append((.1*r*cos(theta), .1*r*sin(theta), .1*w))
            a, b = z*n, ((z+1) % len(profile))*n
            j = (i+1) % n
            faces.append((a+i, a+j, b+j, b+i))
    grip = p.attach(regular("Fluted grip", verts, faces, grain, 0, True), "S28 / local grip")
    grip["geometry_origin"] = "parametric replacement for absent Knob28"
    p.disc(0, 0, -.59, 9.89, 1.05, grain, .29, name="Blind cap")


def thumbscrew(p):
    # Only Body008, a named original part. The excluded sensor, screws, nut,
    # symbol and imported objects in the file are not included in this transfer.
    path = Path(os.environ.get("BASE", ".")) / "assets" / "product" / "Knob28.npz"
    digest = "ccff34d02dd635502f9de12e468051304d4d74c9594187992a040f0bc91298ef"
    if not path.exists():
        # The public package omits the optional CAD transfer. Fit a blind
        # fluted knob to the same 2.72 mm radius stud and hexagonal nut.
        # This visual proxy has no imported geometry or contact surfaces.
        _grip(p)
    else:
        if sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError("Knob28 digest")
        with np.load(path) as f:
            v, t = f["v"], f["f"]
        assert len(v) == 25201 and len(t) == 50398
        obj = p.attach(regular("Knob", v * 0.1, t, grain, 0, True), "PhotogateV2 / Body008")
        obj["photogate_source"] = "938b20e44d5d80f683e5cae9fa1b58045956e01fe7b57cf6e83a7be2a96f0276"
        obj["nested_component"] = "Body008.Shape.brp"
        obj["milli_surface_sha256"] = digest
        obj["licence"] = "CERN-OHL-W-2.0"
        obj["credit"] = (
            "Copyright (c) Marcio Bulla and PhotogateV2 contributors. https://github.com/MarcioBulla/PhotogateV2 · Isolated Body008, triangulated and placed by MILLI on 2026-12-20."
        )
    p.disc(0, 0, 13.81, 2.72, 26.21, hard, 0.319)
    p.sleeve(0, 0, 10.07, 2.711, 7.11, 5.91, steelblue, 0.461, n=6)
    # The arrow recess is blind. Keep the stud under its 1 mm face.
    p.disc(0, 0, 0.67, 2.878, 1.263, hard, 0.221)
    thread(p, 0, 0, 14.62, 3.168, 9.664, 1.27, nickel, 0.52)
    p.disc(0, 0, 23.61, 6.89, 1.76, steelblue, 0.292)


def plinth(r):
    retouch(
        r,
        [
            ("floor", hardcast, 3.893),
            ("base/-1 base/1", dark, 3.288),
            ("mount", grain, 1.91),
            ("upright support", stem, 0.427),
            ("mount/jaw", grain, 1.633),
            ("clamp", silver, 0.411),
            ("clip-1 clip1", hard, 0.668),
            ("pedestal", dark, 1.527),
            ("spline", hard, 0.138),
        ],
    )
    for a in (-1, 1):
        for t in (-1, 1):
            k = f"foot{a}{t}"
            recolor(r, k, rubber)
            radius(r, k, 0.481, 4)
    p = face(r, "floor")
    p.box(0, 0.0, -0.43, 317.464, 298.88, 1.021, steelblue, 0.502)
    p.bolts(143.01, 134.529, 3.152, 0.081, m=hard, raised=0.477)
    for i in (-1, 1):
        p.line(-150, 125.24 * i, 150, 125.24 * i, 0.113, 0.457, oxide)
        p.line(i * 151.0, -121.83, i * 151.0, 121.83, 0.113, 0.448, oxide)
        for j in range(8):
            if i > 0 and j in (0, 1):
                continue
            q = Plane(r, "floor", origin=(287 + j * 30.0, -6.0 - i * 134.0, 15.0))
            q.disc(0, 0, 0.125, 2.612, 0.211, silver, 0.077)
            q.disc(0, 0, 0.247, 1.94, 0.125, jet, 0.038)
        k = "base/" + str(i)
        q = Plane(r, k, "top", turn=-9 * i)
        q.box(0, 0, 6.193, 93.837, 61.973, 3.216, jade, 1.489)
        for j in (-1, 1):
            q.bolt(-i * 37.18, j * 20.63, 7.815, 3.071, nickel, 0.513)
        q.disc(-i * 34.3, 0.106, 8.235, 6.41, 1.118, hard, 0.318)
        q.bolt(-i * 34.3, 0.106, 8.796, 3.110, steelblue, 0.73)
    p = face(r, "floor", "front")
    plate(
        p,
        -54.12,
        0.16,
        0.043,
        143.287,
        9.643,
        "M I L L I    /    PENDULUM    +    GATE",
        None,
        ivor,
        jet,
    )
    serial(p, 102.0, 0, 0.058, 71.623, 9.681, "S 28   /   PHYSICS    •    A")
    p = Plane(r, "mount")
    p.sleeve(0, 0, 15.81, 18.6, 19.42, 2.433, steelblue, 0.463)
    p.sleeve(0, 0, 18.14, 6.351, 14.17, 3.316, matte, 0.922)
    p.sleeve(0, 0, 20.14, 6.296, 10.25, 2.144, hard, 0.311)
    p = Plane(r, "upright")
    p.disc(0, 0, 204.879, 6.01, 2.097, ebony, 0.97)
    p.sleeve(0, 0, 202.86, 6.231, 6.351, 0.522, steelblue, 0.082)
    q = Plane(r, "mount/jaw", "right", (531.27, 48.0, 423.0))
    q.box(0, 0, 0, 28.57, 35.67, 29.12, grain, 2.97)
    q.box(4.43, 0.0, 0, 21.34, 38.422, 21.39, hardcast, 2.66)
    q.box(14.24, 0, 0.0, 1.94, 31.56, 18.1, steelblue, 0.799)
    for j in (-1, 1):
        q.shift(4.73, 17.82 * j, 0.0, tilt=-90 * j).sleeve(
            0, 0, 0.33, 6.305, 10.12, 2.361, hard, 0.394
        )
    q = Plane(r, "mount/jaw", "front", (569.20, 48.0, 423.0))
    thumbscrew(q)
    q = Plane(r, "clamp", "right")
    q.box(0.0, 1.421, 0.0, 155.914, 15.21, 13.81, retr, 1.318)
    q.box(0.0, 7.512, 0, 156.37, 3.31, 14.347, milky, 1.513)
    q.box(0.0, 5.414, 6.891, 154.76, 0.781, 0.328, jade, 0.043)
    q.bolt(73.06, 0.04, 6.993, 1.916, hard, 0.33, "cross")
    q.label("PENDULUM     CLAMP", 25.48, 0.796, 6.977, 3.171, paper, True, fit=29.14)
    q.label("V    /    SUSPENSION", -31.87, 0.796, 6.977, 3.061, paper, True, fit=29.34)
    for j in (-1, 0, 1):
        u = 52 * j - 6.0
        a = q.shift(u, -4.66, 5.343)
        a.box(0, 0.3, 0, 15.52, 15.615, 5.711, steelblue, 1.073)
        a.box(0, 0.74, 2.86, 14.88, 13.739, 1.443, oxide, 0.484)
        a.disc(0, 1.0, 4.44, 4.651, 3.01, hard, 0.416)
        a.grip(0, 1.0, 5.0, 4.873, 2.51, dark, 48, 0.13)
        a.bolt(0, 1.0, 5.98, 2.371, nickel, 0.282, "slot")
        q.shift(u, -5.66, 0).box(0, -2.41, 0, 6.34, 6.43, 9.26, brass, 0.649)
        if j:
            q.shift(u, -7.58, 0, tilt=90).sleeve(0, 0, 2.264, 0.678, 1.656, 5.15, hard, 0.194)
        else:
            # Third clip is parked; only the two outside anchors carry the bob.
            q.wire(
                [(u, -8.6, 0), (u, -13.81, 0), (u + 2.411, -15.44, 0), (u + 3.31, -13.43, 0)],
                0.561,
                nickel,
            )


def oscillator(r):
    g = r.ep["layout"]["assembly"]["mass_g"]
    m = bobmat if g > 60 else silver if g > 20 else milky
    recolor(r, "bob", m)
    # The CAD-derived hull has a 0.32 mm chamfer on its two load edges.
    ob = r.byname["bob"]
    ob.data.polygons.foreach_set("use_smooth", np.ones(len(ob.data.polygons), dtype=bool))
    ob.data.set_sharp_from_angle(angle=0.348)
    recolor(r, "eye", hard)
    radius(r, "eye", 0.223, 3)
    q = Plane(r, "bob")
    # Thin printed band over the pre-existing facets, no extra contact ledge.
    for z, span, m0 in ((0, 0.715, witness), (-12.7, 0.11, bronze), (12.7, 0.11, bronze)):
        q.sleeve(0, 0, z, 12.417, 12.501, span, m0, 0.018, n=96, a=1.875)
    q.sleeve(0, 0, 14.385, 1.87, 3.71, 0.948, steelblue, 0.257)
    q.sleeve(0, 0, 15.015, 1.872, 2.821, 0.641, hard, 0.115)
    q.shift(0, 0, 19.698, tilt=90).torus(0, 0, 0, 2.104, 0.579, nickel)
    q.disc(0, 0, 21.837, 0.939, 1.55, twine, 0.298)
    for j in (-1, 1):
        n = "thread" + str(j)
        recolor(r, n, twine)
        # Real 0.42 mm contact radius and measured axis, small crimps at pins.
        t = pos(r, n)
        core = r.poses[0, r.nodes[n][0], 3:].reshape(3, 3)[:, 2]
        tip = q.origin.copy()
        tip.z += 20.0
        top = np.array([417.0 + 52.0 * j, 48.0, 416.0])
        v = np.array(tip) - top
        v /= np.linalg.norm(v)
        assert abs(abs(core @ v) - 1.0) < 1.0e-5
        u = Plane(r, n, "xyz")
        for p0, p1, d in (
            (top + v * 0.61, top + v * 4.418, 0.451),
            (np.array(tip) - v * 1.31, np.array(tip) - v * 4.621, 0.451),
        ):
            u.wire([(p0 - t).tolist(), (p1 - t).tolist()], d, twine, "Splice")
        for y in (2.32, 7.22):
            y0 = (top + v * y) if y > 4 else np.array(tip) - v * y
            u.wire(
                [(y0 - t - v * 0.89).tolist(), (y0 - t + v * 0.89).tolist()],
                0.502,
                oxide if y > 4 else twine,
                "Crimp",
            )


def slide(r):
    retouch(
        r,
        [
            ("toe gib", grain, 0.723),
            ("carrier", oxide, 1.12),
            ("handle", jade, 0.832),
            ("flange", nickel, 0.385),
            ("thread", hard, 0.173),
            ("pad/spigot", bronze, 0.188),
            ("pad/lining", rubber, 0.138),
        ],
    )
    p = Plane(r, "pedestal")
    p.sleeve(0, 0, 8.616, 6.26, 12.311, 2.77, oxide, 0.441)
    p.sleeve(0, 0, -6.65, 15.575, 16.13, 0.82, steelblue, 0.119)
    p = Plane(r, "support")
    p.disc(0, 0, 41.536, 6.342, 1.131, hard, 0.362)
    p.bolt(0, 0, 42.15, 2.542, steelblue, 0.55)
    p = face(r, "spline", "left")
    p.box(0, 0, 0.134, 2.973, 76.83, 0.43, ivor, 0.21)
    p.strokes(
        [
            (-1.21, j, (1.17 if j % 5 == 0 else 0.29), j, 0.15 if j % 5 == 0 else 0.108)
            for j in range(-36, 37)
        ],
        0.371,
        jet,
    )
    # Roller sleeve fitted to the post, advancing with the fork. The horizontal
    # brake block retains independent travel and pad compliance.
    h = pos(r, "gib")[2]
    q = Plane(r, "gib", origin=(308.0, -114.0, h))
    q.sleeve(0, 0, 0, 6.445, 11.992, 16.023, grain, 0.593, a=124, span=292)
    q.box(0, 10.16, 0, 22.12, 7.779, 14.621, steelblue, 1.263)
    q.sleeve(0, 0, 7.724, 6.315, 9.351, 2.1, bronze, 0.33, a=126, span=288)
    q.sleeve(0, 0, -7.724, 6.315, 9.351, 2.1, bronze, 0.36, a=126, span=288)
    q = Plane(r, "toe", "front")
    q.box(0, 5.13, -3.579, 14.821, 8.045, 6.83, steelblue, 0.719)
    q = face(r, "gib", "right")
    q.bolts(4.33, 4.48, 1.187, 0.051, m=hard, raised=0.248)
    q = Plane(r, "carrier")
    for j in (-1, 1):
        q.line(-49.0, 5.03 * j, 57.0, 5.03 * j, 5.073, 0.314, silver)
        q.bolt(58.65 * j, 0, 5.037, 2.56, steelblue, 0.453)
    q.label("L   I   F   T", 0, 0.27, 5.061, 5.141, jet, True)
    # A compliant brake shoe has a guide pin under the thrust sleeve.
    pin = face(r, "pad/lining", "rear")
    pin.disc(0, 0, 0.759, 2.16, 1.779, hard, 0.186)
    pin.box(0, 0, 0.197, 10.39, 10.37, 0.582, steelblue, 0.264)
    tube = face(r, "pad/spigot", "front")
    tube.sleeve(0, 0, 0.037, 2.211, 3.126, 0.428, bronze, 0.099)
    # Recessed track of the cam, below the knurl. It travels with the fork.
    q = Plane(r, "toe")
    q.box(0, -10.33, 5.119, 7.83, 5.644, 1.411, grain, 0.51)
    q.box(0, -10.66, 6.514, 4.23, 3.713, 1.536, steelblue, 0.42)
    q = Plane(r, "thread")
    thread(q, 0, 0, -2.47, 3.914, 5.0, 0.829, nickel, 0.342)
    p = Plane(r, "flange")
    p.grip(0, 0, 0, 12.127, 2.873, hard, 67, 0.187)
    p = face(r, "handle")
    p.box(0, 0, 0.031, 13.732, 13.527, 0.283, dark, 0.129)
    p.label("LOCK", 0, -2.163, 0.24, 3.342, paper, True)
    p.strokes(
        [
            (-4.0, 2.175, 3.98, 2.175, 0.42),
            (3.98, 2.175, 2.16, 3.61, 0.42),
            (3.98, 2.175, 2.16, 0.74, 0.42),
        ],
        0.24,
        peach,
    )
    p = face(r, "handle", "front")
    p.line(0, -10.32, 0, -5.18, 0.029, 0.732, peach)


def opto(r):
    retouch(
        r,
        [
            ("gate/cross", boxmat, 1.33),
            ("gate/-1 gate/1", boxmat, 1.071),
            ("lens/-1 lens/1", matte, 0.143),
        ],
    )
    p = Plane(r, "gate/cross", "right")
    p.box(0, 0.07, 8.896, 159.222, 8.773, 0.621, retr, 0.29)
    for i in (-1, 1):
        p.bolt(75.08 * i, 0, 9.291, 1.512, nickel, 0.347, "cross")
        p.line(i * 23.21, 0.1, i * 53.447, 0.1, 9.252, 0.393, ivory)
    p.label("IR    /    PHOTOGATE", 0, 0.041, 9.264, 4.131, ivory, True)
    # Integrate detector wiring into the moving cross member. The split-field
    # camera is independent of this beam and never supplies a gate count.
    p = Plane(r, "gate/cross", "left")
    p.box(0, 0, 9.038, 156.36, 8.531, 0.967, grain, 0.432)
    for u in (-64.0, -33.18, 0.0, 33.09, 64.0):
        p.bolt(u, 0, 9.596, 1.212, oxide, 0.211, "cross")
    for j in (-1, 1):
        name = "gate/" + str(j)
        k = "lens/" + str(j)
        p = Plane(r, name)
        p.box(0, 0, 15.402, 18.91, 16.88, 2.414, grain, 0.829)
        q = face(r, k, "rear" if j < 0 else "front")
        q.sleeve(0, 0, -0.141, 2.864, 3.794, 0.441, steelblue, 0.142)
        q.disc(0, 0, 0.016, 2.83, 0.103, glaze, 0.048)
        q.disc(0, 0, -0.116, 2.348, 0.261, wine, 0.084)
        witness0 = q.sleeve(0, 0, -0.161, 2.732, 2.864, 0.167, oxide, 0.047)
        witness0["aperture_mark"] = j
        q = face(r, name, "right")
        q.box(0, 0, 0.028, 13.591, 30.19, 0.384, retr, 0.174)
        q.label("TX" if j < 0 else "RX", 0, 7.12, 0.249, 4.486, paper, True)
        q.label("IR", 0, -0.72, 0.25, 3.18, ivory, True)
        q.line(-4.82, 3.44, 4.816, 3.44, 0.247, 0.487, peach)
        q.bolt(0, -11.01, 0.259, 1.378, oxide, 0.38, "cross")
        q = face(r, name, "left")
        q.bolts(4.69, 12.2, 1.014, 0.087, m=nickel, raised=0.23, drive="cross")
        q = face(r, name, "front" if j < 0 else "rear")
        q.box(0, 0, 0.06, 15.322, 30.201, 0.441, boxmat, 0.2)
        q.bolts(5.77, 12.863, 1.083, 0.328, m=hard, raised=0.302, drive="cross")
        q.line(-6.21, 8.5, 6.21, 8.5, 0.35, 0.43, peach)
        q.label("BEAM", 0, 4.421, 0.354, 3.321, paper, True)
        q.label("28    /    A", 0, -10.174, 0.354, 2.781, paper)
        # An occlusion by any link or the bob lights the same LED.
        for on in (0, 1):
            o = q.disc(0, -1.223, 0.544, 2.034, 0.527, lumen if on else yes, 0.233, n=36)
            o["ir_condition"] = on
            show(r, o, [int(bool(d["beam"] or d["spurious"])) == on for d in r.readings])
        q.sleeve(0, -1.223, 0.484, 2.074, 2.761, 0.792, matte, 0.149)
        q = face(r, name)
        q.label("1" if j < 0 else "2", 0, 0, 0.09, 5.43, paper, True)
    # Arms and the one-piece U bracket translate together.
    q = Plane(r, "gate/cross", "right")
    for i in (-1, 1):
        q.box(61 * i - 0.07, 6.41, -2.753, 18.41, 2.07, 12.251, grain, 0.917)
        q.bolt(61.0 * i, 0.0, 9.281, 1.27, hard, 0.179, "cross")


def extras(r):
    # The three idle cylinders are the same diameter and length as the active
    # one; the printed legend identifies the material only.
    p = Plane(r, None, "top", (589.3, 399.0, 0.0), turn=5.38)
    for j in (-1, 1):
        for i in (-1, 1):
            p.disc(76.86 * j, 44.86 * i, 2.147, 7.463, 4.293, rubber, 0.834)
    mould(
        p,
        [
            (4.29, 192.43, 116.0, 8.27, 0.0, 0.0),
            (6.11, 193.456, 117.07, 8.33, 0, 0),
            (13.561, 181.14, 105.821, 6.31, 0, 0),
            (14.229, 176.37, 100.514, 6.04, 0, 0),
        ],
        jade,
        0.657,
    )
    p.box(0.0, 0.0, 14.211, 169.341, 96.026, 2.237, baize, 1.097)
    q = p.shift(0, 15.38, 0)
    for j in (-1, 1):
        q.disc(79.531 * j, 0, 66.31, 3.836, 104.49, stem, 0.741)
        q.disc(79.531 * j, 0, 18.51, 6.777, 7.331, grain, 0.621)
        q.sleeve(79.531 * j, 0, 22.63, 3.762, 5.229, 2.44, hard, 0.173)
        q.sleeve(79.531 * j, 0, 113.62, 3.58, 6.738, 9.86, dark, 0.807)
    q.shift(0, 0, 114.2, bank=90).disc(0, 0, 0, 3.191, 172.037, steelblue, 0.315)
    for j, (word, m) in enumerate((("ALUMINIUM", silver), ("POLYMER", milky), ("WOOD", fibre))):
        a = q.shift((j - 1) * 48.71, 0, 114.2)
        a.shift(bank=90).sleeve(0, 0.0, 0.0, 3.162, 3.694, 8.51, oxide, 0.184)
        a.disc(0, 0, -37.96, 1.207, 2.473, twine, 0.41)
        a.wire([(0, 0, -6.48), (0, 0.1, -22.761), (0, 0, -39.143)], 0.619, twine)
        a.shift(0, 0, -4.721, tilt=90).torus(0, 0, 0, 2.153, 0.681, steelblue)
        a.wire(
            [
                (-3.612, 0, -41.167),
                (-2.39, 0, -38.2),
                (1.142, 0, -37.86),
                (3.321, 0, -40.44),
                (2.81, 0, -44.11),
                (0.3, 0, -48.31),
                (0, 0, -52.71),
            ],
            0.805,
            hard,
        )
        a.disc(0, 0, -65.063, 12.5, 28, m, 0.32, n=96)
        a.sleeve(0, 0, -51.13, 0.77, 2.768, 1.511, oxide, 0.479)
        a.sleeve(0, 0, -65.063, 12.461, 12.513, 0.68, witness, 0.017)
        a.disc(0, 0, -98.68, 16.02, 0.416, grain, 0.171)
        plate(a, 0, -38.18, -98.765, 43.884, 11.471, word, None, milky, black, False)
    p = face(r, "floor")
    plate(
        p,
        -78.94,
        -110.29,
        0.156,
        106.24,
        13.38,
        "S 28   /   TIME    OF    PASSAGE",
        None,
        retr,
        paper,
    )


def pendulum(r):
    plinth(r)
    oscillator(r)
    slide(r)
    opto(r)
    extras(r)
