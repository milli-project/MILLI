"""Tensile fixture and a surface reconstructed directly from the archived 1BA STL."""

from pathlib import Path
from hashlib import sha256
from math import cos, sin, pi, radians
import numpy as np
from .atelier import b, mat, black, al, void, paper, steel, rubber, cable, ivory, led, amber
from .structure import (
    base,
    hazard,
    retouch,
    navy,
    china,
    saffron,
    sol,
    poly,
    extra,
    etched,
    stop,
    slate,
    baseplate,
    foam,
    satin,
    shadow,
    tap,
    trunk,
    relief,
)
from .surfaces import (
    hard,
    nickel,
    bronze,
    brass,
    silver,
    oxide,
    steelblue,
    jet,
    matte,
    ivor,
    peach,
    wine,
    sea,
    pine,
    azure,
    indigo,
    crystal,
    alloy,
    lacquer,
)
from .machining import Plane, face, recolor, radius, pos, half, regular, hideone
from .tooling import plate, serial, thread


def dogbone():
    # Upstream STL axes: length, width, extrusion. Length becomes vertical.
    raw = (Path(__file__).resolve().parents[1] / "expanded" / "OpenPull-1BA.stl").read_bytes()
    digest = sha256(raw).hexdigest()
    assert digest == "de24aa36f22954d777601e2c7b35aa69faa631c15297399a916e5c03bfabfb27"
    pts = np.array([line.split()[1:] for line in raw.splitlines() if b"vertex" in line], float)
    xyz = pts[:, [1, 2, 0]] - [0, 2, 0]
    points, idx = np.unique(xyz, axis=0, return_inverse=True)
    faces = idx.reshape(-1, 3)
    mesh = b.data.meshes.new("Open-Pull    /    1BA    ·    GPL-3.0")
    mesh.from_pydata((points * 0.1).tolist(), [], faces.tolist())
    mesh.update()
    assert abs(np.max(xyz[:, 2]) - 55) < 1.0e-7 and len(np.unique(abs(xyz[:, 2]))) == 11
    mesh["geometry_sha256"] = digest
    mesh["origin"] = "CNCKitchen/Open-Pull · CAD/Specimens/TensileSpecimen_ISO-527-2-1BA.stl"
    mesh["licence"] = "GPL-3.0, see expanded/OpenPull-COPYING.txt"
    mesh["registration_mm"] = "x=width y=extrusion-2 z=length"
    return mesh


def printed():
    # Fiducials are ink in the shader, not raised geometry on the gripping faces.
    m = mat("1BA / natural, layer lines and tracker dots", "ECE4D2", 0.028, 0.412, 63)
    relief(m, 32, 0.00026, 0.064, (0.26, 0.68, 6.21))
    nt = m.node_tree
    node = nt.nodes.new
    link = nt.links.new
    bs = nt.nodes.get("Principled BSDF")
    co = node("ShaderNodeTexCoord")
    p = node("ShaderNodeSeparateXYZ")
    link(co.outputs["Object"], p.inputs["Vector"])

    def app(method, x, y=None):
        f = node("ShaderNodeMath")
        f.operation = method
        for i, val in enumerate((x, y)):
            if val is None:
                continue
            if isinstance(val, (float, int)):
                f.inputs[i].default_value = val
            else:
                link(val, f.inputs[i])
        return f.outputs[0]

    x = app("ABSOLUTE", p.outputs[0])
    z = app("ABSOLUTE", p.outputs[2])
    y = app("ABSOLUTE", p.outputs[1])
    strip = app("LESS_THAN", app("ABSOLUTE", app("SUBTRACT", z, 1.257)), 0.010)
    end = app("LESS_THAN", app("ABSOLUTE", app("SUBTRACT", z, 4.954)), 0.023)
    q = app("SUBTRACT", z, 4.2)
    dots = app("LESS_THAN", app("ADD", app("MULTIPLY", x, x), app("MULTIPLY", q, q)), 0.033**2)
    dots = app("MULTIPLY", dots, app("GREATER_THAN", y, 0.192))
    ink = app("MAXIMUM", app("MAXIMUM", strip, end), dots)
    mix = node("ShaderNodeMixRGB")
    link(ink, mix.inputs[0])
    mix.inputs[1].default_value = bs.inputs["Base Color"].default_value
    mix.inputs[2].default_value = (0.013, 0.022, 0.043, 1.0)
    link(mix.outputs[0], bs.inputs["Base Color"])
    return m


def sample(r):
    # The simulation uses the union of 21 flat/convex solids. Their poses remain
    # available by name. A single continuous shell avoids visible sector seams.
    main = r.byname["land"]
    assert np.max(abs(r.poses[0, r.nodes["land"][0], 3:].reshape(3, 3) - np.eye(3))) < 1.0e-6
    main.data = dogbone()
    main.data.materials.append(printed())
    radius(r, "land", 0.041, 3)
    main.modifiers[0].angle_limit = 0.37
    for i in ("upper", "lower"):
        hideone(r, i + "/sample")
        for j in range(9):
            hideone(r, "curve" + str(j) + "/" + i)
    for k, s in (("upper", 1), ("lower", -1)):
        q = face(r, k + "/sample", "front")
        q.label("1BA", 0, -6.96 * s, 0.026, 2.09, etched, True, angle=90)
        q.line(-1.41, 0, 1.41, 0, 0.028, 0.092, stop)
        q.line(0, -1.13, 0, 1.13, 0.027, 0.092, stop)
    retouch(r, [("tray", slate, 1.3), ("keeper1 keeper-1", sea, 0.337)])
    p = face(r, "tray", "front")
    p.box(0, 0, 0.061, 24.48, 11.21, 0.19, navy, 0.072)
    p.label("1BA", 0, 1.59, 0.206, 4.9, paper, True)
    p.label("RACK", 0, -2.78, 0.242, 2.64, sol, True)
    q = face(r, "tray")
    q.bolts(11.16, 11.43, 1.833, 0.01, m=hard, raised=0.351)
    for i in (-1, 1):
        q = face(r, "keeper" + str(i), "front")
        q.line(-1.56, 1.521, 1.56, 1.521, 0.038, 0.44, paper)


def rotor(p, m=hard):
    # Four-start thread on the side clamp. One turn translates the physical
    # screw by 3.744 mm; the spacing of adjacent crests is 0.936 mm.
    lead = 3.744
    pitch = lead / 4.0
    for start in range(4):
        v = []
        f = []
        n = 183
        for i in range(n + 1):
            a = 2 * pi * (i / n * 14.4 / lead + start * 0.25)
            for r, t in ((3.08, -0.36), (3.39, -0.061), (3.39, 0.061), (3.08, 0.36)):
                v.append(
                    (r * 0.1 * cos(a), r * 0.1 * sin(a), (-7.2 + i * 14.4 / n + pitch * t) * 0.1)
                )
            if i:
                for k in range(4):
                    j = (k + 1) % 4
                    f.append((4 * i - 4 + k, 4 * i - 4 + j, 4 * i + j, 4 * i + k))
        f.extend([(0, 3, 2, 1), (4 * n, 4 * n + 1, 4 * n + 2, 4 * n + 3)])
        ob = regular("4-start thread: lead 3.744", v, f, m, 0, True)
        p.attach(ob, "Captive screw")


def platen(r):
    base(r, "platen", "TS 22")
    retouch(
        r,
        [
            ("foot", steelblue, 0.752),
            ("pillar1 pillar-1", hard, 0.315),
            ("boss1 boss-1", navy, 0.632),
            ("linkage", navy, 1.677),
            ("actuator", china, 2.01),
            ("load-cell", satin, 0.633),
            ("coupler", steelblue, 0.316),
        ],
    )
    q = face(r, "platen")
    plate(
        q,
        0,
        -130.66,
        0.051,
        151.04,
        18.28,
        "TENSILE     /     GRIP    SETUP",
        "M I L L I      •      S 22      /      TYPE   1BA",
        navy,
        paper,
    )
    serial(q, -63.04, 64.3, 0.058, 55.8, 13.82, "GRIP    /    22-1157")
    for j in (-1, 1):
        for i in range(6):
            tap(q, j * 85.61, -89.0 + i * 26.07, 0.02, 2.453)
        q.box(j * 68.57, -15.72, 0.078, 11.24, 188.18, 0.361, slate, 0.144)
        q.line(j * 68.57, -107.01, j * 68.57, 74.95, 0.31, 0.591, oxide)
        for t in (-1, 1):
            q.bolt(j * 68.57, -15.72 + 89.0 * t, 0.362, 1.84, hard, 0.24)
        z = Plane(r, "boss" + str(j))
        z.sleeve(0, 0, -4.2, 13.14, 16.22, 3.62, steelblue, 0.812)
        z.sleeve(0, 0, 5.36, 9.03, 13.83, 3.75, oxide, 0.391)
        z.sleeve(0, 0, 7.47, 9.0, 11.79, 1.7, matte, 0.254)
        a = Plane(r, "pillar" + str(j))
        a.sleeve(0, 0, 84.67, 9.011, 12.86, 16.16, oxide, 0.78)
        a.sleeve(0, 0, 76.21, 9.04, 13.73, 3.77, navy, 0.531)
        a.sleeve(0, 0, 73.99, 9.04, 11.11, 1.12, rubber, 0.243)
        q2 = face(r, "foot")
        q2.bolt(j * 25.08, 9.53, 0.015, 2.74, hard, 0.665)
        q2.bolt(j * 25.08, -9.16, 0.015, 2.72, hard, 0.652)
    q = face(r, "linkage")
    for i in (-1, 1):
        q.disc(95.0 * i, 0, 0.558, 11.77, 1.69, steelblue, 0.429)
        q.disc(95.0 * i, 0, 2.89, 8.77, 4.22, oxide, 0.369, n=6)
        q.bolt(95.0 * i, 0, 4.86, 4.46, matte, 0.731)
    q = face(r, "linkage", "front")
    plate(q, -52.41, 0, 0.031, 62.1, 12.47, "M I L L I", None, navy, paper)
    q.label("TS 22", 53.12, 0.31, 0.041, 6.66, paper, True)
    q.label("1BA", 83.79, 0.31, 0.041, 5.71, sol, True)
    for i in (-1, 1):
        q.bolt(i * 103.6, 0.01, 0.033, 2.67, hard, 0.37)
    q = face(r, "actuator")
    q.box(0, -23.36, 0.788, 36.85, 93.02, 2.156, slate, 0.821)
    q.box(0, -23.59, 1.821, 33.51, 89.42, 0.726, china, 0.316)
    q.shift(v=-23.51).bolts(13.06, 39.19, 1.627, 2.236, m=oxide, raised=0.344)
    plate(q, 0, -23.64, 2.276, 29.4, 29.9, "Z", "ACTUATOR", navy, paper, False)
    for side in ("left", "right"):
        p = face(r, "actuator", side)
        for j in range(13):
            p.box((j - 6) * 4.11, 1.67, 0.119, 1.632, 10.35, 0.44, slate, 0.199)
        p.box(0.03, -6.43, 0.143, 140.0, 0.618, 0.534, slate, 0.172)
        for i in (-1, 1):
            p.bolt(62.88 * i, 0.43, 0.052, 2.443, matte, 0.326)
    q = face(r, "actuator", "front")
    plate(q, 0, 0.14, 0.097, 30.18, 16.12, "LOAD", "AXIS", navy, paper)
    p = Plane(r, "load-cell")
    p.sleeve(0, 0, -2.41, 13.63, 14.31, 5.0, navy, 0.18)
    p.sleeve(0, 0, 1.23, 13.63, 14.41, 1.378, satin, 0.19)
    p.sleeve(0, 0, 3.44, 13.67, 14.12, 0.721, steelblue, 0.169)
    p = Plane(r, "coupler")
    p.sleeve(0, 0, 3.47, 5.76, 8.17, 4.56, hard, 0.328, n=6)
    p.sleeve(0, 0, -2.65, 5.93, 7.41, 2.62, bronze, 0.266)
    # Strain-gauge connector and short lead return along the depth of the head.
    q = Plane(r, "load-cell", "xyz")
    q.wire(
        [(12.9, 0, 0), (20.79, 0, 0.53), (31.83, 0, 1.12), (41.74, 0, 4.04), (43.51, 0, 7.93)],
        1.29,
        cable,
    )
    q = Plane(r, "load-cell", "rear")
    q.disc(0, 0, 14.67, 3.72, 3.35, oxide, 0.404, n=6)
    q.disc(0, 0, 17.54, 2.53, 3.96, rubber, 0.541)


def screen(r):
    recolor(r, "screen", crystal("Rear guard / tough clear PC", "D6EEE9", 0.962, 0.0, 1.39, 0.052))
    radius(r, "screen", 1.23)
    # The rear shield spans the width of the test frame and sits in two clamped feet.
    q = Plane(r, "screen")
    for i in (-1, 1):
        u = 96.61 * i
        q.box(u, -8.39, -121.77, 23.27, 26.61, 15.98, navy, 2.01)
        q.box(u, -17.44, -112.94, 23.24, 23.54, 7.57, steelblue, 0.94)
        q.bolt(u, -22.31, -109.13, 2.83, satin, 0.552)
        q.box(u, -4.23, -103.2, 23.68, 3.84, 22.68, oxide, 0.771)
        q.box(u, 4.15, -103.21, 23.69, 3.65, 22.68, oxide, 0.687)
        p = Plane(r, "screen", "front")
        p.bolt(u, -103.76, 6.16, 3.41, matte, 0.817)
        p.box(105.38 * i, 0, -0.11, 3.76, 224.17, 5.59, navy, 0.791)
    q.box(0, 0, 112.45, 214.32, 5.61, 4.12, slate, 1.12)
    q.box(0, 0, -112.42, 213.24, 6.13, 4.08, slate, 1.11)
    p = face(r, "screen", "front")
    plate(p, -69.11, 95.45, 0.056, 57.02, 16.31, "GUARD", "KEEP   CLEAR", ivor, jet, False)
    hazard(p, 88.16, 95.11, 0.12, 0.791)


def knurl(r, key):
    # Recesses in the grip surface are visual only. The tips are on the 8 mm
    # radius cylinder that the simulation tests against each finger pad.
    p = Plane(r, key, "right")
    recolor(r, key, navy)
    radius(r, key, 0.66)
    q = face(r, key, "right")
    q.sleeve(0, 0, -0.064, 5.91, 7.038, 0.317, matte, 0.085, n=84)
    q.sleeve(0, 0, 0.043, 5.39, 5.81, 0.226, silver, 0.081, n=84)
    q.bolt(0, 0, 0.041, 2.68, steelblue, 0.314)
    q.line(0, 3.14, 0, 7.47, 0.396, 0.581, sol)
    for i in range(1, 12):
        t = q.shift(a=30.0 * i)
        t.line(0, 6.04 if not i % 3 else 6.55, 0, 7.27, 0.181, 0.142, paper)
    # Straight flutes are cut below the nominal envelope on the actual cap mesh.
    o = r.byname[key]
    count = 72
    verts = []
    faces = []
    for z, normal in (
        (-7.85, 7.49),
        (-7.06, 8.0),
        (-5.86, 8.0),
        (-5.41, 7.76),
        (5.41, 7.76),
        (5.86, 8.0),
        (7.1, 8.0),
        (7.85, 7.52),
    ):
        for i in range(count * 2):
            a = i * pi / count
            rad = 7.997 if abs(z) == 5.41 and i % 2 else normal
            verts.append((rad * 0.1 * cos(a), rad * 0.1 * sin(a), 0.1 * z))
    n = count * 2
    for j in range(7):
        for i in range(n):
            a = j * n + i
            c = j * n + (i + 1) % n
            faces.append((a, c, c + n, a + n))
    faces.extend([tuple(reversed(range(n))), tuple(range(7 * n, 8 * n))])
    mesh = b.data.meshes.new("Fluted 16 mm side handle")
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    mesh.materials.append(navy)
    mesh.polygons.foreach_set("use_smooth", np.ones(len(mesh.polygons), dtype=bool))
    mesh.set_sharp_from_angle(angle=0.63)
    o.data = mesh
    o.modifiers.clear()


def grips(r, k):
    def g(m):
        return k + "/" + m

    high = k == "upper"
    direction = 1 if high else -1
    retouch(
        r,
        [
            (g("shank"), satin, 0.72),
            (g("bridge"), steelblue, 0.669),
            (g("bar"), navy, 0.684),
            (g("tail"), navy, 0.651),
            (g("back"), oxide, 0.225),
            (g("fixed"), satin, 0.103),
            (g("moving"), satin, 0.081),
            (g("lip"), oxide, 0.149),
            (g("ear"), satin, 0.226),
            (g("plate"), steelblue, 0.399),
            (g("dowel"), brass, 0.092),
            (g("arm"), silver, 0.086),
            (g("way-1"), matte, 0.132),
            (g("way1"), matte, 0.132),
            (g("return"), hard, 0.111),
            (g("washer-rim"), brass, 0.039),
            (g("disk"), bronze, 0.024),
            (g("stem"), satin, 0.05),
            (g("thread"), oxide, 0.092),
        ],
    )
    p = face(r, g("shank"), "front")
    p.label("UPPER" if high else "LOWER", 0, 1.77 * direction, 0.026, 3.84, jet, True)
    p.line(-8.0, -1.88 * direction, 8.0, -1.88 * direction, 0.031, 0.339, jet)
    for j in (-1, 1):
        p.bolt(j * 9.42, 0, 0.046, 1.542, steelblue, 0.29)
    p = face(r, g("bar"), "front")
    p.bolt(0.11, 4.68, 0.026, 2.046, hard, 0.39)
    p.bolt(0.116, -4.681, 0.027, 2.04, hard, 0.388)
    p.line(-3.84, 0.035, 3.67, 0.035, 0.066, 0.441, sol)
    q = face(r, g("bar"), "left")
    plate(q, 0, 0, 0.032, 17.43, 12.42, "A" if high else "B", "FIXED", slate, paper, False)
    q = face(r, g("tail"), "front")
    q.sleeve(0, 0, 0.021, 1.38, 2.88, 0.47, oxide, 0.061)
    q.bolt(0, 0, 0.046, 1.311, steelblue, 0.151)
    q.box(0, -6.16, 0.042, 8.63, 1.21, 0.058, sol, 0.016)
    q = face(r, g("tail"), "right")
    q.sleeve(-5.0, 0, 0.589, 3.46, 6.95, 1.742, hard, 0.293, n=6)
    q.sleeve(-5.0, 0, 1.994, 3.51, 5.12, 2.19, brass, 0.133, n=80)
    q.sleeve(-5.0, 0, 3.12, 3.55, 5.33, 0.74, oxide, 0.151, n=80)
    for j in (-1, 1):
        q.bolt(6.44, j * 5.21, 0.056, 2.11, oxide, 0.28)
        q = face(r, g("bridge"), "right")
        q.bolt(0, j * 4.73, 0.016, 1.815, hard, 0.492)
        q = face(r, g("tail"), "right")
    knurl(r, g("key"))
    rotor(Plane(r, g("thread"), "left"))
    p = Plane(r, g("stem"), "right")
    p.sleeve(0, 0, 1.86, 2.95, 4.52, 1.25, oxide, 0.117)
    p.disc(0, 0, -3.056, 2.87, 1.39, hard, 0.091)
    p = face(r, g("plate"), "front")
    for j in (-1, 1):
        p.bolt(0.12, j * 5.48, 0.011, 1.38, satin, 0.258)
    p = face(r, g("back"), "front")
    p.line(-1.68, 0, 1.68, 0, 0.046, 0.342, stop)
    p = face(r, g("plate"), "rear")
    # Pin constrained by paired guides; only decorate the exterior caps.
    for j in (-1, 1):
        t = face(r, g("way" + str(j)), "right")
        t.bolt(0, 0, 0.033, 1.142, hard, 0.157)
    # Datum lines are printed on the exposed edges, leaving the contact strips planar.
    for side in ("moving", "fixed"):
        z = face(r, g(side), "front")
        z.line(-0.62, 0.0, 0.62, 0.0, 0.027, 0.172, stop)
        for j in range(-7, 8):
            if j:
                z.line(-0.58, j, -0.008 if abs(j) != 5 else 0.392, j, 0.026, 0.08, etched)
    q = face(r, g("bridge"), "rear")
    for j in (-1, 1):
        for i in (-1, 1):
            q.bolt(i * 19.1, j * 4.91, 0.025, 1.825, hard, 0.243)


def rack(r):
    block = Plane(r, None, "top", (410.0, -391.0, 0.0), 6.6)
    q = block
    for i in (-1, 1):
        for j in (-1, 1):
            q.disc(i * 76.0, j * 64.0, 1.69, 8.62, 3.38, rubber, 0.812)
    q.box(0, 0, 8.77, 184.8, 158.1, 12.53, navy, 4.12)
    q.box(0, 0, 14.17, 179.11, 152.42, 7.57, oxide, 3.51)
    q.box(0, 0, 16.87, 172.63, 144.61, 5.37, foam, 2.51)
    for j in (-1, 1):
        q.box(89.51 * j, 0, 16.73, 5.21, 147.21, 18.62, navy, 1.88)
        q.box(0, 76.49 * j, 16.51, 181.52, 5.92, 18.52, navy, 2.01)
    for i in range(7):
        u = (i - 3) * 23.1
        if i != 2:
            ob = b.data.objects.new("1BA   •   reserve", r.byname["land"].data)
            b.context.scene.collection.objects.link(ob)
            q.shift(u, 3.42, 21.55, tilt=-90).attach(ob, "1BA")
            from .atelier import finish

            finish(ob, None, 0.0041)
        else:
            q.box(u, 3.42, 19.59, 14.22, 111.21, 0.32, rubber, 0.159)
        q.box(u, -62.33, 19.674, 17.31, 11.36, 0.193, navy if i != 2 else saffron, 0.091)
        q.label("0" + str(i + 1), u, -62.33, 19.805, 4.77, paper if i != 2 else jet, True)
        for j in (-1, 1):
            q.box(u + 8.87 * j, 3.42, 19.84, 1.43, 110.42, 3.59, slate, 0.626)
    plate(q, 0, 65.13, 19.58, 81.23, 10.01, "TENSILE    /    1BA", None, steelblue, paper)


def tensile(r):
    sample(r)
    platen(r)
    screen(r)
    for k in ("upper", "lower"):
        grips(r, k)
    rack(r)
