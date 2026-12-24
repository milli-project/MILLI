"""MILLI Scientific S01. Archived first study only, superseded by the NAS review, lengths in centimetres.

Render with Blender's Python runtime (bpy 4.5) and DejaVu fonts installed.
Example invocation: python hero.py 1440 16 archive-hero archive-wide
Use a dedicated output directory for the generated close and wide views.
The studio model is illustrative. It carries no simulation collision data.
"""

import os
import sys
from math import cos, pi, sin

import bpy as b
from mathutils import Vector

if len(sys.argv) != 5:
    raise SystemExit("usage: hero.py width samples detail_name wide_name")
b.ops.wm.read_factory_settings(use_empty=True)
s = b.context.scene
s.render.engine = "CYCLES"
s.cycles.device = "CPU"
s.render.threads_mode = "FIXED"
s.render.threads = 8
s.cycles.use_denoising = True
s.cycles.max_bounces = 6
s.cycles.samples = int(sys.argv[2])
s.cycles.adaptive_threshold = 0.025
s.cycles.sample_clamp_indirect = 4
s.render.resolution_x = int(sys.argv[1])
s.render.resolution_y = s.render.resolution_x * 9 // 16
s.render.resolution_percentage = 100
s.render.filepath = os.path.abspath(sys.argv[3] + ".png")
s.view_settings.view_transform = "AgX"
s.view_settings.look = "AgX - Medium High Contrast"
s.view_settings.exposure = 0.12
s.world = b.data.worlds.new("Soft bounce")
s.world.use_nodes = True
s.world.node_tree.nodes.get("Background").inputs[0].default_value = (
    0.16,
    0.19,
    0.23,
    1,
)
s.world.node_tree.nodes.get("Background").inputs[1].default_value = 0.35
X = (pi / 2, 0, 0)
Y = (0, pi / 2, 0)
zero = (0, 0, 0)


def rgb(code):
    return tuple((int(code[i : i + 2], 16) / 255) ** 2.2 for i in (0, 2, 4)) + (1,)


def mat(name, cc, met=0, rough=0.45, grain=0, light=0, glass=0):
    m = b.data.materials.new(name)
    m.use_nodes = True
    nt = m.node_tree
    bs = nt.nodes.get("Principled BSDF")

    def setp(k, v):
        bs.inputs[k].default_value = v

    setp("Base Color", rgb(cc))
    setp("Metallic", met)
    setp("Roughness", rough)
    if light:
        setp("Emission Color", rgb(cc))
        setp("Emission Strength", light)
    if glass:
        setp("Transmission Weight", glass)
        setp("Coat Weight", 0.42)
        setp("Coat Roughness", 0.035)
    if grain:
        new = nt.nodes.new
        link = nt.links.new
        n = new("ShaderNodeTexNoise")
        n.inputs["Scale"].default_value = grain
        n.inputs["Detail"].default_value = 2.5
        link(new("ShaderNodeTexCoord").outputs["Object"], n.inputs["Vector"])
        bump = new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = 0.24
        bump.inputs["Distance"].default_value = 0.006
        link(n.outputs["Fac"], bump.inputs["Height"])
        link(bump.outputs[0], bs.inputs["Normal"])
        mp = new("ShaderNodeMapRange")
        mp.inputs[3].default_value = max(0.04, rough - 0.12)
        mp.inputs[4].default_value = rough + 0.12
        link(n.outputs[0], mp.inputs[0])
        link(mp.outputs[0], bs.inputs["Roughness"])
    return m


black = mat("Graphite anodized", "273039", 0.81, 0.34, 40)
coal = mat("Hardcoat", "181E23", 0.74, 0.39, 57)
rubber = mat("Rubber", "13191C", 0, 0.61, 30)
void = mat("Holes", "090D0E", 0, 0.8)
al = mat("Aluminum", "B8BFC1", 0.85, 0.3, 35)
steel = mat("Stainless", "CDD0D0", 0.93, 0.16, 25)
deck = mat("Breadboard", "88979A", 0.76, 0.4, 28)
porc = mat("Painted steel", "E4E2D6", 0.13, 0.34, 23)
green = mat("Wall", "27544F", 0.03, 0.66, 2)
paper = mat("Markings", "E9E3D3", 0, 0.5)
amber = mat("Amber", "EF9E42", 0.35, 0.35)
copper = mat("Ball bearing brass", "CE934B", 0.74, 0.28)
blue = mat("Teal", "0B5254", 0.42, 0.31)
cable = mat("Shielded wire", "282E2D", 0, 0.45, 42)
label = mat("Lab tape", "E7D5A7", 0, 0.63)
led = mat("Power LED", "FFA442", 0, 0.28, 0, 2)
window = mat("Frosted daylight", "D7EEFF", 0, 0.5, 0, 3.2)
font = b.data.fonts.load("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
bold = b.data.fonts.load("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")


def finish(o, m, bevel=0):
    if m:
        o.data.materials.append(m)
    if bevel:
        mod = o.modifiers.new("Edge radius", "BEVEL")
        mod.width = bevel
        mod.segments = 3
        mod.harden_normals = True
        o.modifiers.new("Normals", "WEIGHTED_NORMAL")
    return o


def box(p, d, m, r=0.035, rot=zero):
    mesh = b.data.meshes.new("Milled housing")
    pts = [
        (d[0] * x * 0.5, d[1] * y * 0.5, d[2] * z * 0.5)
        for z in (-1, 1)
        for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]
    faces = [
        (3, 2, 1, 0),
        (4, 5, 6, 7),
        (0, 1, 5, 4),
        (1, 2, 6, 5),
        (2, 3, 7, 6),
        (3, 0, 4, 7),
    ]
    mesh.from_pydata(pts, [], faces)
    mesh.update()
    o = b.data.objects.new("Milled housing", mesh)
    s.collection.objects.link(o)
    o.location = p
    o.rotation_euler = rot
    return finish(o, m, r)


def cyl(p, rad, h, m, rot=zero, edge=0.025, n=64):
    b.ops.mesh.primitive_cylinder_add(
        vertices=n, radius=rad, depth=h, location=p, rotation=rot
    )
    return finish(b.context.object, m, edge)


def ring(p, R, r, m, rot=X, n=88):
    b.ops.mesh.primitive_torus_add(
        major_segments=n,
        minor_segments=12,
        major_radius=R,
        minor_radius=r,
        location=p,
        rotation=rot,
    )
    return finish(b.context.object, m)


def txt(t, p, size, m, rot=X, strong=False):
    cu = b.data.curves.new("print", "FONT")
    cu.body = t
    cu.size = size
    cu.space_character = 1.12
    cu.align_x = "CENTER"
    cu.align_y = "CENTER"
    cu.font = bold if strong else font
    o = b.data.objects.new("mark", cu)
    s.collection.objects.link(o)
    o.location = p
    o.rotation_euler = rot
    return finish(o, m)


def wire(points, r, m):
    cu = b.data.curves.new("cable", "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = r
    cu.bevel_resolution = 4
    spl = cu.splines.new("BEZIER")
    spl.bezier_points.add(len(points) - 1)
    for pt, p in zip(spl.bezier_points, points):
        pt.co = p
        pt.handle_right_type = "AUTO"
        pt.handle_left_type = "AUTO"
    o = b.data.objects.new("cable", cu)
    s.collection.objects.link(o)
    finish(o, m)


def point(o, t):
    o.rotation_euler = (Vector(t) - o.location).to_track_quat("-Z", "Y").to_euler()


def area(p, t, siz, watts, color):
    light = b.data.lights.new("softbox", "AREA")
    light.energy = watts
    light.shape = "RECTANGLE"
    light.size = siz[0]
    light.size_y = siz[1]
    light.color = rgb(color)[:3]
    o = b.data.objects.new("softbox", light)
    s.collection.objects.link(o)
    o.location = p
    point(o, t)


def arraymesh(name, verts, faces, mi, mats):
    me = b.data.meshes.new(name)
    me.from_pydata(verts, [], faces)
    me.update()
    for m in mats:
        me.materials.append(m)
    for f, i in zip(me.polygons, mi):
        f.material_index = i
    o = b.data.objects.new(name, me)
    s.collection.objects.link(o)
    return o


# Drilled breadboard, 25 mm pitch with recessed black walls and polished countersinks.
v = []
f = []
mi = []
N = 20
for i in range(-13, 14):
    for j in range(-7, 10):
        x, y = i * 2.5, j * 2.5
        base = len(v)
        for k, (radius, z) in enumerate(
            (
                (1.25, 0),
                (0.36, 0),
                (0.29, -0.075),
                (0.28, -0.21),
                (0.25, -0.25),
                (0.25, -0.87),
            )
        ):
            for u in range(N):
                a = (u / N) * 2 * pi + pi / 4
                rad = radius if k else radius / max(abs(sin(a)), abs(cos(a)))
                v.append((x + rad * cos(a), y + rad * sin(a), z))
                if k:
                    r = base + N * (k - 1)
                    A = r + u
                    B = r + (u + 1) % N
                    f.append((A, B, B + N, A + N))
                    mi.append([0, 0, 1, 2, 3, 2][k])
arraymesh("M6 board", v, f, mi, [deck, al, void, black])
box((0, 2.5, -2.05), (67.5, 42.5, 2.5), black, 0.18)
box((0, 5, -4.5), (180, 115, 2.4), green)


def cut(o, tool):
    md = o.modifiers.new("bore", "BOOLEAN")
    md.object = tool
    md.operation = "DIFFERENCE"
    md.solver = "EXACT"
    b.context.view_layer.objects.active = o
    b.ops.object.modifier_apply(modifier=md.name)
    b.data.objects.remove(tool, do_unlink=True)


def bolt(p, r=0.28, rot=zero):
    direction = Vector((0, 0, 1))
    from mathutils import Euler

    direction.rotate(Euler(rot))
    cyl(p, r, 0.16, steel, rot, 0.025, 32)
    cyl(Vector(p) + direction * 0.081, r * 0.52, 0.006, void, rot, 0, 6)


def knurl(x, y, z, rad, h, m, rot=X, n=70):
    from mathutils import Euler

    v = []
    f = []
    ix = []
    for dz in [-h / 2, h / 2]:
        for i in range(n * 2):
            a = pi * i / n
            r = rad - (i % 2) * 0.035
            q = Vector((r * cos(a), r * sin(a), dz))
            q.rotate(Euler(rot))
            v.append(q + Vector((x, y, z)))
    for i in range(2 * n):
        j = (i + 1) % (2 * n)
        f.append((i, j, j + 2 * n, i + 2 * n))
        ix.append(0)
    arraymesh("diamond grip", v, f, ix, [m])
    cyl((x, y, z), rad - 0.024, h + 0.05, m, rot, 0.03)


def post(x, y, z):
    box((x, y, 0.3), (5.9, 3.0, 0.6), black, 0.19)
    for d in [-2.5, 2.5]:
        cyl((x + d, y, 0.61), 0.45, 0.04, coal, zero, 0.015)
        bolt((x + d, y, 0.72), 0.35)
    cyl((x, y, 2.95), 1, 4.8, black, zero, 0.08)
    cyl((x, y, 0.86), 1.22, 0.37, coal, zero, 0.06)
    cyl((x, y, 5.15), 1.04, 0.46, coal, zero, 0.065)
    ring((x, y, 4.83), 0.99, 0.03, steel, zero)
    cyl((x, y, (z + 5.32) / 2), 0.635, z - 5.32, steel)
    cyl((x + 0.98, y, 4), 0.4, 1.2, steel, Y)
    knurl(x + 1.65, y, 4, 0.64, 0.82, coal, Y, 44)
    bolt((x + 2.12, y, 4), 0.29, Y)
    txt("MP-50", (x, y - 1.004, 2.53), 0.24, paper)


def filter_wheel(x, y, z):
    post(x, y + 1.1, z)
    cyl((x, y + 0.83, z), 1.73, 0.64, black, X, 0.09)
    wheel = cyl((x, y, z), 6.73, 1.22, None, X, 0, 192)
    spots = []
    for i in range(6):
        a = pi / 2 - i * pi / 3
        px = x + 4.59 * cos(a)
        pz = z + 4.59 * sin(a)
        spots.append((px, pz, a))
        cut(wheel, cyl((px, y, pz), 1.59, 2, None, X, 0, 80))
    finish(wheel, black, 0.055)
    for v1 in (-0.47, 0.42):
        ring((x, y + v1, z), 6.708, 0.032, coal)
    ring((x, y - 0.61, z), 6.42, 0.027, al)
    ring((x, y - 0.61, z), 2.08, 0.017, al)
    for i, (px, pz, a) in enumerate(spots):
        c = ["238A78", "B06929", "354D9D", "12748C", "882E43", "CE6A19"][i]
        glass = mat("Dichroic " + c, c, 0.58, 0.115, 0, 0.025, 0.52)
        cyl((px, y - 0.03, pz), 1.46, 0.24, glass, X, 0.018)
        for d in (-1, 1):
            ring((px, y + d * 0.21, pz), 1.477, 0.135, coal)
            ring((px, y + d * 0.36, pz), 1.44, 0.092, black)
            ring((px, y + d * 0.43, pz), 1.53, 0.038, steel)
            ring((px, y + d * 0.42, pz), 1.34, 0.052, coal)
            ring((px, y + d * 0.25, pz), 1.29, 0.035, black)
        for sg in [-1, 1]:
            box((px + sg * 1.435, y - 0.48, pz), (0.16, 0.065, 0.085), coal, 0.006)
        txt(
            str(i + 1),
            (x + 2.55 * cos(a), y - 0.614, z + 2.55 * sin(a)),
            0.59,
            paper,
            strong=True,
        )
        da = a + pi / 6
        bolt((x + 5.89 * cos(da), y - 0.64, z + 5.89 * sin(da)), 0.14, X)
    for i in range(120):
        a = 2 * pi * i / 120
        L = 0.29 if i % 10 == 0 else 0.11 if i % 5 == 0 else 0.065
        radius = 6.365 - L / 2
        box(
            (x + radius * cos(a), y - 0.615, z + radius * sin(a)),
            (L, 0.009, 0.022),
            amber if i % 10 == 0 else al,
            0,
            (0, -a, 0),
        )
    cyl((x, y - 0.67, z), 1.71, 0.26, coal, X, 0.035)
    ring((x, y - 0.80, z), 1.56, 0.016, copper)
    knurl(x, y - 1.06, z, 1.26, 0.57, black)
    cyl((x, y - 1.375, z), 1.125, 0.082, coal, X)
    txt("MILLI", (x, y - 1.42, z + 0.12), 0.51, paper, strong=True)
    txt("S  /  01", (x, y - 1.42, z - 0.29), 0.22, amber, strong=True)


filter_wheel(2.5, -1.1, 13.4)


def aperture(x, y, z):
    post(x, y, z - 2.32)
    for d, rr, th, m in [
        (0, 2.4, 0.46, black),
        (-0.38, 2.35, 0.15, coal),
        (-0.49, 2.17, 0.105, al),
        (-0.62, 2.03, 0.19, black),
        (-0.56, 1.75, 0.12, coal),
    ]:
        ring((x, y + d, z), rr, th, m)
    for j in range(5):
        ring((x, y - 0.55, z), 1.51 - 0.205 * j, 0.145, coal if j % 2 else black)
    ring((x, y - 0.528, z), 0.585, 0.064, copper)
    for j in range(32):
        a = pi * j / 16
        box(
            (x + 2.02 * cos(a), y - 0.811, z + 2.02 * sin(a)),
            (0.16 if j % 4 == 0 else 0.084, 0.008, 0.031),
            paper,
            0,
            (0, -a, 0),
        )
    cyl((x + 2.77, y, z), 0.12, 1.1, al, Y)
    knurl(x + 3.28, y, z, 0.34, 0.6, black, Y, 29)
    for i in range(3):
        a = 2 * pi * i / 3 + 0.2
        bolt((x + 2.41 * cos(a), y - 0.51, z + 2.41 * sin(a)), 0.14, X)


aperture(-12.5, 5, 10.7)
aperture(15.0, 7.5, 9.7)
wire(
    [
        (-21, 8, 0.24),
        (-16, 3, 0.24),
        (-14, -4, 0.24),
        (-10, -6, 0.25),
        (-4, -7, 0.22),
        (7, -11, 0.24),
        (12, -10, 0.24),
        (25, -14, 0.25),
    ],
    0.21,
    cable,
)
wire(
    [
        (15, 6, 0.18),
        (16, 5, 0.18),
        (16, -2, 0.18),
        (17, -7, 0.18),
        (23, -9, 0.17),
        (35, -6, 0.12),
    ],
    0.16,
    blue,
)
cyl((-7, -6.62, 0.29), 0.29, 1.68, label, (0, pi / 2, 0.151))
txt("23-B", (-7, -6.62, 0.59), 0.245, coal, (0, 0, 0.151), True)
# Laboratory at the window
box((0, 47, 22), (180, 1, 70), green)
box((-48, 21, 20), (1, 98, 70), green)
box((-47, 14, 31), (0.3, 65, 47), window)
for j in range(-2, 4):
    box((-46.5, j * 12, 31), (1.3, 1.3, 47), porc)
box((-45.7, 14, 7.4), (4.6, 67, 1.7), porc, 0.24)
for j in (14, 32, 54):
    box((-46.5, 14, j), (1.3, 66, 0.9), porc)
box((-12, 46.2, 22), (55, 0.75, 44), green)
for x in (-29, -10, 8, 27):
    box((x, 44, 29), (18.5, 4, 24), green, 0.36)
    box((x + 6.9, 41.2, 24), (0.46, 1.5, 6), steel, 0.15)
for x, y in [(-24, 35)]:
    for k in range(2):
        z = 1.95 + 10.4 * k
        for a in (-8, 8):
            for dy in (-6, 6):
                cyl((x + a, y + dy, z - 5.15), 0.78, 0.5, rubber, zero, 0.025)
        box((x, y, z), (22, 16, 10), porc, 0.65)
        box((x, y - 8, z), (20, 0.64, 8.4), al, 0.38)
        box((x - 3, y - 8.27, z), (10, 0.8, 5.5), coal, 0.24)
        txt([" 1.082  V", "0.048 mW"][k], (x - 3, y - 8.71, z), 1.38, led)
        for a in [4, 7]:
            cyl((x + a, y - 8.8, z), 1.18, 1.65, coal, X, 0.15)
            cyl((x + a, y - 9.67, z), 0.93, 0.15, al, X, 0.08)
        cyl((x + 8, y - 8.4, z + 2.8), 0.2, 0.19, led, X)

# Tall field of matte pine acoustic louvres and a single wall shelf.
for i in range(12):
    box((3.1 * i - 13, 39, 18), (1.3, 2, 42.6), green, 0.18)
box((21, 27, 18), (28, 16, 1.2), porc, 0.1)
for i in range(8):
    x = 7.5 + i * 3.1
    box((x, 26, 24), (3, 12, 11), [green, black, porc][i % 3], 0.3)
    box((x, 19.94, 25), (1.95, 0.2, 6), paper, 0.07)
    box((x, 19.76, 26), (1.95, 0.2, 0.47), [amber, blue][i % 2], 0.07)
    cyl((x, 19.87, 20.45), 0.47, 0.27, coal, X)
box((22, 28, 7), (29, 15, 21), green, 0.4)
for i in range(3):
    box((22, 20.35, 1.8 + 5.3 * i), (28.6, 0.8, 5.1), green, 0.1)
    box((22, 19.69, 3.25 + 5.3 * i), (15, 0.95, 0.4), al, 0.13)
for i in (0, 1):
    x = -20.6 + i * 2.7
    cyl((x, 26.38, 9.57), 0.71, 0.7, black, X)
    cyl((x, 25.71, 9.57), 0.56, 0.92, steel, X)
    cyl((x, 24.79, 9.57), 0.44, 1.03, coal, X)
    cyl((x, 24.24, 9.57), 0.48, 0.23, amber if i else black, X)
wire(
    [
        (-20.6, 24.24, 9.57),
        (-20.55, 20, 9.2),
        (-22, 16, 4),
        (-20, 13, 0.37),
        (-15, 10, 0.3),
        (-9, 11, 0.3),
        (2, 13, 0.3),
        (4.86, 12.6, 0.5),
    ],
    0.24,
    coal,
)
wire(
    [
        (-17.9, 24.24, 9.57),
        (-17.5, 19, 9),
        (-16, 16, 4),
        (-14, 13, 0.32),
        (-10, 12.5, 0.55),
    ],
    0.18,
    black,
)
for i in range(2):
    cyl((-10 + i * 15, 12.5, 0.26), 0.68, 0.5, steel)
    cyl((-10 + i * 15, 12.5, 0.58), 0.45, 0.45, copper)
    cyl((-10 + i * 15, 12.5, 0.9), 0.45, 0.3, black)
# Index flag
box((2.5, -0.02, 6.3), (1.75, 0.65, 2.05), coal, 0.16)
box((2.5, -0.99, 6.13), (1.71, 2.35, 1.02), black, 0.14)
box((2.5, -1.998, 6.77), (1.47, 0.25, 1.46), coal, 0.09)
arraymesh(
    "datum",
    [(2.19, -2.128, 6.85), (2.81, -2.128, 6.85), (2.5, -2.128, 7.38)],
    [(0, 1, 2)],
    [0],
    [amber],
)
txt("INDEX", (2.5, -2.134, 6.52), 0.234, paper, strong=True)
for j in range(3):
    ring((2.5, -0.938 + j * 0.11, 13.4), 6.74, 0.024, coal)
    ring((2.5, -1.89, 13.4), 1.48 + j * 0.035, 0.005, al)
for j in range(240):
    a = j / 120 * pi
    box(
        (2.5 + 6.713 * cos(a), -1.09, 13.4 + 6.713 * sin(a)),
        (0.05, 0.55, 0.062),
        coal,
        0.007,
        (0, -a, 0),
    )
# Instrument in foreground
for i in range(2):
    px = -5 + i * 2.75
    cyl((px, -13, 3), 0.7, 6, black)
    knurl(px, -13, 5.5, 0.78, 0.82, coal, zero)
    cyl((px, -13, 5.98), 0.5, 0.15, al)
    bolt((px, -13, 6.1), 0.34)
box((-3.62, -13, 2.3), (6.35, 4, 4.6), coal, 0.24)
box((-3.62, -15.01, 2.3), (5.8, 0.11, 3.92), black, 0.12)
txt("MILLI    /    DA-2", (-3.62, -15.079, 3.59), 0.41, paper)
for xx in (-5, -2.25):
    cyl((xx, -15.15, 2.04), 0.78, 0.24, steel, X)
    cyl((xx, -15.29, 2.04), 0.59, 0.13, coal, X)
    ring((xx, -15.385, 2.04), 0.39, 0.062, copper)
    txt("A" if xx < -4 else "B", (xx, -15.09, 0.81), 0.36, paper)
area((-15, -39, 9), (2.5, -1, 14), (2.9, 22), 2350, "FFF2DF")
area((-21, -40, 12), (2.5, -1, 14), (1.25, 18), 650, "B4EFFF")
area((-30, -8, 37), (0, 0, 6), (18, 29), 11200, "DDF1FF")
area((17, 6, 28), (1, 0, 7), (4, 19), 7600, "FFC781")
area((1, -24, 18), (0, 0, 9), (14, 23), 2000, "D0EFF8")
area((-6, 15, 22), (3, -5, 8), (6, 20), 3300, "D6F9FF")
c = b.data.cameras.new("Macro")
cam = b.data.objects.new("Macro", c)
s.collection.objects.link(cam)
s.camera = cam
cam.location = (23, -53, 27)
point(cam, (1.5, 0.2, 11.05))
c.lens = 53
c.dof.use_dof = True
c.dof.focus_distance = (Vector((2.5, -1.65, 13.4)) - cam.location).length
c.dof.aperture_fstop = 0.048
c.dof.aperture_blades = 8
print("Built scene", len(s.objects))

# Top-view details
for x, y in [(-22.5, -7.5), (22.5, -5), (10, -15), (-17.5, -15), (25, 10)]:
    cyl((x, y, 0.17), 0.54, 0.34, coal, zero, 0.07)
    bolt((x, y, 0.41), 0.32)
box((23, 0, 0.33), (8, 11, 0.66), black, 0.24, (0, 0, 0.13))
box((23, 0, 0.72), (7.7, 10.6, 0.13), label, 0.03, (0, 0, 0.13))
for i in range(13):
    box((23 + 0.1 * i, 3.7 - 0.59 * i, 0.79), (5.75, 0.026, 0.012), al, 0, (0, 0, 0.13))
txt("LAB  06", (22.45, 4.25, 0.81), 0.49, blue, (0, 0, 0.13), True)
wire([(20, 2, 0.942), (21, -1, 0.94), (22, -4, 0.94)], 0.15, coal)
wire([(20.53, 2.45, 0.94), (21.53, -0.55, 0.94), (22.53, -3.55, 0.94)], 0.15, copper)


def shot(name, width, samples, wide):
    if wide:
        cam.location = (31, -79, 40)
        point(cam, (0.1, 3, 9.45))
        c.lens = 46
        c.dof.aperture_fstop = 0.047
    else:
        cam.location = (23, -53, 27)
        point(cam, (1.5, 0.2, 11.05))
        c.lens = 53
        c.dof.aperture_fstop = 0.048
    c.dof.focus_distance = (Vector((2.5, -1.65, 13.4)) - cam.location).length
    s.cycles.samples = samples
    s.render.resolution_x = width
    s.render.resolution_y = width * 9 // 16
    s.render.filepath = os.path.abspath(name + ".png")
    b.ops.render.render(write_still=True)


shot(sys.argv[3], int(sys.argv[1]), int(sys.argv[2]), False)
shot(sys.argv[4], int(sys.argv[1]), int(sys.argv[2]), True)
