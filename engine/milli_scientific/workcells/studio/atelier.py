"""Centimetre-scale Cycles studio utilities for the four reproducible MILLI experiments.
The lighting rig, machined parts and typesetting tools extend the S01 look study.
"""

import math
import os
import random
from pathlib import Path
from math import radians as radians


from math import cos, pi, sin

import bpy as b
import bmesh as bm
from mathutils import Euler as Euler
from mathutils import Vector

from mathutils import Matrix as Matrix

rng = random.Random(222)
b.ops.wm.read_factory_settings(use_empty=True)
s = b.context.scene
s.render.engine = "CYCLES"
s.cycles.device = "CPU"
s.render.threads_mode = "FIXED"
s.render.threads = 8
s.cycles.use_denoising = True
s.cycles.max_bounces = 8
s.cycles.transparent_max_bounces = 10
s.cycles.adaptive_threshold = 0.025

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


def _font(path, windows_name):
    if os.name == "nt" and os.environ.get("MILLI_RANDOMIZATION_FILE"):
        path = str(Path(os.environ["WINDIR"]) / "Fonts" / windows_name)
    return b.data.fonts.load(path)


font = _font("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "arial.ttf")
bold = _font("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", "arialbd.ttf")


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
    mesh = b.data.meshes.new("Turned cylinder")
    geo = bm.new()
    bm.ops.create_cone(
        geo,
        cap_ends=True,
        cap_tris=False,
        segments=n,
        radius1=rad,
        radius2=rad,
        depth=h,
    )
    geo.to_mesh(mesh)
    geo.free()
    o = b.data.objects.new("Turned part", mesh)
    s.collection.objects.link(o)
    o.location = p
    o.rotation_euler = rot
    return finish(o, m, edge)


def ring(p, R, r, m, rot=X, n=88):
    v = []
    f = []
    S = 10
    for i in range(n):
        a = 2 * pi * i / n
        for j in range(S):
            q = 2 * pi * j / S
            v.append(((R + r * cos(q)) * cos(a), (R + r * cos(q)) * sin(a), r * sin(q)))
            u = i * S + j
            t = (i + 1) % n * S + j
            f.append((u, t, (i + 1) % n * S + (j + 1) % S, i * S + (j + 1) % S))
    o = arraymesh("Ring", v, f, [0] * len(f), [m])
    o.rotation_euler = rot
    o.location = p
    return o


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
    if len(points) > 2 and r > 0.06:
        # A tangent into a long flat cable run must not cross the work top.
        p3 = [Vector(q) for q in points]
        for i, node in enumerate(spl.bezier_points):
            p = p3[i]
            before = p3[i - 1] if i else p
            after = p3[i + 1] if i + 1 < len(p3) else p
            u = after - before
            if u.length < 1.0e-8:
                continue
            u.normalize()
            length_before = (p - before).length / 3.0
            t = (p - after).length / 3.0
            L = p - length_before * u
            H = p + t * u
            L.z = max(min(p.z, before.z), min(max(p.z, before.z), L.z))
            H.z = max(min(p.z, after.z), min(max(p.z, after.z), H.z))
            node.handle_left_type = "FREE"
            node.handle_right_type = "FREE"
            node.handle_left = L
            node.handle_right = H
    o = b.data.objects.new("cable", cu)
    s.collection.objects.link(o)
    return finish(o, m)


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

    direction.rotate(Euler(rot))
    cyl(p, r, 0.16, steel, rot, 0.025, 32)
    cyl(Vector(p) + direction * 0.081, r * 0.52, 0.006, void, rot, 0, 6)


def knurl(x, y, z, rad, h, m, rot=X, n=70):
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


def profile(name, xz, depth, front, m, bev=0):
    N = len(xz)
    v = [(x, y, z) for y in (front, front + depth) for x, z in xz]
    f = [tuple(range(N)), tuple(reversed(range(N, 2 * N)))]
    for j in range(N):
        k = (j + 1) % N
        f.append((k, j, j + N, k + N))
    o = arraymesh(name, v, f, [0] * len(f), [m])
    return finish(o, None, bev)


def rect(name, x, z, dx, dz, r, front, d, m, edge=0.017):
    seq = []
    for k, (a, b0) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1))):
        for n in range(8):
            q = (k + n / 7) * pi / 2
            seq.append((x + a * (dx / 2 - r) + r * cos(q), z + b0 * (dz / 2 - r) + r * sin(q)))
    return profile(name, seq, d, front, m, edge)


def radial(name, x, y, z, r0, r1, depth, m, phi=0, span=2 * pi, n=80, bevel=0.012):
    v = []
    f = []
    for i in range(n + 1):
        a = phi + i * span / n
        for radius, dy in ((r0, 0), (r1, 0), (r1, depth), (r0, depth)):
            v.append((x + radius * cos(a), y + dy, z + radius * sin(a)))
        if i:
            idx = 4 * i - 4
            for j in range(4):
                h = (j + 1) % 4
                f.append((idx + j, idx + h, idx + h + 4, idx + j + 4))
    if span < 2 * pi:
        f.extend([(3, 2, 1, 0), (4 * n, 4 * n + 1, 4 * n + 2, 4 * n + 3)])
    o = arraymesh(name, v, f, [0] * len(f), [m])
    return finish(o, None, bevel)


def group(start, position, rotation=(0, 0, 0)):
    group = b.data.objects.new("Fixture", None)
    objects = [o for o in s.collection.objects if o.name not in start]
    s.collection.objects.link(group)
    for o in objects:
        if o.parent is None:
            o.parent = group
    group.location = position
    group.rotation_euler = rotation
    return group


def now():
    return set(s.collection.objects.keys())


# File tray on the right, buffer to keep every loose sheet off the working surface.
char = mat("Offset ink", "263431", 0, 0.79)
fine = mat("Ruling", "8B9791", 0, 0.82)
felt = mat("Cloth binding", "124946", 0, 0.69, 68)
ivory = mat("Uncoated paper", "F5F0E2", 0, 0.82, 22)
vellum = mat("Bond paper", "E4DDC5", 0, 0.79, 41)
buff = mat("Manila", "C59F64", 0, 0.7, 49)
tab = mat("Index tabs", "E99946", 0, 0.55, 33)
inkblue = mat("Pen ink", "1C427D", 0, 0.72)
lilac = mat("Blue stock", "86AEB2", 0, 0.68)
tape = mat("Tape", "E8CAA0", 0, 0.77, 51)
leather = mat("Oxblood leather", "773C29", 0, 0.46, 17)
pet = mat("PET pocket", "F6FAFA", 0, 0.105, 0, 0, 0.96)
pet.node_tree.nodes.get("Principled BSDF").inputs["IOR"].default_value = 1.30
italic = _font("/usr/share/fonts/truetype/liberation/LiberationSerif-Italic.ttf", "timesi.ttf")


def written(t, x, y, z, size, m=char, ang=0, strong=False, left=False, hand=False):
    o = txt(t, (x, y, z), size, m, (0, 0, ang), strong)
    o.data.space_character = 1
    if left:
        o.data.align_x = "LEFT"
    if hand:
        o.data.offset = 0.0045
        o.data.font = italic
        o.data.shear = 0.084
    return o


def stroke(x0, y0, x1, y1, z, r=0.012, m=char):
    dx = x1 - x0
    dy = y1 - y0
    box(
        ((x0 + x1) / 2, (y0 + y1) / 2, z),
        ((dx * dx + dy * dy) ** 0.5, r, 0.002),
        m,
        0,
        (0, 0, math.atan2(dy, dx)),
    )


def sphere(p, r, m):
    mesh = b.data.meshes.new("Ball")
    geo = bm.new()
    bm.ops.create_uvsphere(geo, u_segments=40, v_segments=28, radius=r)
    geo.to_mesh(mesh)
    geo.free()
    mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    o = b.data.objects.new("Ball", mesh)
    s.collection.objects.link(o)
    o.location = p
    return finish(o, m)


def parent(o, frame):
    """o is authored in the parent frame, with its own local matrix intact."""
    o.parent = frame
    return o


def coat(m, amount=0.28, rough=0.25):
    p = m.node_tree.nodes.get("Principled BSDF")
    p.inputs["Coat Weight"].default_value = amount
    p.inputs["Coat Roughness"].default_value = rough
    return m


def reftexture(name, path):
    m = mat(name, "F5F4EC", 0, 0.52)
    nt = m.node_tree
    tex = nt.nodes.new("ShaderNodeTexImage")
    tex.image = b.data.images.load(str(path))
    nt.links.new(tex.outputs["Color"], nt.nodes.get("Principled BSDF").inputs["Base Color"])
    return m


def grain_stone(name, colors, scale=12, rough=0.39):
    m = mat(name, colors[0], 0.04, rough, 21)
    nt = m.node_tree
    bs = nt.nodes.get("Principled BSDF")
    tg = nt.nodes.new("ShaderNodeTexCoord")
    n = nt.nodes.new("ShaderNodeTexNoise")
    n.inputs["Scale"].default_value = scale
    n.inputs["Detail"].default_value = 4.0
    n.inputs["Roughness"].default_value = 0.63
    nt.links.new(tg.outputs["Object"], n.inputs["Vector"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    col = ramp.color_ramp
    col.elements[0].position = 0.29
    col.elements[0].color = rgb(colors[0])
    col.elements[1].position = 0.72
    col.elements[1].color = rgb(colors[-1])
    for i, c in enumerate(colors[1:-1], 1):
        col.elements.new(0.29 + 0.43 * i / (len(colors) - 1)).color = rgb(c)
    nt.links.new(n.outputs[0], ramp.inputs[0])
    nt.links.new(ramp.outputs[0], bs.inputs["Base Color"])
    return m
