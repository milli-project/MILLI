"""Cycles workbench in millimetres, driven by compiled MuJoCo geometry.

The same surfaces serve the robot cameras and the separate review camera.
Only finishes, markings and the room outside the workspace are authored here.
"""
from math import cos, radians, sin

import bpy
from mathutils import Quaternion, Vector

from artkit import DIR, SCENE, disc, frame, mesh, paint, slab, tube, typeface, wire
from interior import area

_jacket = None
_links = []


def bench():
    world = SCENE.world = bpy.data.worlds.new("Assembly lab")
    world.use_nodes = True
    net = world.node_tree
    image = net.nodes.new("ShaderNodeTexEnvironment")
    image.image = bpy.data.images.load(str(DIR/"maps"/"studio_small_09_1k.hdr"))
    bg = net.nodes.get("Background")
    net.links.new(image.outputs[0], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = .21
    SCENE.view_settings.exposure = -1.85
    target = (367, 0, 25)
    area("Diffuser", (245, -353, 591), target, 17., 387, 249, (1., .96, .90))
    area("Inspection strip", (675, 154, 438), target, 7., 88, 411, (.85, .93, 1.))
    area("Soft return", (182, 444, 305), target, 2.2, 305, 191, (.98, 1., 1.))
    area("Overhead", (380, 0, 910), target, 2.5, 550, 590, (.96, .985, 1.))
    paint("powder", "DADEDB", .52, .16, grain=.009, scale=.48)
    paint("mat", "456563", .63, .035, grain=.023, scale=.35, pebble=True)
    paint("hardcoat", "323D49", .35, .67, grain=.003, scale=.2, anisotropy=.22)
    paint("satin", "9FA8AD", .395, .77, grain=.0013, scale=.16,
          stretch=(.073, 1., .94), anisotropy=.51)
    paint("turned", "B8BFC3", .31, .89, grain=.0003, scale=.19,
          stretch=(.11, .12, 1.), anisotropy=.39)
    paint("brass", "D9AA63", .315, .86, grain=.00028, scale=.22,
          stretch=(.18, .16, 1.), anisotropy=.47)
    paint("selector", "1D5790", .36, .095, grain=.007, scale=.24, coat=.24)
    paint("blue metal", "28649A", .36, .57, grain=.0033, scale=.21)
    paint("stop", "AE3726", .39, .48, grain=.003, scale=.23)
    paint("go", "1D8969", .37, .46, grain=.003, scale=.23)
    paint("yellow", "F6B623", .38, .05, coat=.13)
    paint("PBT", "24282C", .48, .04, grain=.003, scale=.15)
    paint("rubber roll", "272E33", .54, grain=.012, scale=.26, pebble=True)
    paint("cable", "263446", .42, .025, grain=.0055, scale=.18)
    paint("resist", "096358", .32, .12, coat=.38, grain=.001, scale=.16)
    paint("track", "1E7865", .34, .16, coat=.39)
    paint("mask", "117568", .38, .14)
    paint("tin", "BEBAB0", .28, .83, grain=.0005, scale=.10)
    paint("silk", "E6E7D8", .5, .03)
    # Keep the cabinet, extrusions and floor beyond the simulated working surface.
    slab(None, "powder", (960, 0, 270), (35, 2600, 2050))
    slab(None, "powder", (280, 867, 270), (2300, 32, 2050))
    slab(None, "powder", (280, -867, 270), (2300, 32, 2050))
    slab(None, "cast", (335, 0, -745), (2900, 2800, 30))
    slab(None, "powder", (285, 0, -56), (1172, 1260, 52), edge=4.)
    slab(None, "hardcoat", (-105, 0, -15.2), (392, 1260, 29.6), edge=1.)
    for y in (-558, -185, 185, 558):
        slab(None, "satin", (921, y, 211), (41, 40, 1130), 2., edge=.3)
        slab(None, "darksteel", (900, y, 211), (1.1, 6.5, 1130))
    for z in (38, 373):
        slab(None, "satin", (919, 0, z), (39, 1520, 39), edge=.7)
        slab(None, "hardcoat", (899, 0, z), (1.1, 1520, 5.2))


def finish(task, g):
    n = g["name"]
    head = n.partition("/")[0]
    if n == "desk/top":
        return "mat"
    if n.startswith("icsp/"):
        return "PBT" if "nylon" in n else "brass"
    if n.startswith(("eye/", "ferrule/", "sleeve/barrel", "sleeve/flange", "sleeve/land")):
        return "brass"
    if n == "fin" or n.endswith("/cap") and head == "blue":
        return "selector"
    if n == "detent/ball":
        return "chrome"
    if n.startswith("cam/"):
        return "PBT"
    if head == "roller":
        return "rubber roll"
    if head in ("boot", "rib") or n.endswith("/mat"):
        return "rubber"
    if head == "bearing":
        return "brass"
    if head in ("hub", "journal", "spindle_tip") or n.startswith("payload/bolt"):
        return "turned"
    if head == "seal" or n == "payload/gasket":
        return "rubber"
    if head in ("pcb", "laminate", "bore"):
        return "resist"
    if head in ("leg", "land", "termination"):
        return "tin"
    if head in ("ic", "chip"):
        return "PBT"
    if n.endswith(("/shaft", "/seat")) or head in ("shank", "endstop", "fastener", "washer"):
        return "turned"
    if head == "mark" and g["rgb"][0] < .6 or "slot" in n or head == "tick":
        return "ink"
    r, green, b = g["rgb"]
    if r > .66 and green > .43 and b < .4:
        return "yellow" if green > .65 else "brass"
    if green > .4 and r < .27 and green > b:
        return "go"
    if r > .5 and green < .3:
        return "stop"
    if b > .45 and r < .27:
        return "blue metal"
    if min(r, green, b) > .83:
        return "silk"
    if min(r, green, b) > .4:
        return "satin"
    if head in ("handle", "sleeve", "payload"):
        return "blue metal"
    if head in ("case", "carrier") and task == "inspect":
        return "PBT"
    return "hardcoat"


def solid(task, root, g):
    name, kind = g["name"], g["kind"]
    p, half, q = g["xyz"], g["half"], Quaternion(g["quat"])
    k = finish(task, g)
    if kind == "mesh":
        # Keep the actual bore and lead-in facets. A cosmetic bevel on every
        # convex cell of a through-hole would create 24 or 48 artificial seams.
        edge = .009 if name.startswith("icsp/") else 0.
        obj = mesh(root, k, g["vertices"], g["faces"], p, q, edge, smooth=27.)
    elif kind == "box":
        x, y, z = half
        edge = min(.17, .21*min(half))
        if name.startswith(("mark/", "tick/", "index/", "slot/", "pcb/", "carrier/", "laminate/")):
            edge = 0.
        if name in ("handle", "payload", "sleeve", "case") or name.endswith("/cap"):
            edge = .45
        obj = slab(root, k, p, (2*x, 2*y, 2*z), edge=edge, rot=q)
    elif kind == "cylinder":
        r, h, _ = half
        obj = disc(root, k, p, r, h*2, edge=min(.16, h*.21, r*.09), rot=q)
    elif kind == "sphere":
        bpy.ops.mesh.primitive_uv_sphere_add(segments=48, ring_count=32, radius=half[0]*.001)
        obj = bpy.context.object
        obj.parent = root
        obj.location = Vector(p)*.001
        obj.data.materials.append(bpy.data.materials[k])
        for poly in obj.data.polygons:
            poly.use_smooth = True
    else:
        raise ValueError(f"Unexpected visible {kind} on {name}")
    obj.name = name


def markings(task, root, g):
    name, p = g["name"], g["xyz"]
    x, y, z = p
    top = z+g["half"][2]
    if name.startswith("mark/"):
        a = int(name.split("/")[1])
        if task == "index" or a % 20 == 0:
            t = radians(a)
            typeface(root, str(a), "ink", (37.6*cos(t), 37.6*sin(t), 18.015),
                     4.25, (0, 0, a+90), weight=.02)
    if name == "bezel":
        for radius in (40.3, 56.4):
            tube(root, "darksteel", (0, 0, 18.006), radius, radius+.12, .012)
        typeface(root, "INDEX" if task == "index" else "ADJUST", "ink",
                 (-35, 26, 18.017), 3., (0, 0, -90))
    if name == "fixture/plate":
        typeface(root, "BUSHING  /  14", "silk", (46, -38, top+.016), 4.3, (0, 0, 90), weight=.035)
    if name == "eye/0":
        # Recover the machined size directly from the compiled through-hole.
        bore = min((y*y+(z-34)**2)**.5 for x, y, z in g["vertices"])*cos(radians(7.5))
        for side in (-1, 1):
            tube(root, "darksteel", (side*6.006, 0, 34), 18.05, 18.18, .012,
                 rot=(0, 90, 0))
            typeface(root, "Ø%g" % round(2*bore, 1), "ink", (side*6.014, 0, 48.9),
                     3.45, (90, 0, side*90), weight=.04)
    if name == "sleeve":
        typeface(root, "CRIMP  08", "silk", (0, 0, top+.018), 3.05, weight=.02)
        for u in (-8., 8.):
            slab(root, "hardcoat", (0, u, top+.008), (23., .4, .016))
    if name in ("socket/wall0", "blind/wall0"):
        typeface(root, "SQ   16", "silk", (20, 0, 26.016), 4., (0, 0, 90), weight=.04)
        for u in (-1, 1):
            for v in (-1, 1):
                slab(root, "silk", (u*14, v*11.95, 26.008), (4.4, .18, .016))
                slab(root, "silk", (u*11.95, v*14, 26.008), (.18, 4.4, .016))
    if name.startswith(("bolt/", "mount/", "guide/screw/")) and g["kind"] == "cylinder":
        r, h, _ = g["half"]
        disc(root, "blackout", (x, y, z+h+.004), r*.47, .012, n=6)
    if name == "label":
        typeface(root, "B–14", "ink", (3., 0, top+.012), 2.5, (0, 0, 90))
        for i, w in enumerate((.3, .45, .18, .25, .6, .15, .4, .2, .36)):
            slab(root, "ink", (-2.2, -3.5+i*.86, top+.01), (4.4, w, .02))
    if name.startswith("tick/"):
        value = int(name.split("/")[1])
        if value % 10 == 0:
            typeface(root, str(value), "ink", (-56, y, 22.018), 3.1, (0, 0, 90), weight=.034)
    if name.endswith("/cap"):
        typeface(root, {"red": "R", "blue": "B", "green": "G"}[name.split("/")[0]],
                 "silk", (0, 0, top+.016), 7., (0, 0, 90), weight=.08)
    if name == "face":
        typeface(root, "LINEAR   /   mm", "ink", (-28, -71, 22.018), 4.3, (0, 0, 90), weight=.04)
        typeface(root, "X", "ink", (-27, 54, 22.018), 4.5, (0, 0, 90), weight=.04)
        for i, y_key in enumerate((-79., 0., 79.), 1):
            typeface(root, "S0"+str(i), "ink", (0., y_key, 22.018),
                     4.55, (0, 0, 90), weight=.044)
            slab(root, "ink", (48., y_key, 22.012), (.28, 34., .024))
        slab(root, "ink", (-5., 0, 22.012), (.24, 193., .024))
    if name.startswith("pcb/"):
        board_print(root)
    if name.startswith("chip/"):
        typeface(root, "102", "silk", (x, y, top+.012), .81)
    if name.startswith("ic/"):
        disc(root, "ink", (x-1.21, y+1.85, top+.006), .24, .014)
        typeface(root, "24C02", "silk", (x, y, top+.012), 1.06, (0, 0, 90))


def board_print(root):
    # Solder-mask relief, silkscreen and copper stay in the moving carrier frame.
    for j in range(3):
        y = 3.*(j-1)
        typeface(root, "R"+str(j+1), "silk", (-13, y, 12.016), 1.)
        wire(root, "track", [(-7.6, y, 12.01), (-5.2, y, 12.01),
                              (-4.1, y*.8467, 12.01), (-1.27, y*.8467, 12.01)], .078, soft=False)
        wire(root, "track", [(1.27, y*.8467, 12.01), (3., y*.8467, 12.01),
                              (4.3, (j-1.5)*1.27, 12.01), (5.2, (j-1.5)*1.27, 12.01)], .071, soft=False)
    for x, y in ((-5, 6), (4, -5), (-6, -8), (8, 6), (-3.4, -1.85), (3.4, 1.85)):
        disc(root, "brass", (x, y, 12.013), .39, .023)
        disc(root, "ink", (x, y, 12.031), .215, .016)
    for x, y, dx, dy in ((0, -4.18, 5.86, .13), (0, 4.18, 5.86, .13),
                         (2.91, 0, .13, 8.45), (-2.91, 0, .13, 8.45)):
        slab(root, "silk", (x, y, 12.02), (dx, dy, .025))
    typeface(root, "J1", "silk", (0, 5.54, 12.015), 1.34)
    typeface(root, "U1", "silk", (8., -3.8, 12.015), 1.19)
    typeface(root, "ICT   /   P2.54", "silk", (0, -8.6, 12.015), 1.53)


def build(layout):
    global _jacket
    for g in layout["parts"]:
        if g["name"].startswith("jacket/"):
            _links.append(g)
            continue
        parent = None if g["body"] == "world" else frame(g["body"])
        solid(layout["task"], parent, g)
        markings(layout["task"], parent, g)
    if _links:
        _links.sort(key=lambda g: int(g["name"].split("/")[1]))
        _jacket = wire(None, "cable", [(i, 0, 0) for i in range(len(_links)+1)],
                       _links[0]["half"][0], soft=False)
        _jacket.data.bevel_resolution = 5


def update(poses):
    if _jacket is None:
        return
    # Sweep along the actual articulated centreline. No fitted spline can
    # shortcut the eye or change the material length between two joints.
    points = _jacket.data.splines[0].points
    for i, g in enumerate(_links):
        xyz, q = poses[g["body"]]
        points[i].co = (*xyz, 1.)
    end = Vector(xyz) + Quaternion(q) @ (Vector(g["xyz"])*.002)
    points[-1].co = (*end, 1.)
