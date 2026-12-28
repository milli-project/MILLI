"""Instantiate the actual MILLI meshes and the captured visual geoms in Cycles."""

from .atelier import (
    Matrix,
    Vector,
    al,
    amber,
    b,
    black,
    bm,
    box,
    coal,
    coat,
    cyl,
    finish,
    grain_stone,
    ivory,
    mat,
    paper,
    reftexture,
    rubber,
    s,
    sphere,
    steel,
    zero,
)
import numpy as np
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# This is a basis change, not a camera dependent correction.
WORLD = Matrix(((0.0, -1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0)))
baywhite = coat(mat("Gelled composite shell", "E5E7E2", 0.09, 0.34, 38), 0.30, 0.19)
paint = coat(mat("Enamel white", "F4F5F1", 0.10, 0.32, 27), 0.21, 0.28)
armpaint = coat(mat("Quartz satin casting", "91969B", 0.36, 0.36, 27), 0.11, 0.26)
arminset = mat("Soft black TPU", "272A2B", 0.05, 0.56, 40)
pipred = coat(mat("Piper vermilion", "BB2D1E", 0.19, 0.32, 23), 0.21, 0.16)
capblue = mat("Franka blue", "2087BC", 0.35, 0.25)
bluegreen = mat("Instrument teal", "166666", 0.33, 0.33, 38)
emerald = mat("Status lamp", "23BF84", 0.09, 0.29, 0, 0.85)
lens = mat("AR film", "152B42", 0.57, 0.09, 0, 0.03, 0.27)
steel2 = mat("PVD / turned", "B0B4B6", 0.84, 0.28, 47)
navy = mat("Powder coat indigo", "223D4E", 0.41, 0.30, 38)
dial = reftexture("Enamel dial / 0.01 mm", ROOT / "S11/s11_face.png")
stone = grain_stone("Honed diabase", ["0D0E10", "16191D", "252B2E", "41474B", "888583"], 10, 0.28)
pointer = mat("Black hand", "14171C", 0.32, 0.39)
cadmium = mat("Secondary hand", "CD281D", 0.22, 0.43)
clear = mat("Watch glass", "FCFDFF", 0, 0.022, 0, 0, 1.0)
clear.node_tree.nodes.get("Principled BSDF").inputs["IOR"].default_value = 1.45
silver = mat("Front surface Ag", "F5F4F1", 1.0, 0.036)
brass = mat("Satin brass", "D4AB65", 0.83, 0.24, 35)
pan = mat("Glass filled polymer", "343C43", 0.07, 0.44, 39)
shell = mat("3D printed ABS", "D6D6C9", 0.04, 0.41, 31)
shellbase = mat("PC base", "25383A", 0.14, 0.48, 33)
dot = mat("LCD reflective ink", "142628", 0, 0.42)
lcd = mat("Transflective LCD", "A2CCB6", 0.05, 0.29, 0, 0.26)
glass_colors = ("2A946F", "C88C43", "3557A3", "147B7E", "B7242E", "D46722")
coatings = [mat("Interference coating " + c, c, 0.55, 0.13, 0, 0.046, 0.48) for c in glass_colors]
robots = {
    "white": paint,
    "off_white": baywhite,
    "black": arminset,
    "light_blue": capblue,
    "green": emerald,
    "gray_mat": armpaint,
    "dark_gray_mat": coal,
    "darker_gray_mat": black,
    "white_mat": paint,
    "black_mat": rubber,
    "red_mat": pipred,
    "light_medium_gray_mat": al,
    "light_gray_mat": al,
}
mats = {
    "s11_stone": stone,
    "s11_tin": steel2,
    "s11_navy": navy,
    "s11_graphite": black,
    "s11_chrome": steel,
    "s11_glass": clear,
    "s11_ivory": ivory,
    "s11_face": dial,
    "s11_ink": pointer,
    "s11_brass": brass,
    "s11_red": cadmium,
    "shell": shellbase,
    "polymer": shell,
    "tray": pan,
    "brass": brass,
    "steel": steel2,
    "chrome": steel,
    "window": lcd,
    "mark": ivory,
    "graphite": coal,
    "teal": bluegreen,
    "uc2/steel": steel,
    "uc2/boot": rubber,
    "uc2/mirror": silver,
    "uc2/graphite": black,
    "uc2/teal": bluegreen,
    "uc2/glass": lens,
    "uc2/amber": amber,
}


leaves = [
    mat("Blackened iris shim " + str(i), tone, 0.62, 0.41 + 0.018 * (i % 3), 28)
    for i, tone in enumerate(("3F4348", "4A4F50", "444C4E", "383F43", "444A4F", "3C4245", "494F53"))
]


def finish_for(v):
    n, d = v["name"], v["material"]
    if d.startswith("lab-"):
        from .surfaces import surface

        return surface(v)
    if v["robot"] or n.startswith("head_"):
        if d:
            return robots.get(d, armpaint)
        k = v.get("mesh", "")
        if "lens" in k:
            return lens
        if "housing0" in k:
            return arminset
        return steel2 if "bracket" in k else black
    if n.startswith("LCD/"):
        return dot
    if n.endswith(("rod", "rod_v", "-lock", "-barrel", "-shell", "bearing", "pivot", "/handle")):
        return steel
    if n.startswith("s01_visual"):
        j = int(n[10:])
        return al if j in [2, 4, 5] else black if j in (0, 11) else coal
    if n.startswith("s01_coating"):
        return coatings[int(n[-1]) - 1]
    if n.startswith(("s01_stamp", "s01_capname", "s01_tick")):
        return paper
    if n.startswith(("s11_screw", "s11_feed_strip", "s11_side_cap", "s11_feed_sled", "s01_post")):
        return steel2
    if n.startswith(("s11_feed_tab", "s11_side", "s11_rail")):
        return navy
    if n.endswith(("/screen", "target")):
        return ivory
    if "gate/Leaf" in v.get("mesh", ""):
        return leaves[int(n[-1])]
    if "gate/Wheel" in v.get("mesh", ""):
        return bluegreen
    if n in ("s05_emitter", "lens", "photodiode"):
        return lens
    if n in ("s01_collar", "connector", "s01_cap"):
        return al
    return mats.get(d, black)


def triangles(db, v, matl):
    k = v["shape"]
    n = v["name"]
    vertices = db["v" + k] * 0.1
    faces = db["f" + k]
    me = b.data.meshes.new(v.get("mesh", n))
    me.from_pydata(vertices.tolist(), [], faces.tolist())
    me.update()
    if "uv" + k in db:
        tex = db["uv" + k].copy()
        # The MuJoCo asset stores texture coordinates from the image top.
        tex[..., 1] = 1.0 - tex[..., 1]
        uv = me.uv_layers.new(name="Dial")
        uv.data.foreach_set("uv", np.ravel(tex).astype(np.float32))
    # Original OBJ normals are split across material seams. Rejoin *coincident*
    # vertices within the same mesh only, preserving sharp seams and UV loops.
    if not (n.startswith("s01_stamp") or n == "s01_capname"):
        bt = bm.new()
        bt.from_mesh(me)
        bm.ops.remove_doubles(bt, verts=bt.verts[:], dist=0.000002)
        bt.to_mesh(me)
        bt.free()
        me.update()
        me.polygons.foreach_set("use_smooth", np.ones(len(me.polygons), dtype=bool))
        me.set_sharp_from_angle(angle=0.53 if v["robot"] else 0.39)
    o = b.data.objects.new(n, me)
    s.collection.objects.link(o)
    r = 0
    if not v["robot"] and n not in ("s01_capname", "s11_center_scale", "s11_movable_scale"):
        r = 0.009 if n.startswith(("s11_lug", "s11_rim")) else 0.0
        if n in ("bed/visual", "Top/visual", "Base/visual"):
            r = 0.027
        if n.endswith(("/foot", "/stand", "/plate")):
            r = 0.012
    finish(o, matl, r)
    if r:
        md = o.modifiers[0]
        md.angle_limit = 0.52
    return o


def primitive(v, m):
    a, d, h = np.asarray(v["size"]) * 0.1
    t = v["type"]
    if t == 6:
        r = min(0.02, min(a, d, h) * 0.18)
        if v["name"] in ("s11_granite", "weight/handle/visible", "s11_feed_tab", "s11_foot"):
            r = 0.066
        if v["name"] == "display/bezel":
            r = 0.063
        return box(zero, (2 * a, 2 * d, 2 * h), m, r)
    if t == 5:
        r = min(a * 0.09, d * 0.21, 0.031)
        if v["name"] in ("weight/foot/visible", "weight/shoulder/visible"):
            r = 0.048
        return cyl(zero, a, 2 * d, m, edge=r, n=80 if a > 0.15 else 32)
    if t == 3:
        from .surfaces import capsule

        return capsule(a, d, m)
    if t == 2:
        return sphere(zero, a, m)
    raise ValueError(v)


class Rig:
    """All displayed positions come from the unmodified geom_xpos/geom_xmat streams."""

    def __init__(self, path):
        self.root = path
        self.ep = json.loads((path / "frames.json").read_text())
        self.key = self.ep["key"]
        self.catalog = json.loads((path / "geometry.json").read_text())
        with np.load(path / "poses.npz") as states:
            self.ticks = states["tick"]
            self.ids = states["geom"]
            self.poses = states["world"]
        self.items = {}
        self.byname = {}
        self.aux = []
        self.names = {}
        self.nodes = {}
        overrides = {}
        if self.ep.get("visual_profile") in ("science-reference-v1", "science-reference-v2"):
            from .component_specs import PARTS
            if self.key not in PARTS:
                raise ValueError("No Scientific reference for this workcell")
        elif "visual_profile" in self.ep:
            if self.key != "S26" or self.ep["visual_profile"] not in (
                "s26-print-v1", "s26-print-v2", "s26-print-v3", "s26-print-v4"
            ):
                raise ValueError("Unsupported Scientific visual profile")
            from .scale_finish import printed_scale
            overrides = printed_scale(self.ep["visual_profile"])
        with np.load(path / "meshes.npz") as db:
            for col, g in enumerate(self.ids):
                v = self.catalog[str(g)]
                n = v["name"]
                if os.getenv("MILLI_TRACE_DRAW"):
                    print("loading", col, n, flush=True)
                self.nodes.setdefault(n, []).append(col)
                if self.replace(v):
                    continue
                m = overrides[n] if n in overrides else finish_for(v)
                obj = triangles(db, v, m) if "shape" in v else primitive(v, m)
                obj.name = n + " · " + str(g)
                self.items[col] = obj
                self.byname[n] = obj
                self.names[col] = n
        if os.getenv("MILLI_TRACE_DRAW"):
            print("placing equipment", flush=True)
        self.apply("standby-0")

    def replace(self, v):
        n = v["name"]
        if self.key not in ("S01", "S05", "S11", "S26"):
            return n in ("desk", "fixture/register", "fixture/reference")
        # One machined breadboard replaces the uniform table visual.
        # S01 bore-box sectors are rebuilt as two true circular annuli.
        return (
            n in ("desk", "TAL220/envelope")
            or n.startswith("fixture/")
            or n.startswith(("iris", "detector-bore"))
            or (n.startswith("detector") and n.endswith(("shell", "rear")))
            or n == "photodiode"
        )

    def apply(self, event):
        tick = int(event) if str(event).isdigit() else self.ep["events"][event]
        row = int(np.argmin(np.abs(self.ticks - tick)))
        if self.ticks[row] != tick:
            raise ValueError(f"No pose registered at {tick}")
        self.tick = tick
        self.measure = self.ep["observations"][str(tick)]["data"]
        self.place(self.poses[row])
        return tick

    def place(self, transforms):
        if transforms.shape != (len(self.ids), 12):
            raise ValueError("incompatible world transforms")
        for col, obj in self.items.items():
            p = transforms[col]
            Q = WORLD @ Matrix(p[3:].reshape(3, 3))
            M = Q.to_4x4()
            M.translation = WORLD @ Vector(p[:3]) * 0.1
            obj.matrix_world = M
        for f in self.aux:
            f(self)
        b.context.view_layer.update()
