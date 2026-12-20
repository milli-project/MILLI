"""Environment-only side bench for the six laboratories.

Use this module on an opened archival file. No reset, no changes to original
geometry, camera transforms, sensors, actions or animation. Coordinates are
centimetres about the top of the service counter, out of the arm envelope.
"""

from math import sin, cos, pi
import random
import bpy as b
import bmesh
from mathutils import Vector, Matrix, Euler

Z = (0.0, 0.0, 0.0)
X = (pi / 2, 0.0, 0.0)
Y = (0.0, pi / 2, 0.0)
NAMES = ("Optics", "Microscopy", "Metrology", "Electronics", "Materials", "Mechanics")
COLORS = (
    ("ebony", "111A1D", 0, 0.68),
    ("black", "283238", 0.69, 0.33),
    ("coal", "1C2329", 0.21, 0.51),
    ("rubber", "182021", 0, 0.69),
    ("ally", "B1B5B6", 0.86, 0.34),
    ("chrome", "DAE0DD", 0.90, 0.19),
    ("brass", "DB9942", 0.79, 0.29),
    ("sage", "377469", 0.29, 0.38),
    ("blue", "244A60", 0.26, 0.41),
    ("red", "BC4034", 0.12, 0.41),
    ("ochre", "E6A247", 0.11, 0.45),
    ("light", "E6E2D2", 0.11, 0.34),
    ("ivory", "F4EEE1", 0, 0.75),
    ("clay", "AE633A", 0, 0.73),
    ("veil", "C7CCBC", 0.09, 0.66),
    ("cedar", "6C3E29", 0, 0.4),
    ("ash", "7D8885", 0.34, 0.43),
    ("felt", "203D37", 0, 0.9),
    ("glove", "94ACC4", 0.05, 0.48),
    ("lake", "173945", 0.43, 0.21),
    ("ink", "1A3046", 0, 0.69),
    ("teal", "275958", 0.09, 0.41),
    ("umber", "AA7645", 0.1, 0.58),
    ("cork", "CFC19C", 0, 0.78),
    ("ice", "9AB8BD", 0.42, 0.26),
    ("plate", "324342", 0.35, 0.45),
    ("aqua", "0A9889", 0.39, 0.39),
    ("mask", "EFF9F5", 0, 0.4, 0.65),
    ("amber", "FFAB56", 0, 0.26, 1.65),
    ("warm", "FDE9B4", 0, 0.43, 4.5),
    ("screen", "0B1414", 0.23, 0.21),
    ("volt", "74CFBD", 0, 0.19, 1.1),
)


def rgb(code):
    return tuple((int(code[i : i + 2], 16) / 255.0) ** 2.2 for i in (0, 2, 4))


def texture(name, colour, metal, rough, power=0.0):
    m = b.data.materials.new("Side bench / " + name)
    m.use_nodes = True
    n = m.node_tree.nodes
    L = m.node_tree.links.new
    p = n.get("Principled BSDF")

    def assign(k, v):
        p.inputs[k].default_value = v

    assign("Base Color", (*rgb(colour), 1.0))
    assign("Metallic", metal)
    assign("Roughness", rough)
    if power:
        assign("Emission Color", (*rgb(colour), 1.0))
        assign("Emission Strength", power)
    elif name != "screen":
        scale = (
            16
            if name in ("cedar", "cork", "clay", "plate", "umber")
            else (37 if metal >= 0.4 else 50)
        )
        noise = n.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = scale
        noise.inputs["Detail"].default_value = 3.0
        space = n.new("ShaderNodeTexCoord").outputs["Object"]
        if name in ("ally", "cedar", "umber"):
            stretch = n.new("ShaderNodeVectorMath")
            stretch.operation = "MULTIPLY"
            stretch.inputs[1].default_value = (0.04, 0.63, 1.48)
            L(space, stretch.inputs[0])
            space = stretch.outputs[0]
        L(space, noise.inputs["Vector"])
        roughness = n.new("ShaderNodeMapRange")
        roughness.inputs[3].default_value = max(0.07, rough - 0.13)
        roughness.inputs[4].default_value = min(1.0, rough + 0.13)
        L(noise.outputs["Fac"], roughness.inputs[0])
        L(roughness.outputs[0], p.inputs["Roughness"])
        bump = n.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = 0.17
        bump.inputs["Distance"].default_value = 0.003 if metal > 0.4 else 0.009
        L(noise.outputs["Fac"], bump.inputs["Height"])
        L(bump.outputs[0], p.inputs["Normal"])
        if name in ("plate", "cedar", "umber", "felt"):
            ramp = n.new("ShaderNodeValToRGB")
            for i, f in enumerate((0.40, 1.32)):
                e = ramp.color_ramp.elements[i]
                e.position = (0.26, 0.73)[i]
                e.color = (*(c * f for c in rgb(colour)), 1)
            L(noise.outputs["Fac"], ramp.inputs[0])
            L(ramp.outputs[0], p.inputs["Base Color"])
    return m


class Bay:
    def __init__(self, scene, k):
        self.scene = scene
        self.key = k
        self.num = int(k[1:])
        self.family = sum(self.num > u for u in (6, 10, 15, 20, 25))
        self.rng = random.Random(self.num + 6704)
        self.collection = b.data.collections.new("Side bench / " + NAMES[self.family])
        scene.collection.children.link(self.collection)
        self.mat = {x[0]: texture(*x) for x in COLORS}
        self.m = Matrix.Translation((-120.0, 21.0, -5.85))

        def find(bold):
            def test(m):
                return (
                    m.packed_file
                    and "dejavusans" in m.filepath.lower().replace("-", "")
                    and ("bold" in m.filepath.lower()) == bold
                )

            selected = next((m for m in b.data.fonts if test(m)), None)
            if selected is None:
                selected = b.data.fonts.load(
                    "/usr/share/fonts/truetype/dejavu/DejaVuSans"
                    + ("-Bold" if bold else "")
                    + ".ttf"
                )
                selected.pack()
            return selected

        self.fonts = (find(False), find(True))
        self.title = "Annex"

    def at(self, name, p=(0.0, 0.0, 0.0), rot=Z):
        self.m = (
            Matrix.Translation((-120.0, 21.0, -5.85))
            @ Matrix.Translation(p)
            @ Euler(rot).to_matrix().to_4x4()
        )
        self.title = name

    def link(self, data, p, mat=None, edge=0, rot=Z):
        ob = b.data.objects.new("Prep / " + self.title, data)
        self.collection.objects.link(ob)
        ob.matrix_world = (
            self.m @ Matrix.Translation(p) @ Euler(rot).to_matrix().to_4x4()
        )
        if mat:
            data.materials.append(self.mat[mat])
        if edge > 0:
            bevel = ob.modifiers.new("Edge break", "BEVEL")
            bevel.width = edge
            bevel.segments = 3
            bevel.harden_normals = True
            ob.modifiers.new("Lapped surfaces", "WEIGHTED_NORMAL")
        return ob

    def shape(self, v, f, p, m, edge=0, rot=Z):
        data = b.data.meshes.new(self.title)
        data.from_pydata(v, [], f)
        data.update()
        return self.link(data, p, m, edge, rot)

    def box(self, p, d, m, e=0.035, r=Z):
        v = [
            (d[0] * x / 2, d[1] * y / 2, d[2] * z / 2)
            for z in (-1, 1)
            for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]
        return self.shape(
            v,
            [
                (3, 2, 1, 0),
                (4, 5, 6, 7),
                (0, 1, 5, 4),
                (1, 2, 6, 5),
                (2, 3, 7, 6),
                (3, 0, 4, 7),
            ],
            p,
            m,
            e,
            r,
        )

    def shaft(self, p, r, h, m, rot=Z, e=0.024, n=44, end=None):
        mesh = b.data.meshes.new(self.title)
        bm = bmesh.new()
        bmesh.ops.create_cone(
            bm,
            cap_ends=True,
            cap_tris=False,
            segments=n,
            radius1=r,
            radius2=r if end is None else end,
            depth=h,
        )
        bm.to_mesh(mesh)
        bm.free()
        return self.link(mesh, p, m, e, rot)

    def between(self, a, b_, r, m, edge=0.014, square=0):
        a = Vector(a)
        b_ = Vector(b_)
        t = b_ - a
        rot = t.to_track_quat("Z", "Y").to_euler()
        if square:
            return self.box((a + b_) / 2, (2 * r, square, t.length), m, edge, rot)
        return self.shaft((a + b_) / 2, r, t.length, m, rot, edge)

    def tire(self, p, r, q, m, rot=Z):
        n = 80
        w = 10
        v = []
        f = []
        for i in range(n):
            angle = i * 2 * pi / n
            for j in range(w):
                phase = j * 2 * pi / w
                u = r + q * cos(phase)
                v.append((u * cos(angle), u * sin(angle), q * sin(phase)))
                a = w * i + j
                c = w * ((i + 1) % n) + j
                f.append((a, c, c - j + (j + 1) % w, a - j + (j + 1) % w))
        return self.shape(v, f, p, m, 0, rot)

    def text(self, s, p, size, m="ink", r=X, bold=False, align="CENTER"):
        cu = b.data.curves.new("Lettering", "FONT")
        cu.body = s
        cu.size = size
        cu.space_character = 1.06
        cu.align_x = align
        cu.align_y = "CENTER"
        cu.resolution_u = 5
        cu.font = self.fonts[bool(bold)]
        return self.link(cu, p, m, 0, r)

    def wire(self, pts, r, m, smooth=True):
        cu = b.data.curves.new("Flexible line", "CURVE")
        cu.dimensions = "3D"
        cu.resolution_u = 12
        cu.bevel_depth = r
        cu.bevel_resolution = 3
        cu.use_fill_caps = True
        if smooth:
            s = cu.splines.new("BEZIER")
            s.bezier_points.add(len(pts) - 1)
            for k, p in zip(s.bezier_points, pts):
                k.co = p
                k.handle_left_type = k.handle_right_type = "AUTO"
            if r > 0.075:
                pp = [Vector(q) for q in pts]
                for i, k in enumerate(s.bezier_points):
                    at = pp[i]
                    lo = pp[max(i - 1, 0)]
                    hi = pp[min(i + 1, len(pp) - 1)]
                    d = (hi - lo).normalized()
                    L = at - (at - lo).length / 3 * d
                    R = at + (hi - at).length / 3 * d
                    L.z = max(min(at.z, lo.z), min(L.z, max(at.z, lo.z)))
                    R.z = max(min(at.z, hi.z), min(R.z, max(at.z, hi.z)))
                    k.handle_left_type = k.handle_right_type = "FREE"
                    k.handle_left = L
                    k.handle_right = R
        else:
            s = cu.splines.new("POLY")
            s.points.add(len(pts) - 1)
            for pt, q in zip(s.points, pts):
                pt.co = (*q, 1.0)
        return self.link(cu, Z, m)

    def spring(self, a, end, r, n, w, m="chrome"):
        d = Vector(end) - Vector(a)
        r0 = d.normalized().orthogonal().normalized()
        r1 = d.normalized().cross(r0)
        pts = [a]
        for j in range(n * 16 + 1):
            u = 2 * pi * j / 16
            pts.append(
                Vector(a)
                + d * float((j + 4) / (n * 16 + 8))
                + (r0 * cos(u) + r1 * sin(u)) * r
            )
        pts.append(end)
        self.wire(pts, w, m, False)

    def light(self, p, t, size, power, c):
        lamp = b.data.lights.new("Service task light", "AREA")
        lamp.energy = power
        lamp.color = rgb(c)
        lamp.shape = "RECTANGLE"
        lamp.size, lamp.size_y = size
        self.link(
            lamp, p, rot=(Vector(t) - Vector(p)).to_track_quat("-Z", "Y").to_euler()
        )

    def screw(self, p, r=0.25, rot=Z):
        vec = Euler(rot).to_matrix() @ Vector((0, 0, 1))
        self.shaft(p, r, 0.14, "ally", rot, 0.016, 22)
        self.shaft(Vector(p) + 0.071 * vec, r * 0.46, 0.004, "ebony", rot, 0, 6)
