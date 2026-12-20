"""Small-format service literature. Apply only to a display copy of a packed room.
The spines keep their original curved covers, punched rings, sheets and printed titles.
Everything added lives in the upper wall cabinet, behind the physical workspace.
"""

import bpy as b
from math import sin, cos, pi, tan
from mathutils import Matrix, Vector
from .bay import Bay, texture, X, Z
from .aloft import cupboard

CAPTIONS = [
    ("POSTS · BASES", "ND / LONGPASS", "ALIGNMENT", "LINE LIST", "BEAM STOPS", "TRANSMISSION"),
    ("PLAN / ACHRO", "XY · ROTARY", "TUBE LENGTH", "FIELD STOP", "RETICLE", "SCALES"),
    ("INDICATORS", "GRADE 0 · 1", "PLATES", "TIP / BALL", "OFFSETS", "BUDGET"),
    ("10× · PASSIVE", "BOARD REV. B", "BNC / SMA", "FOUR WIRE", "DC · AC", "SCHEMATICS"),
    ("COUPONS", "GRIP FACES", "GAUGE LENGTH", "LOAD CELL", "RATES", "THICKNESS"),
    ("READABILITY", "PLATFORMS", "TRACKS", "RODS / DISCS", "GATES", "WEIGHTS"),
]
PAPER = ("EBE7DB", "F7F6F0", "E4E6DE", "F2EDDD", "EFEFEA", "E7DFCA")
INDEX = ("OP", "MI", "DM", "EL", "MT", "ME")
WASH = ("346866", "6A777C", "2B4F60", "914F38", "486C67", "314657")


class Library(Bay):
    def __init__(self, s, k):
        super().__init__(s, k)
        self.collection.name = "Catalogued service documents"
        self.owner = None
        self.m = Matrix.Identity(4)
        self.mat.update(
            print=texture("Carbon-black ink", "323F3F", 0, 0.68),
            soft=texture("Pencil", "555852", 0, 0.75),
            stamp=texture("Vermilion ink", "8B482E", 0, 0.84),
            scuff=texture("Board fibres", "A69B7F", 0, 0.86),
            fleck=texture("Old edge", "766E5D", 0, 0.86),
            foil=texture("Index tab", "BC784B", 0, 0.53),
            chromeedge=texture("Tinned steel", "CBC8BE", 0.89, 0.33),
            biro=texture("Ballpoint", "233D74", 0, 0.61),
        )
        self.mat["pet"] = b.data.materials["PET pocket"].copy()
        self.mat["pet"].name = "Slightly bowed PVC-free pocket"
        shader = self.mat["pet"].node_tree.nodes.get("Principled BSDF")
        shader.inputs["IOR"].default_value = 1.51
        shader.inputs["Roughness"].default_value = 0.145
        shader.inputs["Transmission Weight"].default_value = 0.985
        self.mat["pet"].use_fake_user = False

    def link(self, *args, **kw):
        ob = super().link(*args, **kw)
        if self.owner is not None:
            ob.parent = self.owner
        ob["document_detail"] = True
        return ob

    def ribbon(self, w, z):
        # Double-ruled welded seam with a heat-formed scallop on the free opening.
        n = 36
        v = []
        f = []
        height = 10.81
        phase = self.rng.uniform(0, 6.28)
        for j in range(19):
            t = j / 18
            for i in range(n + 1):
                a = i / n - 0.5
                edge = abs(a) * 2
                lip = 0.46 * max(0.0, 1 - (abs(a) * 4.2) ** 2) ** 0.5
                y = -0.486 - (0.033 + 0.013 * sin(11 * t + phase)) * (1 - edge**3) * (
                    0.25 + 0.75 * t
                )
                y -= 0.009 * sin(8 * a + 6 * t + phase) * max(0.0, t - 0.4)
                v.append((w * a, y, z + (t - 0.5) * height - lip * (t**21)))
                if i > 0 and j > 0:
                    s = len(v) - 1
                    f.append((s - n - 2, s - n - 1, s, s - 1))
        self.title = "Thermoformed slip cover"
        ob = self.shape(v, f, Z, "pet", 0)
        for face in ob.data.polygons:
            face.use_smooth = True
        sol = ob.modifiers.new("Clear film, 0.14 mm", "SOLIDIFY")
        sol.thickness = 0.014
        sol.offset = 0
        for sign in (-1, 1):
            self.box(
                (sign * (w / 2 - 0.042), -0.454, z - 0.03), (0.053, 0.021, 10.632), "pet", 0.009
            )

    def edge_fibres(self, w, h, serial):
        # Asymmetric wear where a binder has been pulled across the shelf.
        rng = self.rng

        def y(x):
            u = (x / (w - 0.076) + 0.5) * 12
            a = int(u)
            return -0.168 - 0.143 * (
                sin(a * pi / 12) * (1 - u + a) + sin((a + 1) * pi / 12) * (u - a)
            )

        self.title = "Worn paperboard edge"
        for j in range((8, 15, 12, 4, 7, 16)[serial]):
            left = rng.uniform(-0.47, 0.47) * w
            a = rng.uniform(0.021, 0.144)
            top = rng.random() < 0.27
            v = []
            for d in range(6):
                x = left + d * a / 5
                z = rng.uniform(0.010, 0.034)
                u = rng.uniform(0.009, 0.044) * (1 if j % 5 else 1.7)
                v.extend([(x, y(x), h - z if top else z), (x, y(x), h - z - u if top else z + u)])
            self.shape(
                v,
                [(i, i + 2, i + 3, i + 1) for i in range(0, 10, 2)],
                Z,
                "fleck" if j % 3 else "scuff",
            )
        for sign in (-1, 1):
            x = sign * (w * 0.5 - 0.246)
            if serial == 1 and sign == -1:
                continue
            v = []
            start = rng.uniform(0.02, 0.689)
            extent = rng.uniform(0.44, 1.93)
            for j in range(9):
                z = start + extent * j / 8
                q = x + sign * rng.uniform(-0.014, 0.014)
                u = rng.uniform(0.003, 0.012) * sin(pi * j / 9)
                v.extend([(q, y(q), z), (q + u, y(q + u), z)])
            self.shape(v, [(i, i + 1, i + 3, i + 2) for i in range(0, 16, 2)], Z, "fleck")

    def mark(self, x, y, z, seed):
        # Quiet zones and narrow/wide strokes of an internal shelf reference.
        from random import Random

        rng = Random(seed)
        self.title = "Inventory mark"
        u = 0.0
        while u < 1.77:
            a = rng.choice([0.022, 0.022, 0.047, 0.069])
            self.box((x + u - 0.89 + a / 2, y, z), (a, 0.006, 0.218), "print", 0)
            u += a + rng.choice([0.028, 0.034, 0.051])

    def annotations(self, obj, j, w, h):
        z = h * 0.702
        key = INDEX[self.family]
        self.owner = obj
        self.title = "Service slip"
        text = [o for o in obj.children if o.type == "FONT"]
        serial = "%02d" % (j + 1)
        title = obj.name.split("• ")[-1]
        primary = next(v for v in text if v.data.body == title)
        primary.location.x = -0.184
        primary.location.z = z + 0.353
        primary.data.size = 0.821
        primary.rotation_euler.y += self.rng.uniform(-0.012, 0.016)
        tag = next(v for v in text if v.data.body.startswith("2026 /"))
        tag.data.body = ("ISS. 02", "REV. 04", "ISS. 01", "REV. 03", "SET 01", "REV. 02")[j]
        tag.data.size = 0.365
        tag.location.z = z - 4.65
        n = next(v for v in text if v.data.body == serial)
        n.location.z = z + 4.462
        n.location.y = -0.463
        n.location.x = -w * 0.5 + 0.987
        n.data.size = 0.585
        # The index on the new insert is printed on the moving folder, below its clear film.
        self.text(
            key + "  /  " + ("02", "01", "04", "03", "02", "01")[j],
            (0.52, -0.462, z + 4.466),
            0.339,
            "ivory",
            X,
            True,
        )
        self.text(
            CAPTIONS[self.family][j], (0.405, -0.441, z + 0.294), 0.36, "soft", (pi / 2, pi / 2, 0)
        )
        if j in (0, 2, 4, 5):
            self.mark(0.0, -0.445, z - 3.941, self.num * 11 + j)
        else:
            self.text(
                "JAN 25" if j == 1 else "OCT 26", (0, -0.444, z - 3.961), 0.4, "stamp", X, True
            )
        if j == 2:
            # An editing flag folded around the sleeve.
            self.title = "Folded return marker"
            self.box((0.804, -0.513, z + 5.204), (0.746, 0.018, 0.61), "foil", 0.008, (0, -0.056, 0))
            self.box(
                (0.826, -0.424, z + 5.504), (0.745, 0.19, 0.024), "foil", 0.008, (0.027, -0.058, 0)
            )
        if j in (1, 3):
            self.title = "Hand check beside the revision"
            self.wire(
                [
                    (-0.88, -0.409, 7.25),
                    (-0.771, -0.411, 7.104),
                    (-0.654, -0.41, 7.236),
                    (-0.454, -0.413, 7.52),
                ],
                0.017,
                "biro",
            )
        if j in (0, 4):
            self.title = "Archived adhesive line"
            x = 0.77 if j == 4 else -0.53
            self.box(
                (x, -0.332, 7.75),
                (0.77, 0.065, 0.279),
                "foil" if j == 4 else "ivory",
                0.032,
                (0, (-0.045 if j == 0 else 0.046), 0),
            )
        self.ribbon(w - 0.748, z)
        self.edge_fibres(w, h, j)

    def arrange(self):
        s = self.scene
        cx = -120.0 + 41.22 * cupboard(self.key)
        members = sorted(
            [v for v in s.objects if v.name.startswith("Working copy •")], key=lambda x: x.location.x
        )
        if len(members) != 6:
            raise ValueError("shelf selection")
        measures = []
        self.m = Matrix.Identity(4)
        for j, obj in enumerate(members):

            def slots(t):
                return [
                    o
                    for o in obj.children
                    if o.active_material
                    and o.active_material.name == t
                    and o.type == "MESH"
                    and o.location.y < -0.25
                ]

            if obj.animation_data or obj.get("milli_geom") is not None:
                raise ValueError("registered body")
            spine = next(o for o in obj.children if o.name.startswith("Bookcloth"))
            w, h = spine.dimensions.x + 0.076, spine.dimensions.z
            if j == 5:
                # Rest the tilted file on the upper left edge of the neighbouring parts box.
                a = 0.134
                obj.rotation_euler.y = a
                obj.location.x = cx + 12.09 - 0.018 - 9.87 * tan(a) - 0.5 * w * cos(a)
                obj.location.z = 54.75 + 0.5 * w * sin(a)
            measures.append(
                dict(title=obj.name.split("• ")[1], centre=list(obj.location), size=[w, h])
            )
            for o in slots("Manila") + slots("PET pocket"):
                assert o.animation_data is None and "milli_geom" not in o
                b.data.objects.remove(o, do_unlink=True)
            for o in slots("Markings"):
                q = texture("Record paper", PAPER[j], 0, 0.78)
                o.data.materials[0] = q
            for o in slots("Fir enamel") + slots("Leather"):
                if 0.92 < o.dimensions.z < 1.49:
                    o.data.materials[0] = texture("Index wash", WASH[j], 0, 0.679)
            self.annotations(obj, j, w, h)
        self.owner = None
        b.context.view_layer.update()
        lower = Vector((1000.0, 1000.0, 1000.0))
        upper = -lower
        content=set(self.collection.objects)
        for folder in members:
            content.update(folder.children)
        for ob in content:
            assert ob.animation_data is None and "milli_geom" not in ob
            for q in ob.bound_box:
                r = ob.matrix_world @ Vector(q)
                for j, x in enumerate(r):
                    lower[j] = min(lower[j], x)
                    upper[j] = max(upper[j], x)
        assert lower.y > 66 and lower.z > 53.8 and upper.z < 83 and upper.y < 87
        assert lower.x > cx - 20 and upper.x < cx + 20
        self.collection["shelf_used"] = True
        return dict(
            folders=measures,
            minimum_cm=list(lower),
            maximum_cm=list(upper),
            details=len(self.collection.objects),
        )


def arrange(scene, key):
    return Library(scene, key).arrange()
