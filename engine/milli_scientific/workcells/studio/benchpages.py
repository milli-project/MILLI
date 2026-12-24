"""Curved notes and index tabs for the open preparation-side logbook.

All lines are 3D paths following the paper binding. The ink draws the instrument
principle, never a fabricated measurement. Coordinates on the counter are cm.
"""

from math import radians, sin, cos
from .bay import Bay, Z, texture
from mathutils import Matrix

FIELDS = (
    "FILTER / DETECTOR",
    "SAMPLE + REF",
    "MOUNT",
    "POLARIZER",
    "MIRROR PAIR",
    "LENS",
    "OBJECTIVES",
    "EYEPIECE",
    "STAGE",
    "IRIS",
    "INDICATOR",
    "MICROMETER",
    "GAUGE",
    "COATING",
    "STEP",
    "TEST POINTS",
    "PROBE CLIP",
    "4-WIRE",
    "BRIDGE",
    "SQUARE WAVE",
    "3-POINT",
    "GRIP",
    "EDDY CURRENT",
    "INCLINE",
    "SPRING",
    "BALANCE",
    "RIDERS",
    "PENDULUM",
    "MASSES",
    "LEVEL",
)
TAGS = ("OPT", "MIC", "DIM", "ELE", "MAT", "MEC")
PAD = ("E0C989", "F0D985", "D2DAC4", "EDD3A2", "E8C889", "C4DCD8")
FLAG = ("9C5A3C", "20565D", "A6853E", "487D83", "697D72", "976052")


class Notes(Bay):
    def init(self):
        self.collection.name = "Preparation / loose leaves"
        self.mat.update(
            leaf=texture("Memo pad", PAD[(self.num + self.family) % 6], 0.015, 0.83),
            pencil=texture("Graphite note", "414854", 0.23, 0.65),
            ball=texture("Blue biro", "244675", 0.04, 0.48),
            worn=texture("Tea paper", "C5AF93", 0.02, 0.74),
            grid=texture("Ruling", "9A967B", 0.01, 0.73),
            tab=texture("Linen flag", FLAG[self.family], 0.02, 0.68),
        )
        self.side = -1 if self.num % 4 in (0, 1) else 1
        self.dx = self.side * (9.43 + self.rng.uniform(-0.35, 0.08))
        self.dy = self.rng.uniform(-4.15, 2.73)
        self.da = radians(self.rng.uniform(-6.9, 9.1))
        self.ink = "ball" if self.num % 3 else "pencil"
        self.at(
            "Working notebook / tipped-in sheet",
            (-15, -35, 0),
            (0, 0, radians(-7 + 2 * (self.num % 6))),
        )
        self.pages()
        return self

    def pt(self, u, v, z=0):
        x = self.dx + u * cos(self.da) - v * sin(self.da)
        y = self.dy + u * sin(self.da) + v * cos(self.da)
        r = 1 - (abs(x) - 0.05) / 14.56
        h = 0.955 + 0.64 * r**4 - 0.19 * r**14
        t = max(0, -v / 3.26)
        return (
            x,
            y,
            h
            + 0.081
            + t**3 * (0.21 + 0.18 * (0.5 - u / 9) ** 1.8)
            + 0.009 * sin(2 * x + 0.09 * y)
            + z,
        )

    def stroke(self, points, width=0.023, m=None, guided=False):
        out = []
        for j, ((x, y), (u, v)) in enumerate(zip(points, points[1:])):
            n = 1 + int((abs(u - x) + abs(v - y)) / 0.24)
            for i in range(n):
                dr = 0 if guided else self.rng.uniform(-0.017, 0.017)
                out.append(
                    self.pt(x + (u - x) * i / n, y + (v - y) * i / n + dr, 0.019)
                )
        out.append(self.pt(*points[-1], 0.019))
        self.wire(out, width, m or self.ink, False)

    def pages(self):
        # Cut pad lies on the curved notebook. The dry edge rises a little.
        w = 8.24
        h = 6.54
        n, m = 28, 22
        verts = []
        faces = []
        for j in range(m + 1):
            for i in range(n + 1):
                verts.append(self.pt(w * (i / n - 0.5), h * (j / m - 0.5)))
                z = len(verts) - 1
                if i and j:
                    faces.append((z - n - 2, z - n - 1, z, z - 1))
        sheet = self.shape(verts, faces, Z, "leaf")
        sheet.modifiers.new("Paper caliper", "SOLIDIFY").thickness = 0.014
        for face in sheet.data.polygons:
            face.use_smooth = True
        for y in (-2.72, 1.97, 2.98):
            self.stroke([(-3.86, y), (3.86, y)], 0.014, "grid", True)
        self.stroke([(2.32, 2.05), (2.32, 2.94)], 0.011, "grid", True)
        for line, u in [(FIELDS[self.num - 1], -0.76), (self.key, 3.04)]:
            self.text(
                line,
                self.pt(u, 2.46, 0.048),
                0.52 if u < 1 else 0.64,
                "ink",
                (0, 0, self.da),
                True,
            )
        self.stroke([(2.74, -2.25), (2.98, -2.54), (3.58, -1.88)], 0.035, "clay")
        from .sketchpad import sketch

        sketch(self)
        for j in range(2 + self.num % 3):
            u = -1 if j % 2 else 1
            x = u * 14.41
            y = 7.8 - j * 3.75
            self.box(
                (x, y, 0.692),
                (3.04, 1.67, 0.029),
                "tab" if j % 2 else "ochre",
                0.013,
                (0, 0, 0.022 * (j - 1)),
            )
        # A stiff reserve card on the box lid. It doesn't overlap the inventory sticker.
        if self.num % 3 != 2:
            self.at(
                "Reference labels",
                (21.35, -32.0, 0),
                (0, 0, radians(6.0 - self.num % 5)),
            )
            self.m = (
                self.m
                @ Matrix.Translation((3.88, 9.51, 8.083))
                @ Matrix.Rotation(radians(-7 + self.num % 12), 4, "Z")
            )
            for j in range(4):
                self.box(
                    (0.0, 0.0, 0.018 + j * 0.038),
                    (10.4, 6.75, 0.034),
                    "worn" if j == 1 else "ivory",
                    0.012,
                    (0.0, 0.0, 0.013 * (j - 3)),
                )
            self.box((0, 2.38, 0.177), (9.1, 0.86, 0.034), "teal", 0.011)
            self.text(
                TAGS[self.family] + "    /    " + self.key,
                (0, 2.38, 0.206),
                0.642,
                "ivory",
                Z,
                True,
            )
            self.text(FIELDS[self.num - 1], (0, 1.06, 0.184), 0.664, "ink", Z, True)
            for j in range(3):
                y = -0.43 - j * 0.79
                self.box((0, y, 0.165), (8.79, 0.032, 0.011), "ash", 0.003)
                self.text(
                    ("Ref.", "Seat", "Check")[j],
                    (-3.42, y + 0.39, 0.182),
                    0.47,
                    "pencil",
                    Z,
                )
            self.box((-4.91, 0.71, 0.193), (0.89, 1.89, 0.083), "ally", 0.032)
            self.wire(
                [
                    (-4.89, -0.09, 0.257),
                    (-4.89, 0.33, 0.319),
                    (-4.64, 1.52, 0.271),
                    (-4.27, 1.63, 0.314),
                    (-4.21, 1.36, 0.26),
                    (-4.49, 0.19, 0.311),
                ],
                0.048,
                "chrome",
            )


def leaves(s, k):
    notes = Notes(s, k).init()
    notes.collection["side_only"] = True
    return notes.collection
