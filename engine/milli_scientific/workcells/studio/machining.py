"""Small-scale finishing operations in bench millimetres, registered to the solver geometry.

A drawing plane has +u to the right, +v to the top, +w towards the observer.
A part built on a moving owner inherits its exact measured rigid transform.
"""

from math import pi, sin, cos, atan2, hypot, radians
from mathutils import Vector, Matrix, Euler
import numpy as np
from . import atelier as at
from .equipment import WORLD
from .surfaces import jet, matte, hard, steelblue, ivor
from .atelier import b, s, void, paper, al, steel

ZERO = Vector((0.0, 0.0, 0.0))
BASIS = {
    "top": ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
    "base": ((0, -1, 0), (-1, 0, 0), (0, 0, -1)),
    "front": ((0, -1, 0), (0, 0, 1), (-1, 0, 0)),
    "rear": ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
    "right": ((1, 0, 0), (0, 0, 1), (0, -1, 0)),
    "left": ((-1, 0, 0), (0, 0, 1), (0, 1, 0)),
    "xyz": ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
}
UNIT = {k: Matrix(t).transposed() for k, t in BASIS.items()}


def regular(name, v, f, m, r=0, smooth=False):
    ob = at.arraymesh(name, v, f, [0] * len(f), [m])
    if smooth:
        ob.data.polygons.foreach_set("use_smooth", np.ones(len(f), dtype=bool))
        ob.data.set_sharp_from_angle(angle=0.59)
    if r:
        at.finish(ob, None, 0.1 * r)
    return ob


def hide(rig, prefix):
    found = []
    for k, o in rig.byname.items():
        if k.startswith(prefix):
            o.hide_render = True
            o.hide_viewport = True
            found.append(k)
    assert found, (rig.key, prefix)
    return found


def recolor(rig, n, m):
    rig.byname[n].data.materials[0] = m


def radius(rig, n, r, segments=5):
    ob = rig.byname[n]
    if not ob.modifiers:
        at.finish(ob, None, r * 0.1)
    ob.modifiers[0].width = r * 0.1
    ob.modifiers[0].segments = segments


def pos(rig, n):
    return np.array(rig.poses[0, rig.nodes[n][0], :3])


def half(rig, n):
    i = rig.nodes[n][0]
    v = rig.catalog[str(rig.ids[i])]
    R = rig.poses[0, i, 3:].reshape(3, 3)
    a, c, d = v["size"]
    if v["type"] == 6:
        return abs(R) @ np.array([a, c, d])
    if v["type"] == 5:
        return abs(R[:, 2]) * c + a * np.sqrt(np.maximum(1.0 - R[:, 2] ** 2, 0))
    raise ValueError(n)


def hideone(rig, n):
    ob = rig.byname[n]
    ob.hide_render = ob.hide_viewport = True


def face(rig, name, side="top", **kw):
    return Plane(rig, name, side, pos(rig, name) + np.array(BASIS[side][2]) * half(rig, name), **kw)


def cylinder_end(rig, name):
    i = rig.nodes[name][0]
    n = rig.poses[0, i, 3:].reshape(3, 3)[:, 2]
    return max(list(BASIS)[:6], key=lambda a: np.dot(BASIS[a][2], n))


class Plane:
    def __init__(self, rig, owner, side="top", origin=None, turn=0, axes=None):
        self.rig = rig
        self.id = owner
        self.owner = rig.byname[owner] if owner else None
        if origin is None:
            origin = pos(rig, owner)
        self.origin = Vector(origin)
        self.R = (UNIT[side] if axes is None else Matrix(axes)) @ Matrix.Rotation(
            radians(turn), 3, "Z"
        )
        self.basis = WORLD @ self.R
        self.inv = self.owner.matrix_world.inverted() if self.owner else Matrix.Identity(4)
        self.tag = owner or "Bench"

    def shift(self, u=0, v=0, w=0, a=0, tilt=0, bank=0):
        R = (
            self.R
            @ Matrix.Rotation(radians(a), 3, "Z")
            @ Matrix.Rotation(radians(tilt), 3, "X")
            @ Matrix.Rotation(radians(bank), 3, "Y")
        )
        return Plane(self.rig, self.id, origin=self.origin + self.R @ Vector((u, v, w)), axes=R)

    def attach(self, o, label, r=(0, 0, 0)):
        # o has already been modelled in centimetres, local to this plane.
        M = (self.basis @ Euler(r).to_matrix() @ o.rotation_euler.to_matrix()).to_4x4()
        M.translation = WORLD @ self.origin * 0.1 + self.basis @ o.location
        if self.owner:
            o.parent = self.owner
        o.name = self.tag + " · " + label
        o.rotation_mode = "QUATERNION"
        o.matrix_basis = self.inv @ M
        return o

    def box(self, u, v, w, du, dv, dw, m, e=0.2, theta=0, name="Milled"):
        o = at.box(
            (0.1 * u, 0.1 * v, 0.1 * w),
            (0.1 * du, 0.1 * dv, 0.1 * dw),
            m,
            0.1 * min(e, 0.485 * min(du, dv, dw)),
            (0, 0, radians(theta)),
        )
        return self.attach(o, name)

    def disc(self, u, v, w, r, h, m, e=0.09, n=64, name="Turned"):
        o = at.cyl(
            (0.1 * u, 0.1 * v, 0.1 * w),
            0.1 * r,
            0.1 * h,
            m,
            edge=0.1 * min(e, min(r, h * 0.485)),
            n=n,
        )
        return self.attach(o, name)

    def bead(self, u, v, w, r, m):
        return self.attach(at.sphere((u * 0.1, v * 0.1, w * 0.1), r * 0.1, m), "Ball")

    def label(self, word, u, v, w, size, m=paper, bold=False, angle=0, fit=None):
        o = at.txt(
            str(word), (0.1 * u, 0.1 * v, 0.1 * w), size * 0.1, m, (0, 0, radians(angle)), bold
        )
        o.data.space_character = 1.025
        if fit:
            width = (
                sum(0.24 if c in " .,;:|il" else 0.72 if c in "WmM" else 0.53 for c in str(word))
                * size
                * (1.12 if bold else 1.0)
            )
            if width > fit:
                o.data.size *= fit / width
        return self.attach(o, str(word)[:28])

    def line(self, x, y, u, v, z, t=0.14, m=paper, d=0.018):
        return self.box(
            0.5 * (x + u),
            0.5 * (y + v),
            z,
            hypot(u - x, v - y),
            t,
            d,
            m,
            0,
            atan2(v - y, u - x) * 180 / pi,
            "Scribed",
        )

    def wire(self, points, r, m, name="Lead"):
        o = at.wire((np.array(points) * 0.1).tolist(), r * 0.1, m)
        o.data.use_fill_caps = True
        return self.attach(o, name)

    def torus(self, u, v, w, r, b, m):
        return self.attach(
            at.ring((u * 0.1, v * 0.1, w * 0.1), r * 0.1, b * 0.1, m, at.zero, 72), "O-ring"
        )

    def lathe(self, u, v, w, contour, m, n=96, e=0, a=0, span=360, name="Turned profile", knurl=0):
        # Outline in r,z running CCW. Arc segments have end faces, full turns share one seam.
        nf = len(contour)
        closed = abs(span) >= 359.999
        count = n if closed else n + 1
        vertices = []
        faces = []
        for i in range(count):
            q = radians(a + span * i / n)
            for row in contour:
                r, z = row[:2]
                if knurl and len(row) > 2 and row[2] and i % 2:
                    r -= knurl
                vertices.append((0.1 * (u + r * cos(q)), 0.1 * (v + r * sin(q)), 0.1 * (w + z)))
        for i in range(n):
            j = (i + 1) % count
            for k in range(nf):
                h = (k + 1) % nf
                faces.append((i * nf + k, j * nf + k, j * nf + h, i * nf + h))
        if not closed:
            faces += [tuple(range(nf)), tuple(reversed(range(n * nf, n * nf + nf)))]
        ob = regular(name, vertices, faces, m, e, not knurl)
        return self.attach(ob, name)

    def sleeve(self, u, v, w, i, r, h, m, e=0.08, **kw):
        assert i > 0 and i < r
        return self.lathe(
            u,
            v,
            w,
            [(i, -h * 0.5), (r, -h * 0.5), (r, h * 0.5), (i, h * 0.5)],
            m,
            e=min(e, 0.42 * min(r - i, h)),
            **kw,
        )

    def grip(self, u, v, w, r, h, m, n=66, depth=0.24):
        return self.lathe(
            u,
            v,
            w,
            [
                (r - depth * 1.35, -h * 0.5),
                (r, -h * 0.5 + 0.18, 1),
                (r, h * 0.5 - 0.18, 1),
                (r - depth * 1.35, h * 0.5),
            ],
            m,
            n=n * 2,
            knurl=depth,
            name="Straight knurl",
        )

    def bolt(self, u, v, w=0, r=1.65, m=hard, raised=0.17, drive="hex"):
        # Counterbore, circular head, lip shadow and driver recess.
        self.disc(u, v, w + 0.02, r * 1.15, 0.086, at.void, 0.024, n=32, name="Counterbore")
        self.disc(u, v, w + 0.5 * raised + 0.01, r, max(0.07, raised), m, 0.105, n=40, name="Screw")
        z = w + raised + 0.028
        if drive == "hex":
            self.disc(u, v, z, r * 0.50, 0.032, at.void, 0, n=6, name="Socket")
        elif drive:
            for j in range(2 if drive == "cross" else 1):
                self.box(
                    u,
                    v,
                    z,
                    r * 1.43,
                    r * 0.26,
                    0.026,
                    void,
                    0.006,
                    theta=29 + 90 * j + u * 3 + v,
                    name="Slot",
                )

    def bolts(self, x, y, r=1.6, w=0, **kw):
        for u in (-x, x):
            for v in (-y, y):
                self.bolt(u, v, w, r, **kw)

    def strokes(self, paths, z, m=paper, depth=0.012):
        # A single indexed mesh for hundreds of graticule marks. Each path has a width.
        vs = []
        fs = []
        for x, y, u, v, width in paths:
            dx, dy = u - x, v - y
            l = hypot(dx, dy)
            if l < 1.0e-6:
                continue
            a, b = width * dy / (2 * l), -width * dx / (2 * l)
            off = len(vs)
            for layer in (z - depth * 0.5, z + depth * 0.5):
                vs.extend(
                    (0.1 * px, 0.1 * py, 0.1 * layer)
                    for px, py in ((x + a, y + b), (u + a, v + b), (u - a, v - b), (x - a, y - b))
                )
            fs.extend(
                tuple(off + j for j in f)
                for f in (
                    (3, 2, 1, 0),
                    (4, 5, 6, 7),
                    (0, 1, 5, 4),
                    (1, 2, 6, 5),
                    (2, 3, 7, 6),
                    (3, 0, 4, 7),
                )
            )
        if vs:
            return self.attach(regular("Ruling", vs, fs, m), "Ruling")

    def graduation(
        self,
        u,
        v,
        z,
        r,
        n=100,
        a=90,
        span=-360,
        big=10,
        medium=5,
        heights=(1, 1.6, 2.5),
        width=0.1,
        m=paper,
        labels=None,
        rl=None,
        textsize=2.35,
        rotate=False,
        caps=False,
    ):
        path = []
        for i in range(n + int(caps)):
            q = a + i / n * span
            c = cos(radians(q))
            d = sin(radians(q))
            mag = 2 if i % big == 0 else 1 if i % medium == 0 else 0
            h = heights[mag]
            path.append(
                (
                    u + c * r,
                    v + d * r,
                    u + c * (r - h),
                    v + d * (r - h),
                    width * (1.5 if mag == 2 else 1),
                )
            )
            if labels and i % big == 0:
                t = labels(i)
                rr = rl if rl is not None else r - heights[-1] - textsize * 0.6
                if t is not None:
                    self.label(
                        t,
                        u + rr * c,
                        v + rr * d,
                        z + 0.005,
                        textsize,
                        m,
                        False,
                        q - 90 if rotate else 0,
                    )
        return self.strokes(path, z, m)

    def ruler(
        self,
        x0,
        x1,
        y,
        z,
        step=1,
        major=10,
        mid=5,
        h=(1.1, 1.9, 3.0),
        m=jet,
        width=0.092,
        labels=None,
        size=2.4,
    ):
        path = []
        for i in range(round((x1 - x0) / step) + 1):
            x = x0 + i * step
            mag = 2 if i % major == 0 else 1 if i % mid == 0 else 0
            path.append((x, y, x, y + h[mag], width * (1.44 if mag == 2 else 1)))
            if labels and i % major == 0:
                t = labels(i)
                if t is not None:
                    self.label(
                        t, x, y + h[-1] + size * (0.67 if h[-1] > 0 else -0.67), z + 0.005, size, m
                    )
        return self.strokes(path, z, m)
