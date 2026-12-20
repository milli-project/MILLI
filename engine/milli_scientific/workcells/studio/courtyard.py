"""An exterior courtyard built in real space for an alternate staffed-bench photograph.

Only a display variant ever loads this layer. Every new opaque mesh must stay outside
the right hand window. The blinds, frames, locks and service building are in the
original scene. No card, emissive background photograph or composited scenery.
"""

from math import radians, pi, cos, sin
from mathutils import Vector
import random
import bpy as b
from .bay import rgb, texture


PAL = ("397149", "6D8C50", "83A055", "96AB64", "5F9148", "50856A", "ADC263", "658657")


def foliage(name, c, r):
    m = b.data.materials.new("Courtyard / " + name)
    m.use_nodes = True
    nodes = m.node_tree.nodes
    L = m.node_tree.links.new
    f = nodes["Principled BSDF"]
    t = nodes.new("ShaderNodeBsdfTranslucent")
    mix = nodes.new("ShaderNodeMixShader")
    mix.inputs[0].default_value = 0.44
    f.inputs["Base Color"].default_value = (*rgb(c), 1)
    f.inputs["Roughness"].default_value = 0.56
    f.inputs["Specular IOR Level"].default_value = 0.255
    t.inputs["Color"].default_value = (*(u * 1.34 for u in rgb(c)), 1)
    f.inputs["Emission Color"].default_value = (*rgb(c), 1)
    f.inputs["Emission Strength"].default_value = r
    L(f.outputs[0], mix.inputs[1])
    L(t.outputs[0], mix.inputs[2])
    L(mix.outputs[0], nodes["Material Output"].inputs[0])
    return m


UP = Vector((0, 0, 1))


class Canopy:
    def __init__(self, coll, seed):
        self.coll = coll
        self.r = random.Random(seed * 913 + 543)
        self.v = []
        self.f = []
        self.materials = []
        self.n = 0
        self.twigs = 0
        self.leaves = 0

    def wood(self, a, z, r, t):
        d = (z - a).normalized()
        h = d.orthogonal().normalized()
        k = d.cross(h)
        nv = 7 if r < 1 else 10
        first = len(self.v)
        for centre, radius in ((a, r), (z, t)):
            for i in range(nv):
                u = 2 * pi * i / nv
                self.v.append(centre + radius * (h * cos(u) + k * sin(u)))
        for j in range(nv):
            p = (j + 1) % nv
            self.f.append((first + j, first + p, first + p + nv, first + j + nv))
        self.f.append(tuple(range(first + nv - 1, first - 1, -1)))
        self.f.append(tuple(range(first + nv, first + 2 * nv)))
        self.materials.extend([0] * (nv + 2))
        self.twigs += 1

    def leaf(self, p, d, L):
        self.leaves += 1
        i = len(self.v)
        h = d.cross(UP).normalized()
        side = h * self.r.uniform(0.14, 0.255) * L
        n = d.cross(h)
        side = side + n * self.r.uniform(-0.4, 0.4)
        mid = p + d * (0.48 * L)
        self.v.extend(
            [
                p,
                p + d * (0.30 * L) + side * 0.84,
                mid,
                p + d * (0.72 * L) + side * 0.75 - UP * (0.03 * L),
                p + d * L - UP * (0.12 * L),
                p + d * (0.72 * L) - side * 0.75 - UP * (0.03 * L),
                p + d * (0.30 * L) - side * 0.84,
            ]
        )
        self.f.extend(
            [
                (i, i + 2, i + 1),
                (i + 1, i + 2, i + 3),
                (i + 3, i + 2, i + 4),
                (i, i + 6, i + 2),
                (i + 2, i + 6, i + 5),
                (i + 2, i + 5, i + 4),
            ]
        )
        self.materials.extend([self.r.randint(1, len(PAL))] * 6)

    def branch(self, a, d, L, r, rank=3):
        v = self.r.uniform
        p = a
        n = 5 if rank > 0 else 8
        orient = v(0, 2 * pi)
        for j in range(n):
            d = (
                d + Vector((v(-0.17, 0.17), v(-0.17, 0.17), v(-0.12, 0.2)))
            ).normalized()
            z = p + d * (L / n)
            rr = r * (1 - j / (n + 1))
            self.wood(p, z, rr, rr - r / (n + 1))
            orient += 2.401 + v(-0.16, 0.16)
            k = Vector((cos(orient), sin(orient), v(-0.3, 0.6)))
            if rank and j >= 1:
                g = (d * v(0.25, 0.9) + k + UP * v(0, 0.53)).normalized()
                self.branch(z, g, L * v(0.38, 0.72), rr * 0.48, rank - 1)
            elif not rank:
                self.leaf(z, (d * 0.55 + k).normalized(), v(4.6, 9.3))
            p = z
        return p

    def assemble(self, loc):
        p = Vector(loc)
        for j in range(7):
            z = p + Vector((self.r.uniform(-4, 4), self.r.uniform(-6, 6), 64))
            self.wood(p, z, 9 - j * 0.86, 8.15 - j * 0.86)
            if j >= 1:
                q = 2.1 * j + self.r.uniform(-0.3, 0.3)
                direction = Vector(
                    (0.59 * cos(q), sin(q), self.r.uniform(0.1, 1.5))
                ).normalized()
                self.branch(z, direction, self.r.uniform(49, 89), 3.25 - 0.24 * j, 3)
            p = z
        self.branch(p, UP, 58, 2.98, 2)

    def plant(self):
        # The objects have no parent, to keep the bound a simple array operation.
        mesh = b.data.meshes.new("Zelkova canopy and branches")
        mesh.from_pydata(self.v, [], self.f)
        mesh.update()
        bark = texture("Trunk", "6C5643", 0, 0.78, 0.16)
        mesh.materials.append(bark)
        for j, c in enumerate(PAL):
            mesh.materials.append(foliage("Zelkova %d" % (j + 1), c, 0.96 + 0.09 * j))
        mesh.polygons.foreach_set("material_index", self.materials)
        obj = b.data.objects.new("Courtyard / zelkova", mesh)
        self.coll.objects.link(obj)
        b.context.view_layer.update()
        bounds = [list(Vector(p)) for p in obj.bound_box]
        assert min(p[0] for p in bounds) > 130, bounds
        return dict(
            branches=self.twigs,
            leaves=self.leaves,
            vertices=len(self.v),
            faces=len(self.f),
            extents=bounds,
        )


def glass(s, mat, lower):
    m = b.data.materials[mat]
    n = m.node_tree.nodes
    L = m.node_tree.links.new
    bs = n["Principled BSDF"]
    # Clear double panes with a faint green edge and slight haze. Keep the ceramic frit stripes.
    bs.inputs["Base Color"].default_value = (0.88, 0.957, 0.963, 1)
    bs.inputs["Emission Strength"].default_value = 0.047 if lower else 0.0
    bs.inputs["Transmission Weight"].default_value = 0.977
    bs.inputs["IOR"].default_value = 1.468
    bs.inputs["Coat Weight"].default_value = 0.17
    bs.inputs["Metallic"].default_value = 0.0
    coord = n.new("ShaderNodeTexCoord")
    noise = n.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 0.31
    noise.inputs["Roughness"].default_value = 0.65
    noise.inputs["Detail"].default_value = 5
    L(coord.outputs["Object"], noise.inputs["Vector"])
    rg = n.new("ShaderNodeMapRange")
    rg.inputs[3].default_value = 0.006
    rg.inputs[4].default_value = 0.087 if lower else 0.051
    L(noise.outputs["Fac"], rg.inputs[0])
    L(rg.outputs[0], bs.inputs["Roughness"])
    # A separate shadow path transmits daylight without depending on caustic sampling.
    path = n.new("ShaderNodeLightPath")
    transparent = n.new("ShaderNodeBsdfTransparent")
    transparent.inputs[0].default_value = (0.845, 0.913, 0.924, 1)
    mix = n.new("ShaderNodeMixShader")
    L(path.outputs["Is Shadow Ray"], mix.inputs[0])
    L(bs.outputs[0], mix.inputs[1])
    L(transparent.outputs[0], mix.inputs[2])
    L(mix.outputs[0], n["Material Output"].inputs[0])
    return sum(1 for o in s.objects if o.type == "MESH" and o.active_material == m)


def sun(coll, az, elevation, spread, power):
    data = b.data.lights.new("Rebound / sunlit glazing", "AREA")
    data.shape = "DISK"
    data.size = 535 * radians(spread)
    data.energy = power * 1250000
    data.spread = radians(53)
    data.color = rgb("FFE8C4")
    o = b.data.objects.new("Window / sunlight", data)
    # The bright reflection from a patch of opposite glazing subtends 1.38 degrees.
    o.location = (541, 18 + 541 * az, 541 * elevation)
    o.rotation_euler = Vector((-1, -az, -elevation)).to_track_quat("-Z", "Y").to_euler()
    coll.objects.link(o)


def apply(scene, k, strength=1):
    num = int(k[1:])
    family = sum(num > u for u in (6, 10, 15, 20, 25))
    coll = b.data.collections.new("Courtyard / exterior only")
    scene.collection.children.link(coll)
    info = dict(courtyard=k not in ("S04", "S05"))
    if info["courtyard"]:
        upper = glass(scene, "Insulating glass", False)
        lower = glass(scene, "Fritted glass", True)
        assert upper == lower == 4
        tree = Canopy(coll, family)
        shift = [-9, 32, 9, 0, 17, -7][family]
        tree.assemble((340, 68 + shift, -369))
        tree.assemble((386, 314 + shift, -424))
        info.update(tree.plant())
        info.update(clear_panes=upper + lower)
        # Ambient reflections from the multi-storey research building.
        for m in b.data.materials:
            if not m.name.startswith("Reflection ") or not m.use_nodes:
                continue
            p = m.node_tree.nodes.get("Principled BSDF")
            if p:
                p.inputs["Emission Strength"].default_value *= 0.81
        for o in scene.objects:
            if o.type != "LIGHT" or not o.name.startswith("softbox"):
                continue
            if (o.location - Vector((76, 23, 63))).length < 0.01:
                o.data.energy *= 0.53
            elif o.location.z < 55:
                o.data.energy *= 0.82
            # Keep directional highlights on the metalwork. Omit the artificial
            # diffuser from transmission and from specular paths at the window.
            o.visible_transmission = False
            if o.location.x > 52 or o.location.y > 55 or o.location.z > 54:
                o.visible_glossy = False
            if o.location.z < 55 and o.location.y < 87:
                o.data.specular_factor *= 0.57
        altitude = (0.43, 0.48, 0.38, 0.54, 0.36, 0.4)[family] + 0.02 * (num % 3)
        azi = (0.05, -0.22, -0.13, 0.09, 0.205, 0.16)[family]
        power = [0.29, 1.41, 0.74, 2.11, 1.73, 2.05][family] * strength
        power *= (1.0, 0.74, 0.94, 0.68, 0.88)[num % 5]
        sun(coll, azi, altitude, 1.38, power)
        info.update(sun=[azi, altitude, power])
        scene.view_settings.exposure -= 0.16
    return info
