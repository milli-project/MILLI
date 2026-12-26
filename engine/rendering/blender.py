"""Apply a sampled visual plan to an assembled Cycles scene, before its first frame.

The worker process needs only bpy and the renderer contract. The sampler and
physics packages live in the simulator process.
"""
import json
import math
import os
from pathlib import Path
import warnings

import bpy
from mathutils import Matrix, Vector

from .interface import Renderer


_ROOT = Path(__file__).resolve().parents[2]


def visual_from_environment():
    filename = os.environ.get("MILLI_RANDOMIZATION_FILE")
    if not filename:
        return {}
    path = Path(filename)
    if not path.is_absolute():
        raise ValueError("MILLI_RANDOMIZATION_FILE must be an absolute path")
    return json.loads(path.read_text(encoding="utf-8"))


def apply_from_environment(scene, *, visual=None, **options):
    if visual is None:
        visual = visual_from_environment()
    if not visual:
        return []
    issues = BlenderRenderer(scene, **options).apply_randomization(visual)
    for issue in issues:
        warnings.warn(issue, stacklevel=2)
    return issues


def _image(name):
    path = (_ROOT / name).resolve()
    if not path.is_relative_to(_ROOT) or not path.is_file():
        raise ValueError(f"Missing or external rendering asset {name!r}")
    return bpy.data.images.load(str(path), check_existing=True)


def _surface(name, settings, *, units_per_meter=1.):
    if settings.get("preset"):
        from .surfaces import build_surface
        return build_surface(name, settings, units_per_meter=units_per_meter)
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    tree = material.node_tree
    shader = tree.nodes["Principled BSDF"]
    shader.inputs["Base Color"].default_value = (*settings["color"], 1)
    shader.inputs["Roughness"].default_value = settings.get("roughness", .5)
    shader.inputs["Metallic"].default_value = settings.get("metallic", 0.)
    if settings.get("texture"):
        texture = tree.nodes.new("ShaderNodeTexImage")
        texture.image = _image(settings["texture"])
        coords = tree.nodes.new("ShaderNodeTexCoord")
        tree.links.new(coords.outputs["Generated"], texture.inputs["Vector"])
        mix = tree.nodes.new("ShaderNodeMixRGB")
        mix.blend_type = "MULTIPLY"
        mix.inputs[0].default_value = 1.
        mix.inputs[1].default_value = (*settings["color"], 1)
        tree.links.new(texture.outputs["Color"], mix.inputs[2])
        tree.links.new(mix.outputs[0], shader.inputs["Base Color"])
    return material


class BlenderRenderer(Renderer):
    """Transform SI coordinates into each worker's native frame and unit scale."""

    def __init__(self, scene, *, units_per_meter=1., basis=None, instances=None, room_offset=0.):
        self.scene = scene
        self.scale = units_per_meter
        self.basis = Matrix.Identity(3) if basis is None else basis
        self.instances = instances or {}
        self.room_offset = room_offset

    def _position(self, xyz):
        return self.basis @ Vector(xyz) * self.scale

    def _world(self):
        if self.scene.world is None:
            self.scene.world = bpy.data.worlds.new("MILLI environment")
        self.scene.world.use_nodes = True
        return self.scene.world.node_tree

    def set_lighting(self, lighting):
        # Keep the legacy rig available for native pose updates but exclude
        # its light sources from Cycles whenever an explicit rig is supplied.
        for obj in self.scene.objects:
            if obj.type == "LIGHT":
                obj.hide_render = True
        self.scene.view_settings.exposure += lighting["exposure"]
        self._world().nodes["Background"].inputs["Strength"].default_value = lighting["ambient"]
        for item in lighting["lights"]:
            kind = item["type"].upper()
            lamp = bpy.data.lights.new(item["name"], kind)
            lamp.color = item["color"]  # Includes the sampled black-body tint.
            obj = bpy.data.objects.new(item["name"], lamp)
            self.scene.collection.objects.link(obj)
            obj.location = self._position(item["position"])
            direction = self._position(item["target"]) - obj.location
            obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
            size = item["size"] * self.scale
            # Local lamps use a 10 W reference at metre scale. Inverse-square
            # falloff requires W to scale with scene units squared. A sun's
            # irradiance is distance-independent (1 W/m² reference).
            if kind == "SUN":
                lamp.energy = item["intensity"]
                lamp.angle = 2 * math.atan2(size / 2, direction.length)
            else:
                lamp.energy = item["intensity"] * 10 * self.scale**2
                if kind == "AREA":
                    lamp.size = size
                else:
                    lamp.shadow_soft_size = size / 2
        return []

    def set_background(self, background):
        if background.get("room_version") == 1:
            from .rooms import build_room
            build_room(self.scene, background, self.basis, self.scale, self.room_offset)
            return []
        tree = self._world()
        world = tree.nodes["Background"]
        kind = background["type"]
        if kind == "hdri":
            # HDR panoramas contribute to both visible sky and illumination.
            env = tree.nodes.new("ShaderNodeTexEnvironment")
            env.image = _image(background["file"])
            tree.links.new(env.outputs["Color"], world.inputs["Color"])
        else:
            # Camera-only backdrops leave native illumination and reflections
            # intact, even with the light sampler switched off.
            backdrop = tree.nodes.new("ShaderNodeBackground")
            if kind == "image":
                image = tree.nodes.new("ShaderNodeTexImage")
                image.image = _image(background["file"])
                coords = tree.nodes.new("ShaderNodeTexCoord")
                tree.links.new(coords.outputs["Window"], image.inputs["Vector"])
                tree.links.new(image.outputs["Color"], backdrop.inputs["Color"])
            else:
                backdrop.inputs["Color"].default_value = (*background["color"], 1)
            mix = tree.nodes.new("ShaderNodeMixShader")
            rays = tree.nodes.new("ShaderNodeLightPath")
            tree.links.new(rays.outputs["Is Camera Ray"], mix.inputs[0])
            tree.links.new(world.outputs[0], mix.inputs[1])
            tree.links.new(backdrop.outputs[0], mix.inputs[2])
            tree.links.new(mix.outputs[0], tree.nodes["World Output"].inputs["Surface"])
        for index, prop in enumerate(background.get("props", [])):
            self._box(f"_milli_decor_{index}", prop)
        return []

    def _box(self, name, prop):
        mesh = bpy.data.meshes.new(name)
        x, y, z = (d * self.scale / 2 for d in prop["size"])
        vertices = [(a, b, c) for c in (-z, z) for b in (-y, y) for a in (-x, x)]
        faces = [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4),
                 (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
        mesh.from_pydata(vertices, [], faces)
        mesh.materials.append(_surface(name, prop))
        obj = bpy.data.objects.new(name, mesh)
        self.scene.collection.objects.link(obj)
        obj.location = self._position(prop["position"])
        obj.rotation_euler = self.basis.to_euler()

    def _is_table(self, obj):
        if obj.name.lower() in {"desk", "table", "workbench", "product_table"}:
            return True
        # Living's unparented counter tops are named after their finish.
        # The large horizontal contact surface terminates at the z=0 datum.
        x, y, z = (v / self.scale for v in obj.dimensions)
        return (obj.parent is None and min(x, y) > .4 and 0 < z <= .12
                and abs(obj.location.z / self.scale + z / 2) < .005)

    def set_materials(self, materials):
        if not materials:
            return []
        aliases = {}
        for name, objects in self.instances.items():
            for obj in objects:
                aliases.setdefault(obj, set()).add(name)
        missing = {item["target"] for item in materials}
        surfaces = {}
        for obj in self.scene.objects:
            if obj.type != "MESH" or obj.hide_render or obj.name.startswith("_milli_decor_"):
                continue
            names = {"*"}
            current = obj
            while current is not None:
                names.add(current.name)
                names.update(aliases.get(current, ()))
                current = current.parent
            names.update(name.partition("/")[0] for name in tuple(names))
            if self._is_table(obj):
                names.add("table")
            matches = [i for i, item in enumerate(materials) if item["target"] in names]
            if not matches:
                continue
            missing.difference_update(names)
            i = matches[-1]
            if i not in surfaces:
                surfaces[i] = _surface("_milli_surface_" + materials[i]["target"], materials[i],
                                       units_per_meter=self.scale)
            # Object-linked slots avoid changing other instances of shared meshes.
            if not obj.material_slots:
                if obj.data.users > 1:
                    obj.data = obj.data.copy()
                obj.data.materials.append(surfaces[i])
            else:
                for slot in obj.material_slots:
                    slot.link = "OBJECT"
                    slot.material = surfaces[i]
        return [f"materials.{name} did not match a visible instance" for name in sorted(missing)]
