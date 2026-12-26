"""Small real-Cycles checks, also callable from the MuJoCo test interpreter."""
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from engine.runtime_paths import RGB_PYTHON


class BlenderTests(unittest.TestCase):
    @unittest.skipUnless(RGB_PYTHON.is_file(), "requires the MILLI Blender interpreter")
    def test_blender_worker(self):
        if "--worker" not in sys.argv:
            result = subprocess.run([str(RGB_PYTHON), "-u", __file__, "--worker"],
                                    env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"),
                                    cwd=ROOT, capture_output=True, timeout=90)
            self.assertEqual(result.returncode, 0, (result.stdout + result.stderr)[-2500:].decode(errors="replace"))
            return

        import bpy
        self.check_plan(bpy)
        for kind, filename in (("color", None), ("image", "tetons.jpg"),
                               ("hdri", "studio_small_09_1k.hdr")):
            with self.subTest(kind=kind):
                self.check_first_frame(bpy, kind, filename)

    def check_plan(self, bpy):
        from mathutils import Matrix
        from engine.rendering.blender import BlenderRenderer, apply_from_environment
        self.assertNotIn("mujoco", sys.modules)
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        scene.view_settings.exposure = -.3
        native = bpy.data.objects.new("legacy", bpy.data.lights.new("legacy", "AREA"))
        scene.collection.objects.link(native)
        with patch.dict(os.environ, MILLI_RANDOMIZATION_FILE=""):
            self.assertEqual(apply_from_environment(scene), [])
            self.assertFalse(native.hide_render)
            self.assertAlmostEqual(scene.view_settings.exposure, -.3)
        bpy.ops.mesh.primitive_cube_add(size=1)
        table = bpy.context.object
        table.name = "Desk"
        table.data.materials.append(bpy.data.materials.new("native"))
        other = table.copy()
        other.name = "other"
        scene.collection.objects.link(other)
        lights = [dict(type=kind, name=kind, position=[1, 0, .5], target=[0, 0, 0],
                       color=[1, .9, .8], intensity=1.5, size=.2, temperature=4800)
                  for kind in ("area", "point", "sun", "spot")]
        prop = dict(position=[.2, 0, 0], size=[.1, .2, .3], color=[.1, .4, .6])
        mat = dict(target="table", color=[.6, .5, .4], metallic=.06, roughness=.4,
                   texture="engine/workbench/precisioncell/data/desk.png")
        plan = dict(lighting=dict(lights=lights, ambient=.25, exposure=.4),
                    background=dict(type="room", color=[.1, .2, .3], props=[prop]),
                    materials=[mat])
        with TemporaryDirectory() as folder:
            path = Path(folder).resolve() / "visual.json"
            path.write_text(json.dumps(plan), encoding="utf-8")
            with patch.dict(os.environ, MILLI_RANDOMIZATION_FILE=str(path)):
                basis = Matrix(((0, -1, 0), (1, 0, 0), (0, 0, 1)))
                self.assertEqual(apply_from_environment(scene, units_per_meter=1000, basis=basis), [])
        bpy.context.view_layer.update()
        self.assertTrue(native.hide_render)
        self.assertAlmostEqual(scene.view_settings.exposure, .1)
        self.assertEqual(scene.world.node_tree.nodes["Background"].inputs["Strength"].default_value, .25)
        for obj in lights:
            self.assertEqual(tuple(scene.objects[obj["name"]].location), (0., 1000., 500.))
        self.assertEqual(scene.objects["area"].data.energy, 15000000.)
        self.assertEqual(scene.objects["area"].data.size, 200.)
        self.assertEqual(scene.objects["spot"].data.shadow_soft_size, 100.)
        self.assertEqual(scene.objects["sun"].data.energy, 1.5)
        box = scene.objects["_milli_decor_0"]
        self.assertEqual(tuple(box.location), (0., 200., 0.))
        self.assertEqual(tuple(box.dimensions), (100., 200., 300.))
        self.assertEqual(other.active_material.name, "native")
        shader = table.active_material.node_tree.nodes["Principled BSDF"]
        self.assertTrue(shader.inputs["Base Color"].is_linked)
        self.assertAlmostEqual(shader.inputs["Metallic"].default_value, .06)
        self.assertAlmostEqual(shader.inputs["Roughness"].default_value, .4)
        renderer = BlenderRenderer(scene, instances={"vial/body": [other]})
        self.assertEqual(renderer.set_materials([dict(mat, target="vial")]), [])
        self.assertNotEqual(other.active_material.name, "native")
        self.assertEqual(renderer.set_materials([dict(mat, target="*")]), [])
        self.assertTrue(box.active_material.name.startswith("_milli_decor_"))
        self.assertIn("missing", renderer.set_materials([dict(mat, target="missing")])[0])
        with self.assertRaises(ValueError):
            renderer.set_background(dict(type="hdri", file="../outside.hdr"))

    def check_first_frame(self, bpy, kind, filename):
        from engine.rendering.blender import BlenderRenderer
        bpy.ops.wm.read_factory_settings(use_empty=True)
        scene = bpy.context.scene
        scene.render.engine = "CYCLES"
        scene.render.threads_mode = "FIXED"
        scene.render.threads = 1
        scene.render.resolution_x = scene.render.resolution_y = 16
        scene.render.resolution_percentage = 100
        scene.cycles.samples = 1
        scene.cycles.use_denoising = False
        scene.view_settings.view_transform = "Standard"
        scene.camera = bpy.data.objects.new("view", bpy.data.cameras.new("view"))
        scene.collection.objects.link(scene.camera)
        settings = dict(type=kind, color=[1, 0, 0])
        if filename:
            settings["file"] = "engine/milli_living/maps/" + filename
        self.assertEqual(BlenderRenderer(scene).set_background(settings), [])
        (ROOT / "runs").mkdir(exist_ok=True)
        with TemporaryDirectory(dir=ROOT / "runs") as folder:
            scene.render.filepath = str(Path(folder).resolve() / "first.png")
            bpy.ops.render.render(write_still=True)
            pixels = bpy.data.images.load(scene.render.filepath).pixels[:]
            if filename:
                self.assertIn(filename, bpy.data.images)
                self.assertGreater(max(pixels[::4]) - min(pixels[::4]), .005)
            else:
                self.assertGreater(pixels[0], .9)
                self.assertLess(max(pixels[1:3]), .02)


if __name__ == "__main__":
    unittest.main(argv=[__file__])
