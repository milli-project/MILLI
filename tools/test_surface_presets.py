"""Verify independent tabletop sampling and a real Cycles contact sheet."""
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from engine.runtime_paths import RGB_PYTHON


def _sample(seed=4, **options):
    from engine.randomization import RandomizationManager
    return RandomizationManager(materials=options).sample(seed)["visual"]["materials"]


def _render(folder):
    import bpy
    from engine.rendering.blender import BlenderRenderer

    plans = json.loads((folder / "plans.json").read_bytes())
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.render.threads_mode = "FIXED"
    scene.render.threads = 2
    scene.cycles.samples = 4
    scene.cycles.use_denoising = False
    scene.render.resolution_x = 500
    scene.render.resolution_y = 100 * ((len(plans) + 4) // 5)
    scene.render.resolution_percentage = 100
    scene.world = bpy.data.worlds.new("Studio")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes["Background"].inputs["Color"].default_value = (.45, .45, .45, 1.)
    camera = bpy.data.cameras.new("Ortho")
    camera.type = "ORTHO"
    camera.ortho_scale = 1250
    camera.clip_end = 4000
    scene.camera = bpy.data.objects.new("Camera", camera)
    scene.collection.objects.link(scene.camera)
    scene.camera.location.z = 2000
    light = bpy.data.lights.new("Softbox", "AREA")
    light.size = 900
    light.energy = 5.e6
    lamp = bpy.data.objects.new("Light", light)
    scene.collection.objects.link(lamp)
    lamp.location = (-240, 250, 950)
    renderer = BlenderRenderer(scene, units_per_meter=1000.)
    for index, plan in enumerate(plans):
        x = 250 * (index % 5 - 2)
        y = 250 * ((len(plans) - 1) // 5 * .5 - index // 5)
        bpy.ops.mesh.primitive_cube_add(size=248, location=(x, y, -124))
        tile = bpy.context.object
        tile.name = plan["preset"]
        issues = renderer.set_materials([dict(plan, target=tile.name)])
        if issues:
            raise AssertionError(issues)
        mat = tile.active_material
        sockets = mat.node_tree.nodes["Principled BSDF"].inputs
        for key in ("Base Color", "Roughness", "Normal"):
            if not sockets[key].is_linked:
                raise AssertionError((plan["preset"], key))
    scene.render.filepath = str(folder / "swatches.png")
    bpy.ops.render.render(write_still=True)


class SurfaceTests(unittest.TestCase):
    def test_sampling(self):
        from engine.randomization.materials import PRESETS
        self.assertGreaterEqual(len(PRESETS), 8)
        for seed, name in ((4, "honey_oak"), (7, "white_quartz"),
                           (11, "brushed_steel"), (53, "cognac_leather")):
            result = _sample(seed, presets=True)
            self.assertEqual(result[0]["preset"], name)
            self.assertEqual(result, _sample(seed, presets=True))
        for key in PRESETS:
            plan, = _sample(presets=[key])
            self.assertEqual(plan["preset"], key)
            self.assertTrue(0 < plan["tile_size"] < 5.)
            for prop in (*plan["color"], plan["roughness"], plan["metallic"]):
                self.assertTrue(0 <= prop <= 1)
            if "texture" in plan:
                for prop in ("texture", "normal_map", "roughness_map"):
                    self.assertTrue((ROOT / plan[prop]).is_file())
            self.assertEqual(json.loads(json.dumps(plan)), plan)
        for presets in ([], ["absent"], "walnut", 1):
            with self.assertRaises(ValueError):
                _sample(presets=presets)

    def test_custom_and_legacy_modes(self):
        settings = dict(targets=["table", "tool"], colors=[[.1, .2, .3]],
                        roughness=.72, metallic=.2)
        legacy = _sample(**settings)
        self.assertEqual(legacy, _sample(presets=False, **settings))
        custom, tool = _sample(presets=["walnut"], **settings)
        self.assertEqual(tool, legacy[1])
        for k, v in legacy[0].items():
            self.assertEqual(custom[k], v)
        self.assertEqual(_sample(presets=True, textures=True, **settings),
                         _sample(textures=True, **settings))
        self.assertEqual(_sample(presets=True, targets=["part", "*"]),
                         _sample(targets=["part", "*"]))

    @unittest.skipUnless(RGB_PYTHON.is_file(), "requires the MILLI Blender interpreter")
    def test_cycles_swatches(self):
        from PIL import Image, ImageStat
        from engine.randomization.materials import PRESETS

        plans = [_sample(presets=[key])[0] for key in PRESETS]
        (ROOT / "runs").mkdir(exist_ok=True)
        with TemporaryDirectory(dir=ROOT / "runs") as folder:
            folder = Path(folder)
            (folder / "plans.json").write_text(json.dumps(plans), encoding="utf-8")
            result = subprocess.run([str(RGB_PYTHON), "-u", __file__, "--worker", str(folder)],
                                    env=dict(os.environ, PYTHONDONTWRITEBYTECODE="1"),
                                    cwd=ROOT, capture_output=True, timeout=120)
            self.assertEqual(result.returncode, 0,
                             (result.stdout + result.stderr)[-2500:].decode(errors="replace"))
            with Image.open(folder / "swatches.png") as image:
                for i, key in enumerate(PRESETS):
                    x, y = i % 5 * 100, i // 5 * 100
                    stats = ImageStat.Stat(image.crop((x+5, y+5, x+95, y+95)).convert("L"))
                    self.assertTrue(10 < stats.mean[0] < 248, key)
                    self.assertGreater(stats.stddev[0], 1., key)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--worker"]:
        _render(Path(sys.argv[2]))
    else:
        unittest.main()
