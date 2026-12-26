"""Exercise resolved plans in real scientific robot views and a clear test view."""
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.camera import render
from engine.randomization import RandomizationManager
from engine.rendering import Renderer
from engine.rendering.mujoco import MujocoRenderer
from engine.rendering.preview import PreviewRenderer, load_visual


class PreviewTests(unittest.TestCase):
    def setUp(self):
        environment = patch.dict(os.environ)
        environment.start()
        self.addCleanup(environment.stop)
        os.environ.pop("MILLI_RANDOMIZATION_FILE", None)
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.file = Path(directory.name) / "visual.json"

    def enable(self, visual):
        self.file.write_text(json.dumps(visual), encoding="utf-8")
        os.environ["MILLI_RANDOMIZATION_FILE"] = str(self.file)

    def test_scientific_rgb_uses_same_plan_for_both_cameras(self):
        # The scientific harness also imports top-level milli_layouts.
        with patch.object(sys, "path", [str(Path(__file__).resolve().parents[1] / "engine"), *sys.path]):
            from engine.milli_scientific.workcells.benchtest import setup, Trial
            _, fixture = setup("S01")
            trial = Trial(fixture)
        model, data = trial.m, trial.d
        cameras = ["head", "wrist"]
        buffers = (data.qpos, data.qvel, data.ctrl, model.light_pos, model.geom_rgba,
                   model.geom_matid, model.geom_friction)
        originals = [array.copy() for array in buffers]
        original_time = data.time
        base = render(model, data, cameras, (160, 120))
        plan = RandomizationManager(seed=23, lighting={"types": ["sun"], "exposure": 0},
                                    materials=True, background=True).sample()["visual"]
        self.enable(plan)
        first = render(model, data, cameras, (160, 120))
        again = render(model, data, reversed(cameras), (160, 120))
        del os.environ["MILLI_RANDOMIZATION_FILE"]
        restored = render(model, data, cameras, (160, 120))
        for name in cameras:
            self.assertFalse(np.array_equal(first[name], base[name]))
            np.testing.assert_array_equal(first[name], again[name])
            np.testing.assert_array_equal(restored[name], base[name])
        for before, after in zip(originals, buffers):
            np.testing.assert_array_equal(before, after)
        self.assertEqual(data.time, original_time)

    def test_preview_diagnostics_and_decor(self):
        model = mj.MjModel.from_xml_string(
            '<mujoco><worldbody><geom name="desk" type="box" size=".1 .1 .1"/></worldbody></mujoco>')
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        scene = mj.MjvScene(model, maxgeom=512)
        mj.mjv_updateScene(model, data, mj.MjvOption(), None, mj.MjvCamera(), mj.mjtCatBit.mjCAT_ALL, scene)
        plan = RandomizationManager(seed=13, lighting={"types": ["area"], "count": 4},
                                    materials={"textures": True}, background=True).sample()["visual"]
        adapter = PreviewRenderer(model, scene)
        self.assertIsInstance(adapter, Renderer)
        count = scene.ngeom
        diagnostics = adapter.apply_randomization(plan)
        self.assertTrue(any("area" in issue for issue in diagnostics))
        self.assertTrue(any("texture" in issue for issue in diagnostics))
        # A complete room has no additional camera-facing backdrop.
        self.assertEqual(scene.ngeom, count + len(plan["background"]["props"]))
        self.assertEqual(scene.nlight, 4)
        np.testing.assert_allclose(scene.geoms[0].rgba[:3], plan["materials"][0]["color"])
        np.testing.assert_allclose(scene.geoms[count].pos, plan["background"]["props"][0]["position"])
        self.assertEqual(model.ngeom, 1)
        self.assertEqual(model.nlight, 0)

    def test_full_room_rotation_and_capacity(self):
        model = mj.MjModel.from_xml_string('<mujoco/>')
        prop = dict(position=[1., 0., 0.], size=[.1, .2, .3], color=[.2, .3, .4],
                    shape="pillow", rotation=[0, 45, 90])
        room = dict(type="room", room_version=1, color=[1., 1., 1.], props=[prop] * 350)
        for limit in (128, 350):
            scene = mj.MjvScene(model, maxgeom=limit)
            issues = PreviewRenderer(model, scene).set_background(room)
            self.assertEqual(scene.ngeom, limit)
            self.assertEqual(any("truncated" in s for s in issues), limit < 350)
            np.testing.assert_allclose(scene.geoms[0].mat[:, 2], [0., 2**-.5, 2**-.5], atol=1e-7)

    def test_direct_lighting_without_ambient_matches_editor(self):
        xml = """<mujoco><worldbody><camera name="cam" pos="0 0 1"/>
          <geom type="box" size=".6 .5 .03" rgba=".8 .8 .8 1"/></worldbody></mujoco>"""
        for kind in ("point", "sun", "area", "spot"):
            with self.subTest(kind=kind):
                lamp = dict(name="lamp", type=kind, position=[.1, .2, .9], target=[0, 0, 0],
                            color=[1., 1., 1.], intensity=1., size=.2, temperature=5000)
                settings = dict(lights=[lamp], ambient=0., exposure=0.)
                spec = mj.MjSpec.from_string(xml)
                native = spec.compile()
                MujocoRenderer(spec).set_lighting(settings)
                frames = []
                for model in (spec.compile(), native):
                    data = mj.MjData(model)
                    mj.mj_forward(model, data)
                    with mj.Renderer(model, 120, 160) as viewer:
                        viewer.update_scene(data, camera="cam")
                        if model is native:
                            PreviewRenderer.from_viewer(viewer).set_lighting(settings)
                        frames.append(viewer.render())
                self.assertGreater(frames[0][60, 80].mean(), 100.)
                np.testing.assert_array_equal(*frames)

    def test_preview_texture_matches_editor_and_leaves_native_texture_intact(self):
        xml = """<mujoco><asset>
          <texture name="base" type="2d" builtin="checker" rgb1="1 0 0" rgb2="0 1 0"
                   width="64" height="64"/>
          <material name="original" texture="base"/></asset>
          <worldbody><camera name="cam" pos="0 0 1"/>
          <geom name="desk" type="box" size=".6 .5 .03" material="original"/></worldbody></mujoco>"""
        model = mj.MjModel.from_xml_string(xml)
        original = model.tex_data.copy()
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        for preset in ("honey_oak", "terrazzo"):
            with self.subTest(preset=preset):
                plan = RandomizationManager(materials={"presets": [preset]}).sample(17)["visual"]
                spec = mj.MjSpec.from_string(xml)
                MujocoRenderer(spec, {"desk": "workbench"}).apply_randomization(plan)
                edited = spec.compile()
                state = mj.MjData(edited)
                mj.mj_forward(edited, state)
                with mj.Renderer(edited, 120, 160) as renderer:
                    renderer.update_scene(state, camera="cam")
                    reference = renderer.render()
                with mj.Renderer(model, 120, 160) as renderer:
                    adapter = PreviewRenderer.from_viewer(renderer)
                    renderer.update_scene(data, camera="cam")
                    baseline = renderer.render()
                    for _ in range(2):
                        renderer.update_scene(data, camera="cam")
                        adapter.apply_randomization(plan)
                        self.assertEqual(renderer.scene.geoms[0].texid, model.ntex)
                        np.testing.assert_array_equal(renderer.render(), reference)
                    renderer.update_scene(data, camera="cam")
                    np.testing.assert_array_equal(renderer.render(), baseline)
                np.testing.assert_array_equal(model.tex_data, original)

    def test_distant_color_panel_leaves_foreground_visible(self):
        model = mj.MjModel.from_xml_string(
            '<mujoco><worldbody><camera name="cam" pos="0 0 1"/>'
            '<geom type="sphere" size=".1" rgba="1 0 0 1"/></worldbody></mujoco>')
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        for kind in ("image", "hdri"):
            self.enable(dict(background=dict(type=kind, color=[0., 1., 0.])))
            with self.assertWarnsRegex(UserWarning, kind):
                frame = render(model, data, ["cam"], (160, 120))["cam"]
            self.assertGreater(frame[0, 0, 1], frame[0, 0, 0])
            self.assertGreater(frame[60, 80, 0], frame[60, 80, 1])
        with self.assertRaisesRegex(ValueError, "absolute"):
            load_visual("visual.json")


if __name__ == "__main__":
    unittest.main()
