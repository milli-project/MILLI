"""Check MJCF export against the live renderer, including contact isolation."""
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from engine.rendering import Renderer
from engine.rendering.mujoco import MujocoRenderer, apply_child_xml, apply_xml
from engine.randomization import background, materials

_BODY = """<mujoco><worldbody><body name="ball" pos="0 0 1"><freejoint/>
  <geom name="shape" type="sphere" size=".1" rgba="0 .5 .5 1"/>
  <geom name="mask" type="sphere" size=".05" group="3" rgba=".4 .5 .6 0"/>
  <light name="old" pos="0 0 1"/>
</body></worldbody></mujoco>"""
_DESK = "engine/workbench/precisioncell/data/desk.png"
_HDR = "engine/milli_living/maps/studio_small_09_1k.hdr"


def visual():
    lights = [dict(name=k, type=k, position=[1, 0, 2], target=[0, 0, 0],
                   intensity=1., color=[1., .8, .6], size=.2, temperature=5000)
              for k in ("area", "point", "spot", "sun")]
    decor = dict(position=[0, 0, 1], size=[2, 2, 2], color=[1., .2, .5])
    return dict(lighting=dict(lights=lights, exposure=.2, ambient=.15),
                background=dict(type="room", category="lab", color=[.2, .3, .7], props=[decor]),
                materials=[dict(target="table", color=[.8, .7, .4], roughness=.35,
                                metallic=.5, texture=_DESK)])


def fixture():
    spec = mj.MjSpec()
    spec.copy_during_attach = True
    spec.attach(mj.MjSpec.from_string(_BODY), prefix="top/", frame=spec.worldbody.add_frame())
    return spec


class RenderTests(unittest.TestCase):
    def test_physics_and_visibility(self):
        config = visual()
        original = deepcopy(config)
        plain = fixture().compile()
        spec = fixture()
        adapter = MujocoRenderer(spec, {"top": "workbench"})
        self.assertIsInstance(adapter, Renderer)
        self.assertEqual(adapter.apply_randomization({}), [])
        diagnostics = adapter.apply_randomization(config)
        self.assertEqual(config, original)
        self.assertTrue(any("area" in issue for issue in diagnostics))
        self.assertTrue(any("exposure" in issue for issue in diagnostics))
        edited = spec.compile()
        self.assertEqual(edited.nlight, 5)
        self.assertFalse(edited.light("top/old").active[0])
        self.assertEqual(edited.light("sun").type[0], mj.mjtLightType.mjLIGHT_DIRECTIONAL)
        np.testing.assert_allclose(edited.geom("top/shape").rgba[:3], [.8, .7, .4])
        np.testing.assert_array_equal(plain.geom("top/mask").rgba, edited.geom("top/mask").rgba)
        self.assertEqual(edited.nskin, 1)
        for field in ("nbody", "ngeom", "nsite", "geom_size", "geom_type", "body_mass",
                      "body_inertia", "geom_contype", "geom_conaffinity"):
            np.testing.assert_array_equal(getattr(plain, field), getattr(edited, field))
        for field in ("center", "extent", "meanmass", "meaninertia", "meansize"):
            np.testing.assert_array_equal(getattr(plain.stat, field), getattr(edited.stat, field))
        a, b = mj.MjData(plain), mj.MjData(edited)
        for model, data in ((plain, a), (edited, b)):
            mj.mj_step(model, data, nstep=25)
        self.assertEqual(b.ncon, 0)
        np.testing.assert_array_equal(a.qpos, b.qpos)
        np.testing.assert_array_equal(a.qvel, b.qvel)
        np.testing.assert_array_equal(a.qacc, b.qacc)
        scene = mj.MjvScene(edited, maxgeom=50)
        opts = mj.MjvOption()
        opts.sitegroup[:] = False
        mj.mjv_updateScene(edited, b, opts, None, mj.MjvCamera(), mj.mjtCatBit.mjCAT_ALL, scene)
        np.testing.assert_array_equal(scene.skinvert[:3], [-1, -1, 0])

    def test_export_matches_spec(self):
        for kind, filename in (("color", None), ("room", None), ("image", _DESK), ("hdri", _HDR)):
            with self.subTest(kind=kind), TemporaryDirectory() as tmp:
                config = visual()
                config["background"].update(type=kind, file=filename)
                spec = fixture()
                diagnostics = MujocoRenderer(spec, {"top": "product_table"}).apply_randomization(config)
                self.assertEqual(any("hdri" in item for item in diagnostics), kind == "hdri")
                live = spec.compile()
                out = Path(tmp)
                root = ET.fromstring('<mujoco><asset><model name="a" file="a.xml"/></asset><worldbody/></mujoco>')
                apply_xml(root, config, out / "resources")
                child = ET.fromstring(_BODY)
                apply_child_xml(child, "top", "product_table", config["materials"],
                                folder=out, replace_lights=True)
                ET.ElementTree(child).write(out / "a.xml")
                frame = ET.SubElement(root.find("worldbody"), "frame")
                ET.SubElement(frame, "attach", model="a", prefix="top/")
                ET.ElementTree(root).write(out / "combined.xml")
                exported = mj.MjModel.from_xml_path(str(out / "combined.xml"))
                for field in ("light_pos", "light_diffuse", "light_bulbradius", "light_type",
                              "light_active", "light_cutoff", "light_exponent", "light_castshadow",
                              "tex_data", "geom_matid", "geom_rgba", "mat_roughness",
                              "mat_metallic", "mat_texid", "geom_size", "geom_contype",
                              "skin_vert", "skin_face", "skin_rgba", "skin_bonebodyid"):
                    np.testing.assert_allclose(getattr(exported, field), getattr(live, field), err_msg=field)

    def test_catalog_texture(self):
        items = materials.sample({"textures": True}, np.random.default_rng(42))
        spec = fixture()
        self.assertEqual(MujocoRenderer(spec, {"top": "workbench"}).set_materials(items), [])
        live = spec.compile()
        self.assertEqual(live.ntex, 1)
        self.assertEqual(live.mat_texid[0, mj.mjtTextureRole.mjTEXROLE_RGB], 0)
        with TemporaryDirectory() as tmp:
            child = ET.fromstring(_BODY)
            apply_child_xml(child, "top", "workbench", items, folder=Path(tmp))
            exported = mj.MjModel.from_xml_string(ET.tostring(child, encoding="unicode"))
            np.testing.assert_array_equal(exported.tex_data, live.tex_data)

    def test_room_assemblies_preserve_physics_and_export(self):
        from engine.scene import Scene
        for category in background.CATALOG["rooms"]:
            with self.subTest(category=category), TemporaryDirectory() as tmp:
                scene = Scene()
                scene.add("workbench")
                scene.add("bearing", position=(.1, 0, .1))
                original, data = scene.compile()
                plan = scene.randomize({"background": {"categories": [category]}}, seed=48)
                props = plan["visual"]["background"]["props"]
                self.assertEqual(scene.model.nskin, len(props))
                self.assertTrue(any("oriented boxes" in s for s in scene.renderer_diagnostics))
                self.assertEqual(scene.model.ngeom, original.ngeom)
                np.testing.assert_array_equal(scene.model.geom_contype, original.geom_contype)
                np.testing.assert_array_equal(scene.model.geom_conaffinity, original.geom_conaffinity)
                mj.mj_step(original, data, nstep=10)
                scene.step(10)
                np.testing.assert_array_equal(data.qpos, scene.data.qpos)
                np.testing.assert_array_equal(data.qvel, scene.data.qvel)
                path = scene.export_mjcf(Path(tmp) / "assembled.xml")
                exported = mj.MjModel.from_xml_path(str(path))
                for attr in ("skin_vert", "skin_face", "skin_rgba", "geom_contype", "geom_conaffinity"):
                    np.testing.assert_array_equal(getattr(exported, attr), getattr(scene.model, attr))

    def test_table_presets_are_textured_and_portable(self):
        from engine.scene import Scene
        for preset in materials.PRESETS:
            with self.subTest(preset=preset), TemporaryDirectory() as tmp:
                scene = Scene()
                scene.add("workbench", name="desk")
                scene.randomize({"materials": {"presets": [preset]}}, seed=17)
                live = scene.model
                self.assertEqual(live.ntex, 1)
                self.assertGreater(float(live.tex_data.reshape(-1, 3).std(axis=0).max()), 1.)
                self.assertTrue(live.mat_texuniform[0])
                path = scene.export_mjcf(Path(tmp) / "table.xml")
                exported = mj.MjModel.from_xml_path(str(path))
                for attr in ("tex_data", "mat_texid", "mat_texrepeat", "mat_texuniform",
                             "mat_roughness", "mat_metallic", "geom_rgba"):
                    np.testing.assert_array_equal(getattr(exported, attr), getattr(live, attr))

    def test_missing_surface(self):
        issues = MujocoRenderer(fixture()).set_materials(visual()["materials"])
        self.assertTrue(any("table" in item for item in issues))

    def test_external_path(self):
        with self.assertRaises(ValueError):
            MujocoRenderer(fixture()).set_background(dict(type="image", color=[1, 1, 1], file="../outside.png"))


if __name__ == "__main__":
    unittest.main()
