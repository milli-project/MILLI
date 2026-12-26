"""Checks for candidate generation independent of the render workers."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from engine.randomization.layout import propose, validate_config
from engine.randomization.validation import validate
from engine.scene import Scene


class LayoutTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for group, name, body in (
            ("parts", "bead", '<freejoint name="free"/><geom type="sphere" size=".02"/>'),
            ("robots", "rig", '<camera name="head" pos="0 0 1"/>'),
        ):
            folder = self.root / group / name
            folder.mkdir(parents=True)
            (folder / "asset.json").write_text(json.dumps(dict(id=name, category=group)))
            (folder / "model.xml").write_text(
                f'<mujoco><worldbody><body name="{name}">{body}</body></worldbody></mujoco>')
        self.scene = Scene(directory=self.root, timestep=.001)
        self.scene.add("bead", name="part", position=(0., 0., .1))
        self.scene.add("bead", name="support", position=(.25, 0., .1), fixed=True)
        self.scene.add("rig")

    def sample(self, layout=None, distractors=None, seed=7):
        items = propose(self.scene, layout or {}, distractors or {},
                        np.random.default_rng(seed), np.random.default_rng(1))
        candidate = Scene(directory=self.root, timestep=.001)
        candidate._replace(items)
        candidate.compile()
        return candidate

    def test_repeatable_independent_streams(self):
        layout = dict(position_range=.05, rotation_range=90.)
        extras = dict(categories=["parts"], count=[2, 2], rotation_range=0.)
        first = self.sample(layout, extras)
        self.assertIsNone(self.scene.model)
        self.scene.compile()
        again = self.sample(layout, extras)
        self.assertEqual(first.instances, again.instances)
        changed = self.sample(layout, extras, seed=100)
        self.assertNotEqual(changed.instances[0], first.instances[0])
        self.assertEqual(changed.instances[1:], first.instances[1:])
        self.assertEqual(self.scene.instances[1:], first.instances[1:3])
        self.assertEqual(first.instances[0].position[2], .1)
        self.assertEqual(len(first.instances), 5)
        np.testing.assert_allclose(first.data.joint("part/free").qpos[:3], first.instances[0].position)

    def test_targets_and_free_joint_initial(self):
        self.scene.add("bead", name="explicit", position=(.2, .1, .1),
                       initial={"free": [.2, .1, .1, 1, 0, 0, 0]})
        candidate = self.sample(dict(targets=["support", "explicit"]))
        self.assertNotEqual(candidate.instances[1], self.scene.instances[1])
        placed = candidate.instances[-1]
        np.testing.assert_allclose(candidate.data.joint("explicit/free").qpos, placed.position + placed.quat)
        self.assertEqual(candidate.instances[0], self.scene.instances[0])
        self.assertEqual(self.sample(dict(exclude=["part", "explicit"])).instances, self.scene.instances)
        for name in ("absent", "rig"):
            with self.assertRaises(ValueError):
                self.sample(dict(targets=[name]))

    def test_contact_and_spacing(self):
        self.scene.compile()
        for fixed in (False, True):
            extras = dict(assets=["bead"], fixed=fixed, bounds=[[.26, 0., .1]]*2)
            candidate = self.sample(distractors=extras)
            with self.assertRaisesRegex(ValueError, "collision"):
                validate(self.scene, candidate, {}, extras)
            extras["collision_check"] = False
            validate(self.scene, candidate, {}, extras)
            with self.assertRaisesRegex(ValueError, "min_distance"):
                validate(self.scene, candidate, {}, dict(extras, min_distance=.05))
        self.scene.add("bead", name="existing", position=(.25, 0., .1))
        same = dict(targets=["existing"], position_range=0., rotation_range=0.)
        validate(self.scene, self.sample(same), same, {})

    def test_geometric_checks(self):
        self.scene.compile()
        layout = dict(targets=["part"], position_range=0., rotation_range=0.,
                      reach_center=[0., 0., 0.], reach_radius=.2, camera="head")
        candidate = self.sample(layout)
        validate(self.scene, candidate, layout, {})
        with self.assertRaisesRegex(ValueError, "reach_radius"):
            validate(self.scene, candidate, dict(layout, reach_radius=.05), {})
        with self.assertRaisesRegex(ValueError, "bounds"):
            self.sample(dict(layout, bounds=[[1, 2, 3], [4, 5, 6]]))
        self.scene.add("bead", name="obstacle", position=(0., 0., .5), fixed=True)
        with self.assertRaisesRegex(ValueError, "not visible"):
            validate(self.scene, self.sample(layout), layout, {})

    def test_settle_probe_is_isolated(self):
        self.scene.compile()
        layout = dict(settle_steps=100, settle_tolerance=.001)
        candidate = self.sample(layout)
        start = candidate.data.qpos.copy()
        with self.assertRaisesRegex(ValueError, "settle_tolerance"):
            validate(self.scene, candidate, layout, {})
        np.testing.assert_array_equal(candidate.data.qpos, start)
        self.assertEqual(candidate.data.time, 0.)

    def test_invalid_parameters(self):
        for layout in [dict(position_range=np.nan), dict(position_range=[1, -1, 0]),
                       dict(rotation_range=True), dict(camera=None), dict(settle_steps=1.5),
                       dict(targets="part"), dict(reach_radius=12), dict(collision_check=1),
                       dict(seed=-1), dict(unknown=True)]:
            with self.subTest(layout=layout), self.assertRaises(ValueError):
                validate_config(layout, {})
        for extra in [dict(count=[3, 1]), dict(count=True), dict(bounds=[[0, 1], [0, 2]]),
                      dict(assets=["bead"], categories=["parts"]), dict(assets=[]),
                      dict(categories=["missing"]), dict(fixed=1)]:
            with self.subTest(extra=extra), self.assertRaises(ValueError):
                self.sample(distractors=extra)


if __name__ == "__main__":
    unittest.main()
