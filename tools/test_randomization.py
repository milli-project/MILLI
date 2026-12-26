"""End-to-end tests of the opt-in manager and public simulation entry points."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from engine.randomization.manager import save_record
from engine.rendering import Renderer
from milli_sim import RandomizationManager, Scene, open_task

ROOT = Path(__file__).resolve().parents[1]
PRESETS = ROOT / "configs/randomization"
TEMPLATE = ROOT / "scenes/industrial/bearing.json"


class Sampling(unittest.TestCase):
    def test_shortcuts(self):
        self.assertFalse(RandomizationManager.load(False).enabled)
        self.assertFalse(RandomizationManager().enabled)
        standard = RandomizationManager.load(True)
        self.assertEqual(standard.sample(11), RandomizationManager(
            config={"lighting": True, "layout": True, "background": True}).sample(11))

    def test_streams_are_independent(self):
        manager = RandomizationManager(PRESETS / "default.yaml")
        a = manager.sample()
        self.assertEqual(a, manager.sample(42))
        self.assertEqual(a["seed"], 42)
        self.assertNotEqual(a, manager.sample(43))
        for channel in ("lighting", "background", "materials"):
            b = RandomizationManager(manager.config, **{channel + "_seed": 3}).sample()
            for other in a["seeds"]:
                if other != channel:
                    self.assertEqual(b["seeds"][other], a["seeds"][other])
                    self.assertEqual(b["visual"].get(other), a["visual"].get(other))
            self.assertNotEqual(b["visual"][channel], a["visual"][channel])
        # The record must be plain JSON for the independent renderer process.
        self.assertEqual(a, json.loads(json.dumps(a, allow_nan=False)))
        a["visual"].clear()
        self.assertTrue(manager.sample()["visual"])

    def test_validation(self):
        for kwargs in (dict(unknown=True), dict(seed=-1), dict(seed=True),
                       dict(max_attempts=0), dict(lighting={"count": 9}),
                       dict(lighting={"intensity": [2, 1]}),
                       dict(background={"type": "image", "files": ["../bad.png"]}),
                       dict(materials={"colors": [[0., 1., 2.]]})):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                RandomizationManager(**kwargs).sample()

    def test_record(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "nested/experiment.json"
            record = RandomizationManager(background=True).sample()
            save_record(path, record)
            self.assertEqual(json.loads(path.read_bytes()), record)
            with self.assertRaises(FileExistsError):
                save_record(path, record)


class Editor(unittest.TestCase):
    def test_disabled_and_rollback(self):
        scene = Scene()
        scene.add("bearing")
        scene.step(2)
        data, model = scene.data, scene.model
        before = data.qpos.copy()
        self.assertIsNone(scene.randomize({"enabled": False, "lighting": True}))
        calls = []

        def reject(candidate):
            calls.append(candidate.instances)
            return False

        with self.assertRaisesRegex(ValueError, "3 attempt"):
            scene.randomize(dict(layout=True, max_attempts=3), seed=9, validator=reject)
        self.assertEqual(len(set(calls)), 3)
        self.assertIs(scene.model, model)
        self.assertIs(scene.data, data)
        self.assertIsNone(scene.randomization)
        np.testing.assert_array_equal(data.qpos, before)
        self.assertGreater(data.time, 0)

    def test_edit_reroll_and_restore(self):
        cfg = dict(layout=True, lighting=True, seed=8,
                   distractors=dict(assets=["bearing"], count=2, min_distance=.03))
        scene = Scene()
        scene.add("bearing", position=(.8, 0, .06))
        baseline = scene.instances
        record = scene.randomize(cfg)
        scene.step()
        self.assertEqual(record, scene.randomize(cfg))
        self.assertEqual(scene.data.time, 0.)
        self.assertEqual(len(scene.instances), 3)
        scene.step()
        keep = scene.add("bearing", position=(.9, .2, .09))
        scene.remove("distractor_1")
        self.assertGreater(scene.data.time, 0.)
        scene.randomize(cfg)
        self.assertEqual(len(scene.instances), 4)
        scene.remove(keep)
        self.assertEqual(record, scene.randomize(cfg))
        scene.clear_randomization()
        self.assertEqual(baseline, scene.instances)
        self.assertIsNone(scene.randomization)

    def test_export_reopen_and_scoring_boundary(self):
        with TemporaryDirectory() as folder:
            scene = Scene.load(TEMPLATE)
            plan = scene.randomize(PRESETS / "default.yaml")
            self.assertEqual(len(plan["visual"]["lighting"]["lights"]), scene.model.nlight)
            with self.assertRaises(ValueError):
                scene.open_task()
            path = Path(folder) / "scene.json"
            scene.save(path)
            xml = scene.export_mjcf(path.with_suffix(".xml"))
            exported = mj.MjModel.from_xml_path(str(xml))
            self.assertEqual(exported.nlight, scene.model.nlight)
            self.assertEqual(exported.nskin, scene.model.nskin)
            self.assertEqual(exported.ngeom, scene.model.ngeom)
            loaded = Scene.load(path)
            self.assertFalse(loaded.tasks)
            loaded.compile()
            self.assertEqual(loaded.instances, scene.instances)
            self.assertEqual(loaded.randomization, plan)
            np.testing.assert_array_equal(scene.data.qpos, loaded.data.qpos)
            self.assertEqual(loaded.randomize(plan["config"], seed=plan["seed"]), plan)
            self.assertNotIn("arm", [i.name for i in Scene.load(path, mounted=False).instances])
            scene.clear_randomization()
            scene.open_task()

    def test_external_renderer(self):
        class Recorder(Renderer):
            def set_lighting(self, cfg):
                self.lamps = cfg.pop("lights")
                return ["ok"]

        scene = Scene()
        plan = scene.randomize(dict(lighting={"count": 3}))
        spy = Recorder()
        self.assertEqual(scene.configure_renderer(spy), ["ok"])
        self.assertEqual(spy.lamps, plan["visual"]["lighting"]["lights"])
        self.assertEqual(plan, scene.randomization)


class Native(unittest.TestCase):
    def test_calibrated_pose_and_control(self):
        for task in ("bearing-lock", "binder", "S01"):
            with self.subTest(task=task):
                def run(config, seed):
                    with open_task(task_id=task, robot="ac", randomization=config) as scene:
                        obs, _ = scene.reset(seed=seed)
                        q = scene.data.qpos.copy()
                        ctrl = scene.data.ctrl.copy()
                        if scene.randomization:
                            json.dumps(scene.randomization, allow_nan=False)
                            self.assertEqual(scene.randomization["manifest"]["seed"], 17)
                            self.assertEqual(scene.env.specification()["randomization"], scene.randomization)
                        self.assertNotIn("randomization", obs)
                        return q, ctrl, scene.randomization
                plain = run(None, 17)
                assert plain[2] is None
                active = run(dict(layout={"seed": 17}, lighting=True, background=True), 99)
                for i in (0, 1):
                    np.testing.assert_array_equal(plain[i], active[i])

    def test_fixed_episode(self):
        with open_task(case_key="base/01-ac-n00", randomization=dict(lighting=True)) as scene:
            actual = scene.env.prepare(9)
            self.assertEqual(actual, scene.case.seed)
            model = scene.model
            scene.reset(seed=actual)
            self.assertIs(model, scene.model)
            plan = scene.randomization
            self.assertEqual(plan["seeds"]["layout"], scene.case.seed)
            self.assertTrue(plan["native"]["fixed"])
            self.assertEqual(plan["seed"], 9)
            json.dumps(plan)
        with self.assertRaisesRegex(ValueError, "calibrated"):
            with open_task(task_id="binder", randomization=dict(distractors=True)):
                pass

    def test_worker_lifetime(self):
        from engine.randomization.episode import RandomizedEpisode

        class Case:
            task, arm = "demo", "test"

            def reset(self, seed):
                self.seed = seed
                return {}, {}

            def close(self):
                pass

        manager = RandomizationManager(seed=1, background=True)
        var = "MILLI_RANDOMIZATION_FILE"
        with patch.dict(os.environ, {var: "outer"}):
            episode = RandomizedEpisode(Case(), Case, manager, {})
            try:
                for seed in [4, 5]:
                    episode.reset(seed=seed)
                    path = Path(os.environ[var])
                    self.assertTrue(path.is_absolute())
                    self.assertEqual(json.loads(path.read_bytes()), manager.sample(seed)["visual"])
            finally:
                episode.close()
            self.assertFalse(path.exists())
            self.assertEqual(os.environ[var], "outer")
            with self.assertRaises(RuntimeError):
                episode.reset()


if __name__ == "__main__":
    unittest.main()
