"""Sensor boundaries, through-hole topology and deterministic offline replay."""
import json
from pathlib import Path
import tempfile
import unittest

import mujoco as mj
import numpy as np

from milli_panel import ALL_TASKS, environment
from milli_panel.__main__ import trial
from milli_panel.review import camera, render, replay, shot_index


class WorkshopOpticsTests(unittest.TestCase):
    def test_fixture_transfer_and_camera_isolation(self):
        for task in ALL_TASKS:
            with self.subTest(task=task), environment(task) as env:
                obs, _ = env.reset(seed=2)
                from milli_living.fixture_geometry import fixture_geometry
                from milli_living.render import Renderer
                cfg = fixture_geometry(env.m, task)
                self.assertEqual(set(cfg), {"task", "parts"})
                self.assertNotIn("review", env.rig.keys)
                self.assertNotIn("images", obs)
                for part in cfg["parts"]:
                    g = env.m.geom(part["name"])
                    self.assertEqual(int(g.group[0]), 1)
                    self.assertEqual(part["body"], env.m.body(int(g.bodyid[0])).name)
                    self.assertIn(part["kind"], ("box", "mesh", "sphere", "cylinder", "capsule"))
                for name in env.rig.keys:
                    self.assertEqual(camera(env, env.d, name), env.rig.cameras[name].sample(env.d))
                # The live renderer rejects the review lens before starting any worker I/O.
                worker = Renderer.__new__(Renderer)
                worker.film = False
                for view in ("review", "detail"):
                    with self.assertRaisesRegex(ValueError, "only available"):
                        worker.frame(env.d, camera(env, env.d, view))

    def test_shared_cut_faces_removed_without_capping_holes(self):
        for task, names in (("thread", ("eye/0", "ferrule/0")),
                            ("sleeve", ("sleeve/barrel0", "sleeve/flange0"))):
            for level in ("easy", "nominal", "hard"):
                with self.subTest(task=task, level=level), environment(task, difficulty=level) as env:
                    env.reset(seed=0)
                    from milli_living.fixture_geometry import fixture_geometry
                    parts = {g["name"]: g for g in fixture_geometry(env.m, task)["parts"]}
                    for name in names:
                        obj = parts[name]
                        f = np.array(obj["faces"])
                        edges = np.vstack([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
                        # Directed edge pairs, no interior walls. A closed solid
                        # with a single through-hole has Euler characteristic 0.
                        self.assertCountEqual(map(tuple, edges), map(tuple, edges[:, ::-1]))
                        self.assertEqual(len(np.unique(f))-len(edges)//2+len(f), 0)
                        vertices = np.asarray(obj["vertices"])
                        if name == "eye/0":
                            yz = vertices[:, 1:]-[0., 34.]
                            throat = np.linalg.norm(yz, axis=1).min()*np.cos(np.pi/24)
                            self.assertAlmostEqual(throat, env.scene.radius, places=4)
                        elif name == "sleeve/barrel0":
                            bore = np.linalg.norm(vertices[:, :2], axis=1).min()*np.cos(np.pi/48)
                            self.assertAlmostEqual(bore, 7.+env.scene.radial, places=4)

    def test_rendered_jacket_follows_bent_physics_links(self):
        with environment("pull") as env:
            env.reset(seed=0)
            from milli_living.fixture_geometry import fixture_geometry
            links = [p for p in fixture_geometry(env.m, "pull")["parts"]
                     if p["name"].startswith("jacket/")]
            self.assertEqual(len(links), 10)
            for i in range(len(links)):
                a = .035*(i+1)
                env.d.joint(f"bend/{i}").qpos[:] = [np.cos(a), 0., np.sin(a), 0.]
            mj.mj_forward(env.m, env.d)
            for i, link in enumerate(links):
                pose = env.d.body(link["body"])
                end = pose.xpos+pose.xmat.reshape(3, 3) @ (np.array(link["xyz"])*.002)
                expected = env.d.geom(link["name"]).xpos
                np.testing.assert_allclose(.5*(pose.xpos+end), expected, atol=1.e-10)
                if i+1 < len(links):
                    np.testing.assert_allclose(end, env.d.body(links[i+1]["body"]).xpos, atol=1.e-10)

    def test_replay_compares_pose_contacts_score_and_archive(self):
        with tempfile.TemporaryDirectory() as path:
            out = Path(path).resolve()
            info = trial("dial", "easy", 2, out=out)
            (out/"episode.json").write_text(json.dumps(info))
            with np.load(out/"trajectory.npz") as capture:
                trace = dict(capture)
            with environment("dial", difficulty="easy") as env:
                q = replay(env, info, trace)
                self.assertEqual(shot_index(env, "final"), len(q)-1)
                self.assertGreater(shot_index(env, "grasp"), 0)
                with self.assertRaises(ValueError):
                    shot_index(env, str(len(q)))
                q[1, 0] += 1.e-6
                with self.assertRaisesRegex(ValueError, "Pose diverged"):
                    replay(env, info, trace)
                q[1, 0] = env.d.qpos[0]
                original = trace["samples"][0, 0]
                trace["samples"][0, 0] += .0001
                with self.assertRaisesRegex(ValueError, "Contact trace"):
                    replay(env, info, trace)
                trace["samples"][0, 0] = original
                info["report"]["success"] = not info["report"]["success"]
                with self.assertRaisesRegex(ValueError, "score differs"):
                    replay(env, info, trace)
            with (out/"trajectory.npz").open("ab") as f:
                f.write(b"altered")
            with self.assertRaisesRegex(ValueError, "intact"):
                render(out, out/"views", ["head-0"], 320, 1, 1)


if __name__ == "__main__":
    unittest.main()
