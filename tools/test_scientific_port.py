"""Exercise simulated commands and file persistence through milli.robot/1."""

import json
import tempfile
from hashlib import sha256
import unittest
from pathlib import Path
from PIL import Image

import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim
from milli_eval import domains, protocol_v2
from engine.milli_scientific.workcells.registry import ROBOTS
from engine.milli_scientific.workcells.live_optics import rows
from engine.milli_scientific.workcells.assurance import instrument_checks


def hold(x):
    gaps = x["target_gripper"]
    return np.column_stack([x["target_q"].reshape(len(gaps), -1), gaps]).ravel()


class ScientificEntrance(unittest.TestCase):
    def test_all_registrations(self):
        index = domains.listing()
        self.assertEqual(set(ROBOTS), {f"S{n:02d}" for n in range(1, 31)})
        self.assertEqual(
            [index[k] for k in ("runnable", "engineering_runnable", "total_runnable")],
            [63, 30, 93],
        )
        self.assertEqual(domains.catalog(), protocol_v2.catalog())
        for key, arm in ROBOTS.items():
            spec = domains.require_runnable(key, arm)
            self.assertEqual(spec["workcell"], key)
            self.assertIn(arm, spec["robots"])
            self.assertEqual(spec["default_robot"], arm)
            self.assertEqual(set(spec["robots"]), set(spec["candidates"]))
            self.assertEqual(spec["status"], "engineering")
            self.assertEqual(spec, domains.design(spec["task"]))
            self.assertFalse(spec["scorecard"])

    def test_unsupported(self):
        for kw in [
            dict(hz=20),
            dict(robot="piper"),
            dict(reward="privileged_dense"),
            dict(hand="left"),
            dict(on_demand=True, observation="proprio"),
            dict(cameras=["microscope"]),
            dict(number=1),
            dict(horizon=6001),
            dict(start="handoff"),
        ]:
            with self.subTest(config=kw), self.assertRaises(ValueError):
                with milli_sim.environment(task_id="S16", **kw):
                    self.fail("unsupported configuration")

    def test_target_words(self):
        for k in ("S29", "S01"):
            for language in ("en", "zh"):
                with (
                    self.subTest(code=k, language=language),
                    milli_sim.environment(
                        task_id=k, observation="proprio", language=language
                    ) as (
                        case,
                        env,
                    ),
                ):
                    prompts = set()
                    for seed in (0, 2, 37):
                        a, _ = env.reset(seed=seed)
                        goal = env.instruction["layout"]["target"]
                        self.assertIn(format(goal, "g"), a["instruction"])
                        self.assertNotIn("{target}", a["instruction"])
                        self.assertTrue(env.observation_space.contains(a))
                        prompts.add(a["instruction"])
                    self.assertGreater(len(prompts), 1)

    def test_pose_and_increment_clocks(self):
        for cmd in ("joint", "pose_base", "delta_base", "delta_tool"):
            with (
                self.subTest(command=cmd),
                milli_sim.environment(
                    "S17", observation="state", command=cmd, horizon=2
                ) as (
                    _,
                    env,
                ),
            ):
                with self.assertRaises(RuntimeError):
                    env.step(np.zeros(3))
                x, _ = env.reset(seed=0)
                self.assertIn("qvel", x)
                H = hold(x)
                sides = env.interface().active_sides
                self.assertEqual(len(sides), 2)
                u = []
                for side, b in zip(sides, np.split(H, len(sides)), strict=True):
                    p, F = env.forward(b[:-1], side)
                    u.append(
                        b
                        if cmd == "joint"
                        else np.r_[p, Rotation.from_matrix(F).as_quat(), b[-1]]
                        if cmd == "pose_base"
                        else np.r_[np.zeros(6), b[-1]]
                    )
                u = np.concatenate(u)
                self.assertTrue(env.action_space.contains(u))
                bad = u.copy()
                if cmd == "pose_base":
                    bad[-5:-1] = 0
                else:
                    bad[-1] = np.nan
                with self.assertRaises(ValueError):
                    env.step(bad)
                self.assertEqual(env.idx, 0)
                x, r, ok, timeout, _ = env.step(u)
                self.assertTrue(env.observation_space.contains(x))
                self.assertFalse(r or ok or timeout)
                self.assertEqual(env.report()["ticks"], 40)
                self.assertFalse(env.report()["finished"])
                with self.assertRaises(ValueError):
                    env.challenge()
                self.assertEqual(env.idx, 1)
                x, r, ok, timeout, _ = env.step(u)
                self.assertFalse(r or ok)
                self.assertTrue(timeout)
                first = env.report()
                self.assertFalse(first["success"])
                self.assertEqual(first, env.finish())
                first["score"].clear()
                self.assertTrue(env.report()["score"])
                with self.assertRaises(RuntimeError):
                    env.step(u)
            with self.assertRaises(RuntimeError):
                env.reset(seed=0)

    def test_lazy_camera_and_receipts(self):
        with tempfile.TemporaryDirectory() as folder:
            settings = dict(
                task_id="S01",
                observation="rgb_proprio",
                cameras=["head"],
                width=160,
                horizon=2,
                stride=2,
            )
            with milli_sim.environment(**settings) as (_, env):
                obs, _ = env.reset(seed=2)
                expected = obs["images"]["head"]
                self.assertTrue(env.observation_space.contains(obs))
                self.assertEqual(expected.shape, (120, 160, 3))
                u = hold(obs)
                env.step(u)
                last = env.step(u)[0]["images"]["head"]
            with milli_sim.environment(out=folder, on_demand=True, **settings) as (
                _,
                env,
            ):
                obs, _ = env.reset(seed=2)
                z = env.step(hold(obs))[0]
                y = env.step(hold(z))[0]
                path = env.path / "engineering.json"
                self.assertEqual(json.loads(path.read_text())["camera_receipts"], {})
                self.assertTrue(env.observation_space.contains(obs))
                self.assertTrue(np.array_equal(z["images"]["head"], expected))
                self.assertTrue(np.array_equal(y["images"]["head"], last))
                rec = json.loads(path.read_text())["camera_receipts"]
                self.assertEqual(
                    rec,
                    {
                        str(t): {"head": sha256(m.tobytes()).hexdigest()}
                        for t, m in ((0, expected), (2, last))
                    },
                )
                env.reset(seed=2)
                self.assertNotEqual(env.path, path.parent)
                self.assertTrue(path.exists())
                with self.assertRaises(RuntimeError):
                    obs["images"]["head"]

    def test_live_snapshots_preserve_running_trial(self):
        for key, retain in (("S15", [0, 1, 2]), ("S17", [0, 2])):
            with (
                self.subTest(cell=key),
                milli_sim.environment(key, observation="proprio", horizon=3) as (
                    _,
                    env,
                ),
                tempfile.TemporaryDirectory() as tmp,
            ):
                obs, _ = env.reset(seed=0)
                for _ in range(2):
                    obs = env.step(hold(obs))[0]
                b = env._trial
                root = Path(tmp)
                ids = list(range(b.m.ngeom))
                lens = next(x for x in b.rig.poses(b.d) if x["name"] == "head")
                before = [
                    a.copy()
                    for a in (
                        b.d.qpos,
                        b.d.qvel,
                        b.d.ctrl,
                        b.d.geom_xpos,
                        b.d.geom_xmat,
                    )
                ]
                now = b.d.time
                packet = rows(b, ids, root, lens)
                self.assertEqual(packet["latest"], env.idx)
                self.assertEqual(packet["retained"], len(retain))
                self.assertEqual(now, b.d.time)
                for field, recorded in zip(
                    (b.d.qpos, b.d.qvel, b.d.ctrl, b.d.geom_xpos, b.d.geom_xmat),
                    before,
                    strict=True,
                ):
                    np.testing.assert_array_equal(field, recorded)
                with np.load(root / "poses.npz", allow_pickle=False) as f:
                    np.testing.assert_array_equal(f["tick"], retain)
                    np.testing.assert_array_equal(
                        f["world"][-1, :, :3], b.d.geom_xpos * 1000.0
                    )
                    self.assertEqual(
                        sha256(f["world"].tobytes()).hexdigest(), packet["poses_sha256"]
                    )
                self.assertEqual(
                    set(json.loads((root / "frames.json").read_text())["observations"]),
                    set(map(str, retain)),
                )
                if key == "S17":
                    port = json.loads((root / "ports" / "inspection.json").read_text())
                    self.assertEqual(port["frame"], [0, None, 1])
                self.assertEqual(env.idx, 2)
                self.assertFalse(b.captures)

    def test_live_snapshots_reject_changed_calibration(self):
        with (
            milli_sim.environment("S17", observation="proprio", horizon=3) as (_, env),
            tempfile.TemporaryDirectory() as tmp,
        ):
            env.reset(seed=0)
            b = env._trial
            lens = next(x for x in b.rig.poses(b.d) if x["name"] == "head")
            with self.assertRaisesRegex(RuntimeError, "registration changed"):
                rows(b, [0], Path(tmp), dict(lens, K=np.eye(3)))
            self.assertFalse(list(Path(tmp).iterdir()))
            self.assertEqual(env.idx, 0)

    def test_auxiliary_pixel_replay_at_interruption(self):
        with (
            tempfile.TemporaryDirectory() as folder,
            milli_sim.environment(
                "S17", observation="proprio", out=folder, horizon=4
            ) as (_, env),
        ):
            obs, _ = env.reset(seed=0)
            for _ in range(2):
                obs = env.step(hold(obs))[0]
                pixels, _ = env.image("inspection")
            self.assertEqual(env.finish()["ticks"], 80)
            ep = json.loads((env.path / "episode.json").read_text())
            self.assertEqual([item["tick"] for item in ep["captures"]], [1, 2])
            instrument_checks(env.path, ep)
            pixels[0, 0] ^= 1
            Image.fromarray(pixels).save(env.path / ep["captures"][-1]["file"])
            with self.assertRaisesRegex(ValueError, "exposure differs"):
                instrument_checks(env.path, ep)

    def test_load_holds_and_sensor_cycle(self):
        with milli_sim.environment("S03", observation="proprio", horizon=25) as (
            _,
            env,
        ):
            obs, _ = env.reset(seed=0)
            with self.assertRaises(ValueError):
                env.challenge()
            self.assertEqual(env.idx, 0)
            env.step(hold(obs))
            after = env.challenge()
            self.assertEqual(env.idx, 25)
            self.assertEqual(after["time_s"][0], 0.5)
            self.assertEqual(env.finish()["ticks"], 1000)
        with milli_sim.environment("S05", observation="proprio", horizon=116) as (
            _,
            env,
        ):
            obs, _ = env.reset(seed=0)
            with self.assertRaises(ValueError):
                env.finish()
            a, b = env.profile()
            self.assertEqual(a.shape, b.shape)
            self.assertEqual(env.idx, 116)
            self.assertTrue(env.report()["finished"])
            self.assertEqual(env.report()["ticks"], 4640)


if __name__ == "__main__":
    unittest.main()
