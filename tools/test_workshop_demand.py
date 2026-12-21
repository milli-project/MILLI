"""Exercise the actual PiPER harness against a deterministic pose-sensitive camera."""

import hashlib
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image

from milli_panel import environment
from milli_panel.workshop.vision import make_cycles


class Camera:
    """Index pixels by the complete camera and body transform at capture time."""

    def __init__(self, model, arm, scene, width, samples, threads):
        self.width = width
        self.calls = []

    def frame(self, d, mount):
        key = d.xpos.tobytes() + d.xquat.tobytes() + repr(mount).encode()
        self.calls.append(mount["name"])
        return np.resize(
            np.frombuffer(hashlib.sha256(key).digest(), dtype=np.uint8), (self.width * 3 // 4, self.width, 3)
        )

    def observe(self, d, rig):
        return {k["name"]: self.frame(d, k) for k in rig.poses(d)}

    def close(self):
        pass


class DemandTests(unittest.TestCase):
    def test_scheduled_pose_delayed_reads_and_complete_actions(self):
        def run(sparse, output):
            packets = []
            retained = []
            with environment(
                "inspect",
                difficulty="hard",
                observation="rgb_proprio",
                command="pose_base",
                renderer="cycles",
                width=160,
                horizon=13,
                stride=4,
            ) as env:
                from precisionbench import Harness
                from precisionbench.core import fingerprint

                from milli_panel.demand import CameraHarness

                def controller(obs):
                    images = obs["images"]
                    self.assertEqual(tuple(images), ("head", "wrist"))
                    t = round(obs["time_s"][0] * 50)
                    self.assertAlmostEqual(obs["exposure_s"][0], (t // 4) * 4 / 50)
                    if t == 0:
                        retained.append(images)
                    bare = {k: v for k, v in obs.items() if k != "images"}
                    if t in (2, 3, 7, 9):
                        frame = images["wrist"]
                        self.assertFalse(frame.flags.writeable)
                        self.assertIs(images["wrist"], frame)
                        bare["wrist"] = frame.copy()
                        frame.setflags(write=True)
                        frame[:] = 0
                    packets.append(fingerprint(bare))
                    target = np.r_[obs["tcp"], obs["gripper"]]
                    target[0] += 0.0003
                    return target

                with (
                    patch("milli_panel.demand.Renderer", Camera),
                    patch("milli_living.render.Renderer", Camera),
                ):
                    harness = (
                        CameraHarness(env, controller, folder=output) if sparse else Harness(env, controller)
                    )
                    result = harness.run(1)
                    self.assertIsNone(env.mounted)
                    if sparse:
                        self.assertEqual(env.renderer.calls, ["wrist"] * 3)
                        with self.assertRaisesRegex(RuntimeError, "inside the policy"):
                            retained[0]["head"]
                        self.assertEqual(
                            [(r["tick"], r["exposure_tick"]) for r in result["rgb_reads"]],
                            [(2, 0), (3, 0), (7, 4), (9, 8)],
                        )
                        for r in result["rgb_reads"]:
                            with Image.open(output / f"wrist-{r['exposure_tick']}.png") as im:
                                self.assertEqual(hashlib.sha256(im.tobytes()).hexdigest(), r["rgb_sha256"])
                        self.assertEqual(len(list(output.glob("*.png"))), 3)
                        self.assertEqual(len({r["rgb_sha256"] for r in result["rgb_reads"]}), 3)
                    else:
                        self.assertEqual(len(env.renderer.calls), 8)
                    return packets, result, harness.rewards

        with tempfile.TemporaryDirectory() as folder:
            reference, dense, rewards = run(False, None)
            packets, sparse, actual = run(True, Path(folder))
        self.assertEqual(reference, packets)
        self.assertEqual(rewards, actual)
        for k in ("steps", "queries", "metrics", "action_sha256"):
            self.assertEqual(dense[k], sparse[k])
        self.assertNotEqual(dense["observation_chain"], sparse["observation_chain"])

    def test_no_read_skips_renderer_and_error_detaches(self):
        with environment(
            "recover", observation="rgb_proprio", command="pose_base", renderer="cycles", width=160, horizon=3
        ) as env:
            from milli_panel.demand import CameraHarness

            def hold(obs):
                return np.r_[obs["tcp"], obs["gripper"]]

            with patch("milli_panel.demand.Renderer", side_effect=AssertionError("unused")):
                self.assertEqual(CameraHarness(env, hold).run(1)["rgb_reads"], [])
                with self.assertRaises(KeyError):
                    CameraHarness(env, lambda obs: obs["images"]["review"]).run(2)
                self.assertIsNone(env.mounted)

    def test_blank_input_holds_for_both_tasks(self):
        for task in ("inspect", "recover"):
            with environment(task, observation="rgb_proprio", renderer="cycles", command="pose_base") as env:
                env.prepare(seed=2)
                policy = make_cycles(env.interface())
                obs = dict(env._signals(), images={"head": np.zeros((240, 320, 3), dtype=np.uint8)})
                np.testing.assert_array_equal(policy(obs), np.r_[obs["tcp"], obs["gripper"]])
                self.assertTrue(policy.milli_diagnostics()["abstention"])


if __name__ == "__main__":
    unittest.main()
