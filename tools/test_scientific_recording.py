"""Public-input reconstruction, exposure retention and geometry diagnostics."""

from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation
from milli_sim import environment
from engine.milli_scientific.workcells.diagnostics import diagnose
from engine.milli_scientific.workcells.recording import verify_record
from engine.milli_scientific.workcells.return_home import return_home
from engine.milli_scientific.workcells.skin import reopen
from engine.milli_scientific.workcells.verification import exact_replay


class ScientificRecording(unittest.TestCase):
    def test_deferred_with_stride_and_modified_input(self):
        with (
            TemporaryDirectory() as folder,
            environment(
                "S01",
                robot="panda",
                width=160,
                horizon=2,
                stride=2,
                out=folder,
                on_demand=True,
                command="delta_tool",
                cameras=["head", "wrist"],
            ) as (_, env),
        ):
            original, _ = env.reset(seed=0)
            env.image("wrist")
            action = np.r_[0.00005, np.zeros(5), 0.054]
            with self.assertRaises(ValueError):
                env.step(action[:-1])
            missed = env.step(action)[0]
            last = env.step(action)[0]
            path = env.path
            first = original["images"]["head"]
            np.testing.assert_array_equal(first, missed["images"]["head"])
            self.assertEqual(len(list((path / "observations").glob("*.png"))), 2)
            b, _ = reopen(path)
            self.assertEqual(verify_record(path, b)["automatic_frames"], 2)
            last["images"]["wrist"]
            checked = verify_record(path, b, render=True)
            self.assertEqual(checked["automatic_rerendered"], 4)
            self.assertEqual(checked["manual_rerendered"], 1)
            self.assertEqual(checked["calls"], 2)
            report = diagnose(path, target="s01_coating4")
            self.assertEqual(report["frames"], 3)
            self.assertEqual(report["cameras"]["head"]["center_ray_hits"], 3)
            with self.assertRaisesRegex(ValueError, "unknown geom"):
                diagnose(path, target="not_a_part")
            with self.assertRaisesRegex(ValueError, "explicitly"):
                return_home(path, Path(folder) / "return")
            with self.assertRaisesRegex(ValueError, "task not successful"):
                return_home(path, Path(folder) / "return", execute=True)
            photo = path / "observations/000002-wrist.png"
            raw = photo.read_bytes()
            with Image.open(photo) as source:
                changed = np.array(source)
            changed[0, 0, 0] ^= 1
            Image.fromarray(changed).save(photo)
            with self.assertRaisesRegex(ValueError, "pixel digest"):
                verify_record(path, b)
            photo.write_bytes(raw)
            ledger = path / "engineering.json"
            packet = json.loads(ledger.read_bytes())
            self.assertEqual(packet["public_calls"][0]["action"], action.tolist())
            packet["public_calls"][0]["action"][0] = 0.0
            ledger.write_text(json.dumps(packet))
            with self.assertRaisesRegex(ValueError, "engineering.json digest"):
                verify_record(path, b)
            # Even a newly computed ledger digest cannot hide an IK discrepancy.
            record = path / "episode.json"
            ep = json.loads(record.read_bytes())
            ep["recording"]["engineering_sha256"] = sha256(
                ledger.read_bytes()
            ).hexdigest()
            record.write_text(json.dumps(ep))
            with self.assertRaisesRegex(ValueError, "converted delta_tool"):
                verify_record(path, b)

    def test_pose_with_four_cameras_and_load_cycle(self):
        with (
            TemporaryDirectory() as folder,
            environment(
                "S17",
                robot="piper",
                paired=True,
                width=96,
                out=folder,
                command="pose_base",
                horizon=25,
            ) as (_, env),
        ):
            obs, _ = env.reset(seed=0)
            self.assertEqual(len(obs["images"]), 4)
            controls = []
            for side, q, gap in zip(
                env.interface().active_sides,
                np.split(obs["target_q"], 2),
                obs["target_gripper"],
                strict=True,
            ):
                p, R = env.forward(q, side)
                controls.extend([*p, *Rotation.from_matrix(R).as_quat(), gap])
            env.step(controls)
            env.image("inspection")
            env.challenge()
            path = env.path
            report = exact_replay(path, Path(folder) / "replay")["recording"]
            self.assertEqual(report["mode"], "pose_base")
            self.assertEqual(report["calls"], 2)
            self.assertEqual(report["automatic_rerendered"], 12)
            self.assertEqual(report["manual_rerendered"], 1)
            result = diagnose(path, main="right")
            self.assertEqual(len(result["wrists"]), 2)
            self.assertEqual(len(result["cameras"]), 4)
            self.assertEqual(result["frames"], 26)

    def test_profile_and_no_visual_stream(self):
        with (
            TemporaryDirectory() as folder,
            environment("S05", observation="proprio", out=folder, horizon=116) as (
                _,
                env,
            ),
        ):
            env.reset(seed=0)
            env.profile()
            report = verify_record(env.path, reopen(env.path)[0], render=True)
            self.assertEqual(report["calls"], 1)
            self.assertEqual(report["automatic_frames"], 0)
            self.assertEqual(report["manual_rerendered"], 2)

    def test_seeded_delta_replay(self):
        with (
            TemporaryDirectory() as folder,
            environment(
                "S01",
                observation="proprio",
                command="delta_base",
                out=folder,
                horizon=1,
                spatial=True,
            ) as (_, env),
        ):
            env.reset(seed=37)
            env.step(np.r_[0.00001, np.zeros(5), 0.054])
            report = exact_replay(env.path, Path(folder) / "replay")
            self.assertTrue(report["passed"])
            self.assertTrue(report["recording"]["public_commands_verified"])


if __name__ == "__main__":
    unittest.main()
