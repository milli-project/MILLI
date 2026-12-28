"""Scientific exposure and display regressions. No Blender installation required."""
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from engine.milli_scientific.workcells.assurance import capture_checks
from engine.milli_scientific.workcells.frames import export
from engine.milli_scientific.workcells.live_optics import rows
from engine.milli_scientific.workcells.sensor import check_exposure
from examples.environment import hold
from milli_sim import environment


class StudioReplay(unittest.TestCase):
    def test_history_snapshot_preserves_zero(self):
        with (
            TemporaryDirectory() as tmp,
            environment("S15", observation="proprio", horizon=2) as (_, env),
        ):
            obs, _ = env.reset(seed=0)
            env.step(hold(obs))
            b = env._trial
            # A previous held press has latched a reference. A camera read
            # must not count as a rewind even though it inspects tick zero.
            b.scene.update_zero(b.d.time - .12, True, 16.)
            b.scene.update_zero(b.d.time, True, 16.)
            before = b.scene.indicate(b.m, b.d)
            self.assertTrue(before["zeroed"])
            lens = b.rig.cameras["head"].sample(b.d)
            rows(b, [0], Path(tmp), lens)
            self.assertEqual(b.scene.indicate(b.m, b.d), before)

    def test_default_stride_retains_cameras_and_measurements(self):
        blank = np.zeros((480, 640, 3), dtype=np.uint8)
        for key, ticks in (("S17", [0, 1, 4, 5]), ("S15", list(range(6)))):
            with (
                self.subTest(key=key),
                TemporaryDirectory() as tmp,
                environment(key, observation="proprio", horizon=5, out=tmp) as (_, env),
                patch("engine.milli_scientific.workcells.camera.render", return_value={"head": blank}),
            ):
                obs, _ = env.reset(seed=0)
                for i in range(5):
                    obs = env.step(hold(obs))[0]
                    if i == 0:
                        env.image("head")
                out = Path(tmp) / "offline"
                export(env.path, out)
                with np.load(out / "poses.npz") as poses:
                    np.testing.assert_array_equal(poses["tick"], ticks)
                info = json.loads((out / "frames.json").read_text())
                self.assertEqual(set(info["observations"]), set(map(str, ticks)))
                episode = json.loads((env.path / "episode.json").read_text())
                self.assertIn(episode["captures"][0]["lens"], info["observations"]["1"]["cameras"])

    def test_exposure_matches_frozen_appearance_and_budget(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            optics = root / "optics"
            optics.mkdir()
            raw = optics / "frame.png"
            rgb = np.zeros((480, 640, 3), dtype=np.uint8)
            rgb[:, :320] = 100
            Image.fromarray(rgb).save(raw)
            (root / raw.name).write_bytes(raw.read_bytes())
            lens = dict(name="head", K=[480., 480., 319.5, 239.5])
            appearance = dict(visual_profile="s26-print-v4")
            cap = dict(file=raw.name, tick=1, lens=lens)
            ep = dict(key="S26", samples=3, observation_backend="cycles", captures=[cap], **appearance)
            receipt = dict(tick=1, lens=lens, samples=3, sha256=sha256(raw.read_bytes()).hexdigest(),
                           max_projection_error_px=.0001, **appearance)
            (optics / "frames.json").write_text(json.dumps(dict(key="S26", samples=3, **appearance)))
            raw.with_suffix(".json").write_text(json.dumps(receipt))
            np.testing.assert_array_equal(check_exposure(receipt, raw, 1, lens, 3, appearance), rgb)
            self.assertEqual(capture_checks(root, ep)["frames"], 1)
            for change in (dict(samples=12), dict(visual_profile="s26-print-v1")):
                with self.assertRaises(ValueError):
                    capture_checks(root, ep | change)
            for change in (dict(samples=12), dict(visual_profile="s26-print-v1"), dict(tick=2),
                           dict(lens=dict(lens, name="wrist")), dict(max_projection_error_px=-.1)):
                bad = receipt | change
                with self.assertRaises(RuntimeError):
                    check_exposure(bad, raw, 1, lens, 3, appearance)
                raw.with_suffix(".json").write_text(json.dumps(bad))
                with self.assertRaises(ValueError):
                    capture_checks(root, ep)


if __name__ == "__main__":
    unittest.main()
