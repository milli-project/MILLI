"""A paired vision audit must fail closed on missing cases or changed inputs."""

import tempfile
import unittest
from hashlib import sha256
from pathlib import Path

from PIL import Image

from tools.workshop_vision_study import compare, load_track, verify_images


class VisionStudyTests(unittest.TestCase):
    def test_receipts_cover_pixel_bytes_and_exposure_clock(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dest = root / "recover/hard/2/rgb"
            dest.mkdir(parents=True)
            frame = Image.new("RGB", (640, 480), "navy")
            frame.save(dest / "head-0.png")
            receipt = {
                "tick": 0,
                "exposure_tick": 0,
                "camera": "head",
                "rgb_sha256": sha256(frame.tobytes()).hexdigest(),
            }
            episode = {"steps": 12, "metrics": {"success": False}, "rgb_reads": [receipt]}
            key = "recover", "hard", 2
            self.assertEqual(verify_images(root, key, episode), {"head-0.png": receipt["rgb_sha256"]})
            receipt["exposure_tick"] = 1
            with self.assertRaisesRegex(ValueError, "Invalid exposure"):
                verify_images(root, key, episode)
            receipt["exposure_tick"] = 0
            frame.putpixel((50, 20), (255, 0, 0))
            frame.save(dest / "head-0.png")
            with self.assertRaisesRegex(ValueError, "Changed pixels"):
                verify_images(root, key, episode)

    def test_controls_and_eager_rollouts_must_match(self):
        with self.assertRaisesRegex(ValueError, "Missing"):
            load_track([], "native")
        key = ("inspect", "hard", 2)
        case = {
            "model_sha": "m",
            "steps": 10,
            "action_sha256": "a",
            "metrics_sha256": "q",
            "rgb_sha256": {"head-0.png": "h"},
        }
        tracks = {k: {key: dict(case)} for k in ("native", "original", "adapted", "eager")}
        self.assertEqual(compare(tracks), 1)
        for branch, field, changed in (
            ("native", "model_sha", "x"),
            ("eager", "steps", 11),
            ("eager", "action_sha256", "b"),
            ("eager", "metrics_sha256", "s"),
            ("original", "rgb_sha256", {"head-0.png": "g"}),
        ):
            with self.subTest(branch=branch, field=field), self.assertRaises(ValueError):
                compare(dict(tracks, **{branch: {key: dict(case, **{field: changed})}}))


if __name__ == "__main__":
    unittest.main()
