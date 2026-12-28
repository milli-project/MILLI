"""A changed physical path cannot qualify for a paired pixel comparison."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from tools.test_scientific_frames import fixture
from tools.scientific_revisions import compare, compare_rgb


class RepeatTrial(unittest.TestCase):
    def test_absolute_color_difference_never_wraps(self):
        a = np.array([[[1, 2, 255], [1, 0, 9]]], dtype=np.uint8)
        stats = compare_rgb(a, np.array([[[1, 3, 0], [1, 0, 9]]], dtype=np.uint8))
        self.assertEqual(stats, dict(shape=[1, 2, 3], changed_channels=2,
                                     changed_pixels=1, peak=255, abs_sum=256))
        with self.assertRaises(ValueError):
            compare_rgb(a, a[:, :, 0])

    def test_require_compatible_states_and_settings(self):
        with TemporaryDirectory() as tmp:
            def batch(name):
                path = Path(tmp)/name
                cam = fixture(path, [0, 1, 1], "cycles")
                cam.update(robot="panda", seed=0, samples=12, visual_profile="reference",
                           measurement=dict(value=.1, unit="mm", label="x", upper_inclusive=.5),
                           model="shaft", reset="start", states="history", status="passed")
                report = dict(rows=[dict(cell="S04", cycles=cam)], seed=0, samples=12, profile="reference")
                (path/"audit.json").write_text(json.dumps(report))
                return path/"audit.json", path
            a, b = batch("a"), batch("b")
            self.assertEqual(compare(a, b)["summary"]["paired_rgb"], 2)
            value = json.loads(b[0].read_bytes())
            for key in ("model", "states", "reset"):
                entry = value["rows"][0]["cycles"]
                old, entry[key] = entry[key], "different"
                b[0].write_text(json.dumps(value))
                self.assertEqual(compare(a, b)["summary"]["skipped_rgb_after"], 2)
                entry[key] = old
            value["samples"] = 6
            b[0].write_text(json.dumps(value))
            with self.assertRaisesRegex(ValueError, "settings"):
                compare(a, b)
