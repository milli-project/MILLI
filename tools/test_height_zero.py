"""Clock and intervention controls for the S15 zero diagnostic."""

import json
import os
import unittest
from pathlib import Path

import numpy as np

from engine.milli_scientific.evidence import Trace
from tools.probe_height_zero import observations, shift_press


def witness(count):
    units = {
        "zeroA": "mm",
        "zeroB": "mm",
        "up": "N",
        "down": "N",
        "land15": "N",
        "edge15": "mm",
        "deflection": "mm",
        "high": "mm",
        "pads": "bit",
        "speed": "mm/s",
    }
    rows = np.zeros((850, len(units)))
    rows[2 : 2 + count, :4] = (0.88, 0.88, 0.06, 0.06)
    rows[411:427, :4] = (0.88, 0.88, 0.06, 0.06)
    rows[-400:, 4:8] = (0.08, 0.31, 0.05, 15)
    return Trace(units, np.full(len(rows), 500000), rows, endpoint=rows[-1].copy())


class HeightZero(unittest.TestCase):
    def test_commands_preserve_release_and_endpoint(self):
        controls = np.random.default_rng(7).normal(size=(2353, 8))
        snapshot = controls.copy()
        np.testing.assert_array_equal(shift_press(controls, 0), controls)
        for delay in (639, 640, 641):
            result = shift_press(controls, delay)
            np.testing.assert_array_equal(result[:498], controls[:498])
            np.testing.assert_array_equal(result[551:], controls[551:])
            np.testing.assert_array_equal(result[:, 7], controls[:, 7])
            np.testing.assert_allclose(
                result[530, :7],
                controls[514, :7]
                + abs(640 - delay)
                / 40.0
                * (controls[514 + np.sign(640 - delay), :7] - controls[514, :7]),
            )
        np.testing.assert_array_equal(controls, snapshot)

    def test_physics_intervals_and_sample_timestamps(self):
        for n in (199, 200, 201):
            measured = observations(witness(n))
            self.assertEqual(measured["pressed_samples"], n)
            self.assertEqual(measured["integrated_ms"], 0.5 * n)
            self.assertEqual(measured["first_to_last_ms"], 0.5 * (n - 1))
            self.assertEqual(measured["last_seat_integrated_ms"], 200.0)
            self.assertEqual(measured["other_pressed_runs"], [16])

    def test_force_threshold_breaks_the_press(self):
        data = witness(201)
        data.samples[102, data.index["up"]] = 0.05
        result = observations(data)
        self.assertEqual(result["pressed_samples"], 100)
        self.assertEqual(result["other_pressed_runs"], [100, 16])
        data.dt_ns[0] = 250000
        with self.assertRaisesRegex(ValueError, "2 kHz"):
            observations(data)


@unittest.skipUnless(os.getenv("S15_ZERO_ROOT"), "set S15_ZERO_ROOT for the archived paired experiments")
class HeightArchives(unittest.TestCase):
    def test_only_the_decision_and_timing_fields_change(self):
        root = Path(os.environ["S15_ZERO_ROOT"])
        verdicts = {}
        for version in ("before", "after"):
            rows = json.loads((root / (version + ".json")).read_bytes())["rows"]
            verdicts[version] = {row["case"]: row for row in rows}
        for case, count in (("original", 840), ("short", 199), ("edge", 200), ("long", 201)):
            with self.subTest(case=case):
                old, new = (verdicts[name][case] for name in ("before", "after"))
                self.assertEqual(old["contact"], new["contact"])
                self.assertEqual(new["contact"]["pressed_samples"], count)
                self.assertEqual(old["strict"], count >= 200)
                self.assertEqual(new["strict"], count >= 201)
                self.assertEqual(old["zeroed"], new["zeroed"])
                self.assertEqual(new["strict"], new["zeroed"])
                self.assertEqual(new["failures"], [] if new["strict"] else ["zero"])
                self.assertEqual(new["last_seat_reported_ms"], new["contact"]["last_seat_integrated_ms"])
                self.assertEqual(old["last_seat_reported_ms"], new["last_seat_reported_ms"] + 0.5)
                if case == "edge":
                    self.assertEqual(old["zero_reference_mm"], old["first_sample_after_press"]["dial_mm"])
                    self.assertEqual(old["first_sample_after_press"]["up"], 0.0)
                    self.assertEqual(old["first_sample_after_press"]["down"], 0.0)
                    self.assertIsNone(new["zero_reference_mm"])
                folders = []
                for version, row in (("before", old), ("after", new)):
                    (folder,) = (root / version / case).glob("S15-*")
                    ep = json.loads((folder / "episode.json").read_bytes())
                    self.assertEqual(ep["action_hash"], row["actions"])
                    self.assertEqual(ep["state_hash"], row["states"])
                    self.assertEqual(
                        ep["evaluation"].get("timing_revision"),
                        None if version == "before" else "s15-clock-v2",
                    )
                    folders.append(folder)
                for file in ("episode.npz", "measure.npz", "dense.npz"):
                    with np.load(folders[0] / file) as a, np.load(folders[1] / file) as b:
                        self.assertEqual(a.files, b.files)
                        for field in a.files:
                            x, y = a[field], b[field]
                            self.assertEqual(x.dtype, y.dtype)
                            self.assertTrue(np.array_equal(x, y), f"{file}/{field}")


if __name__ == "__main__":
    unittest.main()
