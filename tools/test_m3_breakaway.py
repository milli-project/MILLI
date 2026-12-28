"""Witness, trajectory, and public actuator guards for the M3 undo reference."""

import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

import milli_sim
from tools.m3_loads import grip_record, run_name, timeline
from tools.m3_undo_reference import public_actions, run
from tools.study_m3_breakaway import measure, segment


class BreakawayTests(unittest.TestCase):
    def test_relief_changes_only_initial_finger_setpoints(self):
        with milli_sim.session():
            from fastener.baseline import plan

            for trial in (0, 2, 3, 4):
                with self.subTest(trial=trial):
                    _, entry, strokes = segment(trial)
                    self.assertEqual(len(entry), 1380)
                    self.assertEqual(len(strokes["smooth"]), 1600)
                    # Segment also checks equality of the initial condition,
                    # all arm targets, and all targets outside this stroke.
                    change = strokes["relieved"] - strokes["smooth"]
                    np.testing.assert_array_equal(change[:, 6], change[:, 7])
                    np.testing.assert_array_equal(change[:, 7], change[::-1, 7])
                    self.assertGreaterEqual(change[:, 7].min(), 0.0)
                    self.assertAlmostEqual(change[:, 7].max(), 0.000180)
                    # The 180 ms quintic transition should add under 2 mm/s.
                    self.assertLess(
                        np.max(np.abs(np.diff(np.r_[0.0, change[:, 7], 0.0]))) * 1000,
                        0.002,
                    )
                    _, u, _ = plan(trial, "undo", "relieved")
                    public = public_actions(u)
                    np.testing.assert_array_equal(public[:, :6], u[:, :6])
                    np.testing.assert_array_equal(public[:, 6] * 0.5, u[:, 6])
            with self.assertRaisesRegex(ValueError, "undo"):
                plan(0, "drive", "relieved")

    def test_archive_names_and_bad_variants(self):
        desc = {"trial": 0, "mode": "undo"}
        self.assertEqual(run_name(desc), "0-undo")
        self.assertEqual(run_name(dict(desc, variant="smooth")), "0-undo-smooth")
        self.assertEqual(run_name(dict(desc, variant="relieved")), "0-undo-relieved")
        with self.assertRaises(ValueError):
            run_name(dict(desc, variant="novel"))
        with self.assertRaises(ValueError):
            run_name(dict(desc, variant="relieved", mode="store"))

    def test_exact_limit_and_adjacent_contact_pairs(self):
        r = np.zeros((8, 64))
        r[:, 0] = np.arange(len(r)) * 0.000125
        r[0, 37], r[1, 38], r[2, 39] = 100.0, 101.0, 105.0
        r[3, 40], r[4, 45], r[6, 46], r[7, 47] = 110.0, 100.0, 104.0, 111.0
        data = grip_record(r, 0.000125)
        self.assertEqual(data["pair"], "jaw2_key")
        self.assertEqual(data["incidents"], 3)
        self.assertEqual(data["duration_ms"], 0.625)
        self.assertEqual(data["peak_step"], 2)
        self.assertEqual(data["peak_um"], 105.0)
        self.assertEqual(timeline(r, "undo", 8)["jaw_um"][0][2], 105.0)
        # The breakaway stroke isolates only the two key contacts.
        self.assertEqual(measure(r, 8)["over_limit_ms"], 0.25)
        r[1, 19] = 1.0
        with self.assertRaises(ValueError):
            measure(r, 8)

    def test_public_replay_and_no_partial_credit(self):
        with TemporaryDirectory() as temp, redirect_stdout(StringIO()):
            out = Path(temp) / "public"
            result = run(out, 0, "relieved", limit_ms=4)
            self.assertEqual(result["public_report"]["ticks"], 32)
            self.assertFalse(result["complete"])
            self.assertFalse(result["public_report"]["strict"])
            self.assertEqual(np.load(out / "actions.npy").shape, (4, 7))
        with self.assertRaises(ValueError):
            public_actions(np.arange(8).reshape(1, 8))


if __name__ == "__main__":
    unittest.main()
