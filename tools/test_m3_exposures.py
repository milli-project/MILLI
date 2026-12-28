"""Event selection, timing near command boundaries and native state recovery."""
from contextlib import redirect_stdout
import io
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

import milli_sim
from tools.check_m3_process import evidence
from engine.visual_profile import revision
from tools.m3_exposures import BASIC_EVENTS, GRIP_EVENTS, events, finger_contacts, grip_events, recover
from tools.m3_loads import raw
from tools.realism_archive import check_grip_events


class M3FrameTests(unittest.TestCase):
    def test_picture_archive_detects_changed_force_or_peak(self):
        frame = {"step": 7, "labels": ["grip_overlap"], "grip_overlap_um": 92.,
                 "finger_key_N": [3., 0.], "contacts": [
                     {"finger": 1, "normal_N": 2., "overlap_um": 92.},
                     {"finger": 1, "normal_N": 1., "overlap_um": 38.}]}
        physics = {"grip": {"peak_um": 92., "peak_step": 7}}
        check_grip_events({"frames": [frame]}, physics)
        with self.assertRaisesRegex(ValueError, "peak grip"):
            check_grip_events({"frames": [{**frame, "step": 6}]}, physics)
        with self.assertRaisesRegex(ValueError, "grip force"):
            check_grip_events({"frames": [{**frame, "finger_key_N": [2., 0.]}]}, physics)

    def test_real_handoff_finger_contacts_match_the_witness(self):
        with TemporaryDirectory() as tmp, milli_sim.session():
            from fastener.sensing import model
            folder = Path(tmp)/"handoff"
            with redirect_stdout(io.StringIO()):
                report = evidence(folder, 0, "undo", 2)
            self.assertEqual(report["variant"], "relieved")
            m, d = model(0)
            with np.load(folder/"intervals.npz") as packet:
                frames = dict(packet)
            trace = np.load(folder/"substeps.npy")
            recover(m, d, frames, trace, 7, 8)
            points = finger_contacts(m, d, trace[7])
            self.assertEqual({c["finger"] for c in points}, {1, 2})
            self.assertGreater(sum(c["normal_N"] for c in points), 1.)
            trace[7, 11] += .01
            with self.assertRaises(AssertionError):
                finger_contacts(m, d, trace[7])

    def test_undo_first_stroke_finger_force_and_global_overlap(self):
        r = np.zeros((9, 64))
        r[:, 2] = -np.array([0., 0., .01, .11, .24, .33, .49, .51, 1.])
        r[:, 10] = [20., 0., .8, 6., 1., .2, .3, .1, 30.]
        r[:, 11] = [0., 0., 0., 4., .2, 7., 3., 1., .3]
        r[5, 38], r[6, 42], r[7, 39] = 80., 180., 86.
        self.assertEqual(events(r, "undo")[5], ["turn_0.25", "breakaway_grip"])
        self.assertEqual(events(r, "undo")[7], ["grip_overlap"])
        self.assertNotIn(7, events(r, "undo", grip=False))
        self.assertNotIn(7, events(r, "drive"))
        r[5, 39] = 91.
        self.assertEqual(events(r, "undo")[5], ["turn_0.25", "grip_overlap", "breakaway_grip"])
        self.assertNotIn("breakaway_grip", events(r[:6], "undo")[5])

    def test_explicit_capture_schema_and_archived_photos(self):
        meta = {"mode": "undo"}
        old = {"visual_profile": "visual-v3-reference"}
        self.assertFalse(grip_events(old, meta))
        with self.assertRaises(ValueError):
            grip_events(old, {"mode": "undo", "variant": "relieved"})
        current = {"visual_profile": revision("reference", None, cell="04")}
        self.assertFalse(grip_events(current, {"mode": "store"}))
        with self.assertRaises(ValueError):
            grip_events(current, meta)
        self.assertTrue(grip_events({**current, "event_schema": GRIP_EVENTS}, meta))
        self.assertFalse(grip_events({**current, "event_schema": BASIC_EVENTS}, meta))
        for unknown in ("visual-v4-reference", "visual-v3-reference-s43"):
            with self.assertRaises(ValueError):
                grip_events({"visual_profile": unknown}, meta)

    def test_directions_and_coinciding_events(self):
        trace = np.zeros((7, 64))
        trace[:, 2] = np.array([0., -.25, -.28, .01, -6., -6.25, -6.5]) + 11
        trace[5, 8] = -2.
        trace[2, 8] = 1.
        trace[0, 17] = 3.
        self.assertEqual(events(trace, "undo"), {
            0: ["initial", "seat"], 1: ["turn_0.25"], 5: ["turn_6.25", "torque"], 6: ["last"]
        })
        self.assertNotIn(1, events(trace, "drive"))
        trace[-1, 22] = 1.
        self.assertEqual(events(trace, "store"), {0: ["initial", "jaw"], 6: ["rack", "last"]})

    def test_replay_before_and_after_checkpoints(self):
        with TemporaryDirectory() as tmp, milli_sim.session():
            from fastener.sensing import model
            dest = Path(tmp)/"archive"
            with redirect_stdout(io.StringIO()):
                report = evidence(dest, 0, "drive", 23)
            self.assertEqual(report["variant"], "smooth")
            self.assertFalse(report["complete"])
            with self.assertRaisesRegex(ValueError, "Incomplete"):
                raw(dest)
            m, d = model(0)
            with np.load(dest/"intervals.npz") as a:
                archive = dict(a)
            trace = np.load(dest/"substeps.npy")
            for point in (0, 1, 7, 8, 159, 160, 183):
                pose = recover(m, d, archive, trace, point, 8)
                self.assertAlmostEqual(pose[0]-archive["initial"][0], point/8000, places=10)
                np.testing.assert_array_equal(pose[43:51], archive["commands"][point//8])
            with self.assertRaises(ValueError):
                recover(m, d, archive, trace, len(trace), 8)
            trace[175, 9] += .1
            with self.assertRaises(AssertionError):
                recover(m, d, archive, trace, 160, 8)
