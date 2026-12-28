"""Checks for the isolated second-cell insertion rig, separate from leaderboard rules."""

import json
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim
from tools.check_battery_insertion import (
    CASES,
    FINAL_MS,
    FORCE_FLOOR,
    HALF_MM,
    SPRING_MM,
    TRACE_COLUMNS,
    apply_load,
    failures,
    probe,
    setting,
    setup,
    target,
)

EVIDENCE = Path(__file__).resolve().parents[1] / "docs/realism/battery-insertion.jsonl"


class LoadingPath(unittest.TestCase):
    def test_reversal_preserves_commanded_centre(self):
        plan = setting("guided", 4)
        for t in (0, 210, 405, 510, 680):
            point, axis = target(t, plan)
            flipped, other = target(t, setting("reversed", 4))
            np.testing.assert_allclose(point, flipped)
            np.testing.assert_allclose(axis, -other)
            self.assertAlmostEqual(np.linalg.norm(axis), 1.0)
        self.assertAlmostEqual((point - HALF_MM * axis)[0], -SPRING_MM - plan.stroke_mm)
        self.assertAlmostEqual(axis[2], 0.0)
        self.assertGreater(target(0, plan)[1][2], 0.3)

    def test_free_model_and_release(self):
        with milli_sim.session():
            for slot in (-1, 1):
                plan = setting("guided", 13)
                scene, m, d, origin, frame = setup(13, plan, slot, 500)
                self.assertEqual(np.sum(m.jnt_type == mj.mjtJoint.mjJNT_FREE), 3)
                self.assertEqual(m.neq, 0)
                status = scene.measure(m, d, 0.0)
                self.assertEqual(status["seated_cells"], [2, None] if slot == 1 else [None, 2])
                target_body = scene.cells[0]
                initial = d.qpos.copy()
                for t in (0, 250, 480, 710):
                    apply_load(m, d, target_body, origin, frame, t, plan)
                    self.assertLessEqual(np.linalg.norm(d.xfrc_applied[target_body, :3]), 1.25 + 1e-12)
                    self.assertLessEqual(np.linalg.norm(d.xfrc_applied[target_body, 3:]), 0.018 + 1e-12)
                    self.assertEqual(
                        np.flatnonzero(np.any(d.xfrc_applied, axis=1)).tolist(), [target_body]
                    )
                apply_load(m, d, target_body, origin, frame, plan.release_ms, plan)
                self.assertFalse(d.xfrc_applied.any())
                np.testing.assert_array_equal(d.qpos, initial)

    def test_no_masking_by_partial_checks(self):
        good = [300.0, 500.0, 0.0, 0.0, None, None]
        self.assertEqual(failures(good, 400, 400, 400, 400), [])
        self.assertEqual(failures(good, 400, 399, 400, 400), ["seat"])
        self.assertEqual(failures(good, 399, 400, 400, 400), ["pressure"])
        self.assertEqual(failures(good, 400, 400, 399, 400), ["rest"])
        self.assertIn("spring_first", failures([500.0, 300.0, *good[2:]], 400, 400, 400, 400))

    def test_live_insertion_and_reversed_control(self):
        trace = []
        with milli_sim.session():
            good = probe(4, "guided", trace=trace.append)
            reverse = probe(13, "reversed")
            short = probe(4, "short")
        self.assertEqual(len(trace), 2140)
        self.assertEqual(len(trace[0]), len(TRACE_COLUMNS))
        values = np.array([row[4:] for row in trace])
        np.testing.assert_allclose(values[:, 0], np.arange(len(trace)) * 0.5)
        self.assertFalse(values[values[:, 0] >= 750, 5].any())
        np.testing.assert_allclose(np.max(values[:, -6:], axis=0), good["peak_N"])
        np.testing.assert_allclose(np.min(values[-400:, -6:], axis=0), good["final_min_N"])
        self.assertTrue(good["accepted"])
        self.assertLess(good["first_ms"][0], good["first_ms"][1])
        self.assertGreater(min(good["final_min_N"][:4]), FORCE_FLOOR)
        self.assertFalse(reverse["accepted"])
        self.assertIn("reversed_pair", reverse["failed"])
        self.assertGreater(min(reverse["final_min_N"][4:]), FORCE_FLOOR)
        self.assertLess(abs(good["travel_mm"] - reverse["travel_mm"]), 0.05)
        self.assertFalse(short["accepted"])
        self.assertIn("seat", short["failed"])
        self.assertEqual(good["lifted"], 0)


class InsertionEvidence(unittest.TestCase):
    def test_paired_survey(self):
        rows = [json.loads(s) for s in EVIDENCE.read_text().splitlines()]
        seeds = (4, 13, 0, 1, 2, 3, 8, 9)
        primary = {(seed, k, 500, (-1 if seed % 2 else 1)) for seed in seeds for k in CASES}
        mirrors = {
            (seed, k, 500, (1 if seed % 2 else -1))
            for seed in seeds
            for k in ("nominal_gap", "marginal")
        }
        refined = {
            (seed, k, step, (-1 if seed % 2 else 1))
            for seed in (4, 13)
            for k in CASES
            for step in (250, 125)
        }
        regular = {(*key, key[2]) for key in primary | mirrors | refined}
        held = {(*key, 500) for key in refined if key[1] in ("guided", "nominal_gap")}
        found = {(r["seed"], r["case"], r["step_us"], r["slot"], r["command_us"]) for r in rows}
        self.assertEqual(found, regular | held)
        self.assertEqual(len(found), len(rows))
        for r in rows:
            with self.subTest(seed=r["seed"], case=r["case"], step=r["step_us"], slot=r["slot"]):
                self.assertEqual(r["lifted"], 0)
                self.assertLessEqual(r["peak_applied_N"], 1.25 + 1e-12)
                self.assertLessEqual(r["peak_moment_Nm"], 0.018 + 1e-12)
                self.assertEqual(min(r["final_min_N"][:4]) > FORCE_FLOOR, r["loaded_ms"] == FINAL_MS)
                self.assertEqual(not r["failed"], r["accepted"])
                self.assertEqual(r["plan"], vars(setting(r["case"], r["seed"])))
                self.assertTrue(
                    all(t is None or 0 <= t < r["plan"]["release_ms"] + 320 for t in r["first_ms"])
                )
        jams = [r for r in rows if r["loaded_ms"] == FINAL_MS and r["seated_ms"] == 0.0]
        self.assertTrue(jams)
        self.assertTrue(all(r["center_mm"][2] > 10.0 and not r["accepted"] for r in jams))
