"""Control ancestry, contact location and task failure checks for the second press."""

import json
import unittest
from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

import milli_sim
from tools import study_lint_filter as bench
from tools import study_lint_press as press


class LintPress(unittest.TestCase):
    def test_commands_branch_only_after_the_shallow_release(self):
        with (
            milli_sim.session(),
            closing(bench.study_case("normal").open("proprio", "joint", hz=bench.HZ)) as env,
        ):
            env.prepare(37)
            qpos = env.d.qpos.copy()
            baseline, labels = bench.plan_for(env, "shallow")
            u, phases = press.plan_for(env, "press")
            i, j = (phases.tolist().index(name) for name in ("park", "repress"))
            self.assertEqual(i, len(baseline))
            np.testing.assert_array_equal(labels, phases[:i])
            np.testing.assert_array_equal(baseline, u[:i])
            unparked, _ = press.plan_for(env, "unparked")
            np.testing.assert_array_equal(unparked[:, -7:], u[:, -7:])
            self.assertGreater(np.max(np.abs(unparked[:, :7] - u[:, :7])), 0.1)
            for case in ("hover", "graze"):
                plan, _ = press.plan_for(env, case)
                np.testing.assert_array_equal(plan[:j], u[:j])
                self.assertFalse(np.array_equal(plan[j:], u[j:]))
            np.testing.assert_array_equal(qpos, env.d.qpos)

    def test_live_crossbar_and_archive(self):
        with TemporaryDirectory() as temp, milli_sim.session():
            out = Path(temp)
            bench.trial(out, 37, "normal")
            before = bench.trial(out, 37, "shallow")
            self.assertFalse(before["latched"])
            result = press.trial(out, out, 37, "press")
            self.assertTrue(result["proof_pass"] and result["shallow_match"])
            self.assertGreater(result["rail_down_N"], 0.1)
            self.assertEqual(result["other_contact_N"], 0.0)
            self.assertEqual(result, press.trial(out, out, 37, "press", True))
            path = out / "37-shallow.json"
            record = json.loads(path.read_text())
            record["sha256"] = ""
            path.write_text(json.dumps(record))
            with self.assertRaisesRegex(ValueError, "corrupt shallow"):
                press.trial(out, out, 37, "press", True)

    def test_released_press_and_counterfactuals(self):
        docs = Path(__file__).resolve().parents[1] / "docs/realism/studies"

        def read(stem):
            rows = [json.loads(s) for s in (docs / f"{stem}.jsonl").read_text().splitlines()]
            table = {(r["seed"], r["case"]): r for r in rows}
            self.assertEqual(len(rows), len(table))
            return table

        first, second = read("lint-filter"), read("lint-press")
        for seed in bench.SEEDS:
            baseline = first[seed, "shallow"]
            good = second[seed, "press"]
            for case in press.CASES:
                row = second[seed, case]
                self.assertTrue(row["shallow_match"])
                self.assertEqual(row["shallow_samples_sha256"], baseline["samples_sha256"])
                self.assertEqual(row["shallow_end_mm"], baseline["final_mm"])
                if case == "unparked":
                    self.assertFalse(row["geometry_valid"] or row["strict"] or row["proof_pass"])
                    self.assertEqual(row["first_violation"]["reason"], "robot_self_contact")
                    self.assertGreater(row["self_contact_ms"], 0.0)
                    continue
                self.assertTrue(row["released"] and row["geometry_valid"])
                self.assertEqual(row["self_contact_ms"], 0.0)
                self.assertEqual(row["direct_latch_N"], 0.0)
                self.assertEqual(row["guard_N"], 0.0)
                self.assertEqual(row["other_contact_N"], 0.0)
                self.assertEqual(row["strict"], case in ("press", "broken"))
                self.assertEqual(row["proof_pass"], case == "press")
                if case == "hover":
                    self.assertEqual(row["rail_down_N"], 0.0)
                    self.assertIsNone(row["rail_centroid_mm"])
                else:
                    x, y, z = row["rail_centroid_mm"]
                    self.assertLess(abs(x), 16.5)
                    self.assertTrue(39.98 < y < 43.0)
                    self.assertAlmostEqual(z, 8.82, delta=0.01)
                    self.assertGreater(row["rail_down_N"], 0.0)
                if case == "graze":
                    self.assertGreater(row["rail_down_mNs"], good["rail_down_mNs"])
                    self.assertFalse(row["latched"])
                if case == "broken":
                    self.assertEqual(row["samples_sha256"], good["samples_sha256"])
                    self.assertEqual(row["supported"], [False, True])


if __name__ == "__main__":
    unittest.main()
