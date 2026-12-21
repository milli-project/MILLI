"""Regression checks for study generation, matching, summaries and connector clearance."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest

from engine.milli_robots import available
from milli_eval.cli import entry, worker_args
from milli_sim import environment
from tools.benchmark_controls import classify, references
from tools.benchmark_matrix import jobs, report
from tools.benchmark_pairs import paired, summarize
from tools.benchmark_study import plan


def sample(level, score=10., success="FAIL"):
    return dict(row=dict(episode_id=level, score_status="scored", budget="full-budget",
                         robot="ac", method="example", steps=10),
                launch=dict(options=dict(difficulty=level, language="zh", hz=20)),
                layout=dict(seed=2, attempt=1, placement=dict(x=0), difficulty=dict(level=level)),
                score=dict(functional=success, episode_score=score, gates=dict(safety="PASS")))


class Studies(unittest.TestCase):
    def test_fault_controls_require_a_valid_reference_and_distinct_actions(self):
        refs = references()
        self.assertEqual(len(refs), 19)
        self.assertEqual(sum(len(faults) for _, _, faults in refs.values()), 28)
        baseline = dict(task="lens", condition="normal", matched=False, verified=True, action_sha256="a")
        fault = dict(baseline, condition="unlocked", matched=True, action_sha256="b")
        result = classify([baseline, fault])
        self.assertEqual(result["validated"], 0)
        self.assertEqual(result["statuses"], {"reference_fail": 1, "inconclusive": 1})
        baseline["matched"] = True
        self.assertEqual(classify([baseline, fault])["validated"], 2)
        fault["action_sha256"] = "a"
        self.assertEqual(classify([baseline, fault])["statuses"]["duplicate_actions"], 1)
        fault["verified"] = False
        self.assertEqual(classify([baseline, fault])["statuses"]["audit_error"], 1)

    def test_plans_reach_the_expected_workers(self):
        for suite, size in (("coverage", 63), ("transfer", 390), ("fit", 75), ("language", 126)):
            doc = plan(suite, [0, 11])
            self.assertEqual(len(doc["cases"]), size * 2)
            ids = set()
            for row in doc["cases"]:
                opts = dict(doc["defaults"], **row)
                kind, label = opts.pop("track"), opts.pop("variant", "default")
                prefix = label + "-" + opts["arm"] + "-"
                job = entry(kind, opts, prefix=prefix, variant=label)
                self.assertNotIn(job["episode_id"], ids)
                ids.add(job["episode_id"])
                self.assertIn("--capture-states", worker_args(kind, opts, Path("output")))
        self.assertEqual(len(plan("coverage", [2], available())["cases"]), 435)
        self.assertEqual(len(plan("transfer", [0], ["ac", "panda"])["cases"]), 68)
        self.assertEqual(len(list(jobs(None, None, [0], ["joint"]))), 435)

    def test_invalid_or_empty_selection(self):
        for args in [("fit", [0], ["piper"]), ("coverage", [1, 1]), ("transfer", [0], ["ac"]),
                     ("fit", [0], ["ac"], ["lens"]), ("coverage", [-1]),
                     ("coverage", [0], ["ac"], ["lens", "lens"])]:
            with self.assertRaises(ValueError):
                plan(*args)
        with self.assertRaises(ValueError):
            plan("coverage", [0], frames=0)

    def test_paired_metrics_and_exclusions(self):
        key = ("m3-drive", "ac", "random", 2, 1, None)
        left = {key: sample("nominal")}
        right = {key: sample("hard", 27., "PASS")}
        pairs = paired(left, right, "difficulty")
        self.assertEqual(pairs[0]["delta_score"], 17.)
        self.assertEqual(pairs[0]["delta_success"], 1)
        self.assertIsNone(summarize(pairs)["score"]["ci95"])
        for section, field in (("layout", "attempt"), ("row", "method"), ("launch", "release")):
            changed = deepcopy(right)
            changed[key][section][field] = "different"
            self.assertEqual(paired(left, changed, "difficulty")[0]["status"], "mismatch")
        self.assertEqual(paired(left, {}, "difficulty")[0]["status"], "missing_candidate")
        right[key]["score"]["functional"] = "UNKNOWN"
        result = summarize(paired(left, right, "difficulty"))
        self.assertIsNone(result["success"]["mean_delta"])
        self.assertEqual(result["success"]["missing"], 1)

    def test_confidence_interval_needs_balanced_complete_seeds(self):
        rows = [dict(seed=i, task="m3-drive", robot="ac", repeat=1, track="random",
                     status="matched", budget="full-budget", delta_score=i, delta_success=0, delta_safety=0)
                for i in range(10)]
        result = summarize(rows)
        self.assertEqual(result, summarize(rows[::-1]))
        self.assertIsNotNone(result["score"]["ci95"])
        self.assertIsNone(summarize(rows + [dict(rows[0], task="lens")])["score"]["ci95"])
        self.assertIsNone(summarize(rows + [dict(task="lens", status="unscored")])["score"]["ci95"])
        self.assertIsNone(summarize([dict(r, budget="diagnostic") for r in rows])["score"]["ci95"])

    def test_macro_averages_tasks_equally_and_requires_complete_data(self):
        rows = [dict(seed=i, task=name, robot=robot, repeat=1, track="life", status="matched",
                     budget="full-budget", delta_score=x, delta_success=0, delta_safety=0)
                for i in range(10) for name, robot, x in
                [("lens", "ac", 0), ("lens", "panda", 0), ("keycap", "ac", 6)]]
        score = summarize(rows)["score"]
        self.assertEqual(score["mean_delta"], 2.)
        self.assertEqual(score["task_macro_delta"], 3.)
        self.assertEqual(score["task_macro_ci95"], [3., 3.])
        rows[0]["delta_score"] = None
        self.assertIsNone(summarize(rows)["score"]["task_macro_delta"])

    def test_robot_pairing_keeps_scene_and_reports_check_transitions(self):
        key = ("lens", "default", "life", 2, 1, None)
        a, b = sample("nominal"), sample("nominal")
        a["score"]["checks"] = {"latched": {"status": "FAIL"}}
        b["score"]["checks"] = {"latched": {"status": "PASS"}}
        b["row"]["robot"] = "panda"
        b["layout"].update(arm="panda", model_sha="panda-model")
        result = paired({key: a}, {key: b}, "robot")[0]
        self.assertEqual(result["status"], "matched")
        self.assertIn("FAIL → PASS", result["check_changes"])
        b["layout"]["placement"]["x"] += 1
        self.assertEqual(paired({key: a}, {key: b}, "robot")[0]["status"], "mismatch")

    def test_matrix_distinguishes_unavailable_and_untested(self):
        with tempfile.TemporaryDirectory() as folder:
            out = Path(folder)
            r = dict(task="lens", domain="everyday", robot="ac", command="joint", seed=0,
                     seconds=.1, error="bad <script> & error")
            report([r], dict(seeds=[0], commands=["joint"], utc="now", mujoco="test"), out)
            html = (out/"index.html").read_text()
            self.assertIn("bad &lt;script&gt;", html)
            self.assertIn("<td>○</td>", html)
            self.assertIn("<td>—</td>", html)

    def test_connector_clearance_regression(self):
        for case in ("base/01-ac-n00", 2):
            with self.subTest(case=case), environment(case, observation="proprio", horizon=2) as (_, env):
                obs, _ = env.reset(seed=None if isinstance(case, str) else 0)
                self.assertTrue(env.observation_space.contains(obs))


if __name__ == "__main__":
    unittest.main()
