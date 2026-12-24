"""Regression tests for the independent Scientific 1.0 evaluation."""
from copy import deepcopy
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from engine.milli_robots import available
from engine.milli_scientific.workcells.registry import ROBOTS
from milli_eval import domains, protocol_v2, scientific as sci
from milli_eval.common import fingerprint, save
from scorecard.scientific import render


class ScientificPlan(unittest.TestCase):
    def test_public_v4_is_unchanged(self):
        self.assertEqual(protocol_v2.VERSION, "milli-63-v4")
        self.assertEqual(len(protocol_v2.catalog()), 63)
        self.assertEqual(domains.catalog(), protocol_v2.catalog())
        self.assertEqual(protocol_v2.digest(),
                         "a1582965606c83cb424657a666160ff8f9ca6a13de3da3b73ff023e635d6aaa8")
        self.assertEqual(domains.listing()["engineering_pairs"], 156)
        for spec in domains.scientific().values():
            self.assertEqual(spec["default_robot"], ROBOTS[spec["workcell"]])
            self.assertFalse(spec["scorecard"])
            self.assertIn(spec["default_robot"], spec["robots"])
            self.assertEqual(spec["score_protocol"], sci.VERSION)

    def test_everyday_only_robots_cannot_enter_either_lane(self):
        commissioned = {"ac", "dual_piper", "tianji", "piper", "l5", "panda"}
        self.assertEqual(set(domains.scientific_robots()), commissioned)
        self.assertEqual(len(available()), 13)
        public = {r for row in domains.catalog().values() for r in row["robots"]}
        self.assertEqual(public, set(available()))
        for robot in public - commissioned:
            with self.subTest(robot=robot):
                with self.assertRaisesRegex(ValueError, "installation"):
                    domains.require_runnable("S01", robot)
                for paired in (False, True):
                    with self.assertRaisesRegex(ValueError, "unknown robot"):
                        sci.build_plan(["S17"], [robot], paired=paired)

    def test_coverage_and_pairing(self):
        base = sci.build_plan()
        self.assertEqual((len(base["cases"]), len(base["excluded"])), (156, 24))
        self.assertTrue(all(not c["paired"] for c in base["cases"]))
        complete = sci.verify_plan(sci.build_plan(paired=True, seeds=[0, 6]))
        self.assertEqual(len(complete["cases"]), 360)
        self.assertEqual(sum(c["paired"] for c in complete["cases"]), 48)
        self.assertEqual(len({c["id"] for c in complete["cases"]}), 360)
        for c in complete["cases"]:
            self.assertEqual(c["spatial"], c["seed"] != 0)
        with self.assertRaises(ValueError):
            sci.build_plan(["S17"], ["piper"])
        with self.assertRaises(ValueError):
            domains.require_runnable("S17", "piper")
        spec = domains.require_runnable("S19", "tianji")
        plan = sci.build_plan([spec["task"]], ["tianji"], [2], spatial=False)
        self.assertEqual(plan["cases"][0]["key"], "S19")
        self.assertFalse(plan["cases"][0]["spatial"])

    def test_default_reference_plan(self):
        plan = sci.verify_plan(sci.build_plan(defaults=True))
        self.assertEqual(len(plan["cases"]), 30)
        self.assertEqual({c["key"]: c["robot"] for c in plan["cases"]}, ROBOTS)
        with self.assertRaises(ValueError):
            sci.build_plan(defaults=True, paired=True)

    def test_empty_duplicate_and_invalid_inputs(self):
        for args in (dict(tasks=[]), dict(tasks=["S17", "scientific/probe-hook"]),
                     dict(robots=["piper"] * 2), dict(robots=["unknown"]),
                     dict(seeds=[-1]), dict(seeds=[True]), dict(seeds=[2**32]),
                     dict(seeds=[]), dict(seeds=[1, 1]), dict(paired=1), dict(spatial=0)):
            with self.subTest(args=args), self.assertRaises(ValueError):
                sci.build_plan(**args)

    def test_recompute_not_just_rehash(self):
        plan = sci.build_plan(["S01"], ["panda"])
        plan["cases"][0]["paired"] = True
        del plan["plan_sha256"]
        plan["plan_sha256"] = fingerprint(plan)
        with self.assertRaises(ValueError):
            sci.verify_plan(plan)


class ScientificScores(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = sci.build_plan(["S17"], ["dual_piper", "piper"], [0, 1], paired=True)

    def rows(self, mode="certify"):
        return [dict(case, mode=mode, status=status, failures=[] if status == "pass" else ["proof"])
                for case, status in zip(self.plan["cases"], ("pass", "fail", "pass", "pass"))]

    def test_seed_means_are_separate(self):
        tables = sci.aggregate(self.plan, self.rows(), "certify")["tables"]
        self.assertEqual(tables["single"]["coverage"]["score_pct"], 50)
        self.assertEqual(tables["paired"]["coverage"]["score_pct"], 100)
        self.assertEqual([r["score_pct"] for r in tables["single"]["by_robot_seed"]], [100, 0])
        self.assertEqual(tables["single"]["reasons"], {"proof": 1})

    def test_joint_demonstrations_are_not_combined_with_native_scores(self):
        rows = self.rows()
        for row, policy in zip(rows, ["native", "sdk", "joint_reference", "joint_reference"]):
            row["policy"] = policy
        card = sci.aggregate(self.plan, rows, "certify")
        single = card["tables"]["single"]
        self.assertIsNone(single["coverage"]["score_pct"])
        self.assertEqual(single["coverage"]["policy"], "mixed")
        self.assertEqual([x["score_pct"] for x in single["by_policy"]], [100, 0])
        self.assertEqual(card["tables"]["paired"]["coverage"]["policy"], "joint_reference")
        self.assertIn("关节示教", render(card))

    def test_incomplete_rows_never_drop_out(self):
        rows = self.rows()
        rows[1]["status"] = "invalid"
        rows[2]["status"] = "missing"
        card = sci.aggregate(self.plan, rows, "certify")
        self.assertFalse(card["complete"])
        for group in card["tables"].values():
            coverage = group["coverage"]
            self.assertEqual(coverage["planned"], 2)
            self.assertIsNone(coverage["score_pct"])
            self.assertEqual((coverage["lower_pct"], coverage["upper_pct"]), (50, 100))
        with self.assertRaises(ValueError):
            sci.aggregate(self.plan, rows[:-1], "certify")
        with self.assertRaises(ValueError):
            sci.aggregate(self.plan, rows[::-1], "certify")

    def test_inspection_never_awards_points_and_escapes_html(self):
        rows = self.rows("inspect")
        rows[1]["error"] = "<img onerror=alert(1)>"
        card = sci.aggregate(self.plan, rows, "inspect")
        for group in card["tables"].values():
            self.assertIsNone(group["coverage"]["score_pct"])
            self.assertIsNone(group["coverage"]["lower_pct"])
        page = render(card)
        self.assertIn("&lt;img onerror", page)
        self.assertNotIn("<img onerror", page)
        with self.assertRaises(ValueError):
            sci.aggregate(self.plan, rows, "certify")

    def test_duplicate_source_refused_before_replay(self):
        with tempfile.TemporaryDirectory() as folder:
            ep = dict(key="S17", seed=0, identity=dict(robot="dual_piper"))
            for name in ["first", "second"]:
                save(Path(folder) / name / "episode.json", ep)
            with self.assertRaisesRegex(ValueError, "duplicate episode"):
                sci.evaluate(self.plan, folder)


class ScientificVerdict(unittest.TestCase):
    """Unit-test the adapter gates independently of native simulation."""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)
        self.ep = dict(key="S17", seed=0, variant=None, identity=dict(robot="dual_piper",
                       compiled="model", hz=50, dt_ns=500000), observation_backend="mujoco",
                       geometry=dict(valid=True, steps=40), mesh=dict(valid=True),
                       state_hash="state", action_hash="commands", captures=[])
        save(self.path / "episode.json", self.ep)
        primary = domains.design("S17")["spec"]["primary"]
        self.native = dict(key="S17", robot="dual_piper", seed=0, model="model", steps=40,
                           positions="state", action="commands", coherent=True, mesh_hz=2000,
                           exact_fields=13, evaluation=dict(pass_task=True, failures=[]),
                           measurement=dict(primary, value=0.30, within_bound=True))
        for mocker in (patch.object(sci, "_native", return_value=self.native),
                       patch.object(sci, "_evidence", return_value={})):
            mocker.start()
            self.addCleanup(mocker.stop)

    def test_uninstalled_robot_cannot_claim_paired_evidence(self):
        self.ep["identity"]["robot"] = "ur5e"
        self.ep["setup_options"] = {"paired": True}
        save(self.path / "episode.json", self.ep)
        with self.assertRaisesRegex(ValueError, "ineligible robot"):
            sci.review(self.path, "audit")

    def test_primary_and_process_are_independent(self):
        self.assertEqual(sci.review(self.path, "audit")["status"], "pass")
        self.native["measurement"].update(value=0.31, within_bound=False)
        self.assertEqual(sci.review(self.path, "audit")["failures"], ["measurement_out_of_bound"])
        self.native["measurement"].update(value=None, within_bound=None)
        self.assertEqual(sci.review(self.path, "audit")["failures"], ["measurement_missing"])
        self.native["measurement"].update(value=0.12, within_bound=True)
        self.native["evaluation"].update(pass_task=False, failures=["proof"])
        self.assertEqual(sci.review(self.path, "audit")["status"], "fail")

    def test_policy_provenance_and_conflicting_tags(self):
        source = self.path / "live.json"
        result = dict(state="state", action="commands", controller=dict(
            instruction=dict(key="S17", robot="dual_piper"), events=[]))
        save(source, result)
        row = sci.review(self.path)
        self.assertEqual((row["policy"], row["policy_source"]), ("native", "live.json/legacy"))
        result["controller"]["policy"] = "joint_reference"
        save(source, result)
        self.assertEqual(sci.review(self.path)["policy"], "joint_reference")
        result["controller"]["policy"] = "native"
        save(self.path / "controller.json", result)
        with self.assertRaisesRegex(ValueError, "conflicting"):
            sci.review(self.path)
        source.unlink()
        self.assertEqual(sci.review(self.path)["policy"], "native")
        result["state"] = "another_episode"
        save(self.path / "controller.json", result)
        with self.assertRaisesRegex(ValueError, "different episode"):
            sci.review(self.path)

    def test_inconsistent_evidence_rejected(self):
        for edit in (dict(coherent=False), dict(steps=39), dict(positions="wrong"),
                     dict(robot="tianji"), dict(mesh_hz=50), dict(exact_fields=0)):
            before = deepcopy(self.native)
            self.native.update(edit)
            with self.subTest(edit=edit), self.assertRaises(ValueError):
                sci.review(self.path, "audit")
            self.native.update(before)
        self.ep["geometry"]["valid"] = False
        save(self.path / "episode.json", self.ep)
        with self.assertRaises(ValueError):
            sci.review(self.path, "audit")


class ScientificNative(unittest.TestCase):
    def test_single_tick_is_a_certified_failure(self):
        import numpy as np
        from milli_sim import environment
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            with environment(task_id="S17", robot="piper", paired=True, out=path / "runs",
                             observation="proprio", horizon=1) as (_, env):
                first, _ = env.reset(seed=0)
                gap = first["target_gripper"]
                hold = np.column_stack((first["target_q"].reshape(len(gap), -1), gap)).ravel()
                _, reward, passed, truncated, _ = env.step(hold)
                self.assertTrue(truncated and not passed and reward == 0)
            plan = sci.build_plan(["S17"], ["piper"], paired=True)
            card = sci.evaluate(plan, path / "runs", audit=path / "audit")
            self.assertEqual(set(card["tables"]), {"paired"})
            self.assertEqual(card["tables"]["paired"]["coverage"]["score_pct"], 0, card["cases"])
            self.assertEqual(card["cases"][0]["status"], "fail")
            self.assertIn("proof", card["cases"][0]["failures"])
            self.assertTrue(card["cases"][0]["native"]["coherent"])


if __name__ == "__main__":
    unittest.main()
