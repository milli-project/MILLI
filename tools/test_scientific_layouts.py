"""Cross-platform and placement checks for the Scientific engineering domain."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np
import milli_sim
from engine.milli_robots import resolve
from engine.milli_scientific.workcells.registry import ROBOTS
from engine.milli_scientific.workcells.placement import check_pair, installations, bare
from engine.milli_scientific.workcells.transfer import reference
from engine.milli_scientific.workcells.session import Session


class Layouts(unittest.TestCase):
    def test_combinations(self):
        robots = ("ac", "dual_piper", "tianji", "panda", "piper", "l5")
        self.assertEqual(
            set(installations()), {k + "/" + r for k in ROBOTS for r in robots}
        )
        paired = 0
        for k, default in ROBOTS.items():
            for r in robots:
                twin = default == "dual_piper" and not resolve(r).dual
                paired += twin
                check_pair(k, r, twin)
                with self.assertRaises(ValueError):
                    check_pair(k, r, not twin)
                if r != default:
                    u, cycles = reference(k, r)
                    self.assertTrue(np.isfinite(u).all())
                    width = len(bare("", r, False)[1][0].joints) - 1
                    self.assertEqual(
                        u.shape[1], width * (2 if twin or resolve(r).dual else 1)
                    )
                    self.assertEqual(bool(cycles), k in {"S03", "S05", "S17", "S22"})
                    for n in cycles:
                        self.assertLessEqual(n + (116 if k == "S05" else 24), len(u))
        self.assertEqual(paired, 24)

    def test_seeded_rig(self):
        with milli_sim.environment("S02", robot="ac", observation="proprio") as (
            _,
            env,
        ):
            first = []
            for seed in (11, 29, 11):
                env.reset(seed=seed)
                pose = env.manifest["installation"]["transform"]
                self.assertLess(pose["reach_error_mm"], 0.021)
                first.append((env.manifest["model_sha"], pose))
            self.assertEqual(first[0], first[2])
            self.assertNotEqual(first[0][0], first[1][0])
            self.assertNotEqual(first[0][1]["xy_mm"], first[1][1]["xy_mm"])

    def test_seed_zero_override(self):
        poses = []
        for spatial in (None, False, True):
            with milli_sim.environment(
                "S02", spatial=spatial, observation="proprio"
            ) as (_, env):
                env.reset(seed=0)
                poses.append(env.manifest["model_sha"])
        self.assertEqual(poses[0], poses[1])
        self.assertNotEqual(poses[1], poses[2])

    def test_pair(self):
        with self.assertRaises(ValueError):
            with milli_sim.environment("S03", robot="piper", observation="proprio"):
                self.fail("one arm cannot perform the two-hand procedure")
        with milli_sim.environment(
            "S03", robot="piper", paired=True, observation="proprio"
        ) as (_, env):
            obs, _ = env.reset(seed=11)
            self.assertEqual(len(obs["target_gripper"]), 2)
            self.assertTrue(env.manifest["installation"]["paired"])
            self.assertTrue(
                {"head", "left_head", "left_wrist", "right_wrist"}.issubset(
                    env.instruction["cameras"]
                )
            )

    def test_profile_rejects_partial_or_bad_commands_atomically(self):
        with TemporaryDirectory() as path, Session("S05", Path(path), robot="l5") as s:
            q, _ = reference("S05", "l5")
            bad = q[:116].copy()
            bad[-1, 0] = np.nan
            for u in (bad, bad[:-1]):
                with self.assertRaises(ValueError):
                    s.profile(u)
                self.assertEqual(s.observe()["tick"], 0)


if __name__ == "__main__":
    unittest.main()
