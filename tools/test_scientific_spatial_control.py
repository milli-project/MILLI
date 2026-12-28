"""Remounted controllers. Reproduce the obstructed poses on real MuJoCo arm models."""

import json
import unittest
from pathlib import Path
from unittest.mock import Mock

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull

import milli_sim
from engine.milli_robots.motion import ReachError
from engine.milli_robots.rig import FIXED, HANDS, PART
from engine.milli_scientific.workcells.benchtest import Trial, setup
from engine.milli_scientific.workcells.expanded.withdraw import reachable, withdraw
from engine.milli_scientific.workcells.mast_clearance import Mast, envelopes
from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.policy import PublicDrive, drawing
from engine.milli_scientific.workcells.skin import visible
from examples.scientific import LabPolicyPort
from tools.probe_scientific_centering import scan

DATA = Path(__file__).resolve().parents[1] / "docs/realism/studies/spatial-control.json"


def controller(env, seed):
    obs, _ = env.reset(seed=seed)
    return PublicDrive(LabPolicyPort(env, obs), env.instruction)


class CameraClearance(unittest.TestCase):
    def test_keep_tcp_fixed_and_clear_the_camera(self):
        for key, seed in (("S02", 13), ("S09", 13), ("S09", 31)):
            with (
                self.subTest(key=key, seed=seed),
                milli_sim.environment(
                    task_id=key, command="joint", observation="proprio", hz=50
                ) as (_, env),
            ):
                s = controller(env, seed)
                arm = s.chains[0]
                mast = Mast(arm)
                lanes = list(envelopes(key, drawing(env.instruction)))
                home = s.q[0].copy()
                self.assertFalse(mast.clear(home, lanes, 0.0))
                path = mast.choose(home, lanes, s.hz)
                self.assertTrue(mast.clear(path[-1], lanes, 0.012))
                p, R = arm.at(home)
                prev = home
                for q in path:
                    self.assertLess(np.linalg.norm(arm.error(q, p, R)), 2e-6)
                    self.assertLessEqual(s.hz * np.max(np.abs(q - prev)), 1.8)
                    self.assertGreaterEqual(mast.gap(q), 0.006)
                    prev = q
                self.assertEqual(s.obs["tick"], 0)
                np.testing.assert_array_equal(home, s.q[0])

    def test_unobstructed_approach_keeps_the_standby_pose(self):
        with milli_sim.environment(
            task_id="S02", command="joint", observation="proprio", hz=50
        ) as (_, env):
            s = controller(env, 1)
            routes = envelopes("S02", drawing(env.instruction))
            self.assertEqual(Mast(s.chains[0]).choose(s.q[0], routes, s.hz), [])


class WristLimits(unittest.TestCase):
    def test_shorten_only_the_released_exit_before_sending_any_commands(self):
        samples = json.loads(DATA.read_bytes())["retractions"]
        for key, park, duration, gap, floor, lift in (
            ("S14", [348.0, -175.0, 146.0], 0.68, 48.0, 111.0, None),
            ("S29", [298.0, 213.0, 148.0], 0.91, 31.0, 120.0, (41.0, 0.40)),
        ):
            with (
                self.subTest(key=key),
                milli_sim.environment(
                    task_id=key, command="joint", observation="proprio", hz=50
                ) as (_, env),
            ):
                s = controller(env, samples[key]["seed"])
                q = s.q[0] = np.array(samples[key]["joint_rad"])
                p, R = s.chains[0].at(q)
                s.targets[0] = (1000 * p, R)
                route = [(np.array(park), np.eye(3), duration)]
                if lift:
                    route.insert(0, (1000 * p + [0.0, 0.0, lift[0]], None, lift[1]))
                self.assertFalse(reachable(s, 0, route))
                s.move = Mock()
                with self.assertRaises(ReachError):
                    withdraw(s, 0, park, duration, gap, 150.0, lift=lift)
                s.move.assert_not_called()
                withdraw(s, 0, park, duration, gap, floor, lift=lift)
                moves = [c.args for c in s.move.call_args_list]
                self.assertEqual(len(moves), len(route))
                self.assertGreaterEqual(min(m[0][2] for m in moves), floor)
                self.assertLess(moves[-1][0][2], park[2])
                np.testing.assert_array_equal(moves[-1][0][:2], park[:2])
                actual = [(m[0], None if len(m) == 2 else m[2], m[1]) for m in moves]
                self.assertTrue(reachable(s, 0, actual))
                self.assertEqual(s.obs["tick"], 0)


class RimContact(unittest.TestCase):
    def test_only_three_rolling_interfaces_change(self):
        trial = Trial(setup("S09")[1])
        m = trial.m

        def pairs(types, affinities):
            mask = types[:, None] & affinities[None, :]
            return (mask | mask.T) != 0

        rim = [m.geom(f"rim/{i}").id for i in range(30)]
        shell = [m.geom(f"guide/{i}").id for i in range(3)]
        tread = [m.geom(f"guide/{i}/tread").id for i in range(3)]
        prior_t, prior_a = m.geom_contype.copy(), m.geom_conaffinity.copy()
        prior_t[rim], prior_a[rim] = PART, HANDS | FIXED
        prior_t[shell], prior_a[shell] = FIXED, HANDS | PART
        prior_t[tread], prior_a[tread] = 0, 0
        expected = pairs(prior_t, prior_a)
        for index, (new, old) in enumerate(zip(tread, shell, strict=True)):
            self.assertTrue(visible(m, old))
            self.assertFalse(visible(m, new))
            self.assertEqual(m.geom_bodyid[new], m.geom_bodyid[old])
            np.testing.assert_array_equal(m.geom_pos[new], m.geom_pos[old])
            np.testing.assert_array_equal(m.geom_size[new], m.geom_size[old, [0, 0, 1]])
            for prop in (m.geom_friction, m.geom_solimp, m.geom_solref):
                np.testing.assert_array_equal(prop[new], prop[old])
            expected[old, rim] = expected[rim, old] = False
            expected[new, rim] = expected[rim, new] = True
            for sector in rim:
                self.assertEqual(
                    trial.scene.watched[tuple(sorted((sector, new)))], f"normal{index}"
                )
        np.testing.assert_array_equal(pairs(m.geom_contype, m.geom_conaffinity), expected)

    def test_independent_roller_phases(self):
        report = scan(160, seed=968190)
        self.assertGreater(report["nonzero_depth"], 300)
        self.assertLess(report["max_error_um"], 0.1)
        self.assertLess(report["max_abs_normal_z"], 0.001)

    def test_roller_depth_matches_projected_mesh(self):
        r = json.loads(DATA.read_bytes())["roller"]
        _, trial = build(r["key"], r["seed"], None, full=False)
        m, d = trial.m, trial.d
        d.qpos[:] = r["qpos"]
        self.assertEqual(m.opt.ccd_tolerance, 1e-10)
        mj.mj_forward(m, d)
        i, j = [m.geom(k).id for k in r["pair"]]
        tread = m.geom(r["pair"][0] + "/tread").id
        # Vertical roller against an extruded convex sector. Project the
        # compiled vertices and measure the radial gap independently of GJK.
        mesh = m.geom_dataid[j]
        start = m.mesh_vertadr[mesh]
        verts = m.mesh_vert[start : start + m.mesh_vertnum[mesh]].astype(float)
        world = verts @ d.geom_xmat[j].reshape(3, 3).T + d.geom_xpos[j]
        self.assertLess(world[:, 2].min(), d.geom_xpos[i, 2] - m.geom_size[i, 1])
        self.assertGreater(world[:, 2].max(), d.geom_xpos[i, 2] + m.geom_size[i, 1])
        outline = world[ConvexHull(world[:, :2]).vertices, :2]
        edges = np.roll(outline, -1, axis=0) - outline
        offsets = d.geom_xpos[i, :2] - outline
        t = np.clip(np.sum(offsets * edges, axis=1) / np.sum(edges**2, axis=1), 0, 1)
        distance = np.linalg.norm(offsets - t[:, None] * edges, axis=1).min()
        depth = m.geom_size[i, 0] - distance
        self.assertGreater(depth, 0.5e-6)
        self.assertLess(depth, 1e-6)
        for tolerance in (1e-8, 1e-10, 1e-12):
            m.opt.ccd_tolerance = tolerance
            mj.mj_forward(m, d)
            contacts = [c for c in d.contact if set(c.geom) == {tread, j}]
            self.assertTrue(contacts)
            for c in contacts:
                self.assertLess(abs(c.frame[2]), 1e-4)
                self.assertAlmostEqual(-c.dist, depth, delta=2e-9)


if __name__ == "__main__":
    unittest.main()
