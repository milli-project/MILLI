"""Run with bash milli python -m tools.test_industrial_difficulty."""
import unittest

import mujoco as mj
import numpy as np

from engine.industrial_difficulty import FITS, LEVELS, describe, variant
from examples.environment import hold
from milli_eval.cli import entry
from milli_sim import environment


def first_contact_um(env, number):
    """Probe a single insertion cross-section in scratch data, never in a rollout."""
    m, d = env.native.a.m, env.native.a.d
    scratch = mj.MjData(m)
    scratch.qpos[:] = d.qpos
    direction = np.array([1., 0., 0.])
    if number == 4:
        # Screw tip 3 mm into the smooth guide, above the first female thread.
        q = scratch.joint("free").qpos
        q[:3] = d.body("fixture").xpos + [0, 0, .0112]
        pair = ("wall", "helix")
    elif number == 6:
        # Align the flats before translating the key along a face normal.
        q = scratch.joint("key_free").qpos
        screw = d.body("screw")
        rotation = screw.xmat.reshape(3, 3)
        q[:3] = screw.xpos + rotation[:, 2] * .001
        q[3:] = screw.xquat
        direction = rotation[:, 1]
        pair = ("socket", "key_")
    elif number == 16:
        q = scratch.joint("outer_race").qpos
        q[:3] = d.geom("journal").xpos
        pair = ("race", "journal")
    elif number == 22:
        q = scratch.joint("optic").qpos
        q[:3] = d.body("barrel").xpos + [0, 0, .0001]
        direction = d.body("barrel").xmat.reshape(3, 3)[:, 0]
        pair = ("glass", "recess")
    else:
        raise ValueError(number)
    centre = q[:3].copy()

    def hit(offset):
        q[:3] = centre + direction * (offset * 1e-6)
        mj.mj_fwdPosition(m, scratch)
        for a, b in scratch.contact.geom:
            x, y = m.geom(a).name, m.geom(b).name
            u, v = pair
            if (x.startswith(u) and y.startswith(v)) or (x.startswith(v) and y.startswith(u)):
                return True
        return False

    lo, hi = 0, 200
    if hit(lo) or not hit(hi):
        raise AssertionError("probe did not bracket first contact")
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if hit(mid):
            hi = mid
        else:
            lo = mid
    return hi


class IndustrialDifficulty(unittest.TestCase):
    def test_seeded_layout_and_physics(self):
        expected = {4: [150, 70, 30], 6: [60, 30, 15], 16: [34, 14, 5], 22: [155, 42, 23]}
        for number in FITS:
            layouts, gaps, contacts, models = [], [], [], []
            for level in LEVELS:
                with self.subTest(task=number, level=level), environment(
                    number, observation="proprio", horizon=1, difficulty=level
                ) as (_, env):
                    obs, _ = env.reset(seed=0)
                    layout = env.manifest.copy()
                    info = layout.pop("difficulty", None)
                    if level == "nominal":
                        self.assertIsNone(info)  # historical manifest is unchanged
                        info = describe(number, level, env.native)
                    self.assertEqual(info["level"], level)
                    self.assertNotIn("difficulty", obs)
                    layouts.append(layout)
                    from milli_living.env import physics_id
                    models.append(physics_id(env.native.a.m))
                    if number == 12:
                        gaps.append(-info["spring_N_per_mm"])
                    elif number in (23, 24, 25):
                        gaps.append(-info["interference_per_side_um"])
                    else:
                        gaps.append(info["clearance_per_side_um"])
                    if number in expected:
                        contacts.append(first_contact_um(env, number))
                    _, _, done, cut, _ = env.step(hold(obs))
                    self.assertTrue(done or cut)
                    self.assertFalse(env.report().get("fault"))
            self.assertEqual(len(set(models)), 3, number)
            self.assertEqual(layouts, [layouts[0]] * 3)
            self.assertGreater(gaps[0], gaps[1])
            self.assertGreater(gaps[1], gaps[2])
            if number in expected:
                self.assertEqual(gaps, expected[number])
                # The lens pilot consists of straight facets between radial samples.
                np.testing.assert_allclose(contacts, gaps, atol=6 if number == 22 else 1, rtol=0)
                self.assertGreater(contacts[0], contacts[1])
                self.assertGreater(contacts[1], contacts[2])
                print(f"task {number}: first contact in µm (easy, nominal, hard) {contacts}")

    def test_loaded_handoff_is_preserved(self):
        for seed in range(4):
            states = []
            for level in LEVELS:
                with environment(6, observation="proprio", horizon=1, difficulty=level) as (_, env):
                    env.reset(seed=seed)
                    d = env.native.a.d
                    states.append(np.r_[d.qpos, d.qvel, d.ctrl, d.contact.geom.ravel(), d.contact.dist])
            for state in states[1:]:
                np.testing.assert_array_equal(state, states[0])

    def test_plan_identity_and_invalid_settings(self):
        args = dict(number=5, seed=7, arm="ac")
        jobs = [entry("random", dict(args, difficulty=level)) for level in LEVELS]
        self.assertEqual(jobs[1], entry("random", args))
        for key in ("episode_id", "variant", "raw"):
            self.assertEqual(len({job[key] for job in jobs}), 3)
        for n, level in ((7, "hard"), (1, "easy"), (4, "unknown")):
            with self.assertRaises(ValueError):
                variant(n, level)


if __name__ == "__main__":
    unittest.main()
