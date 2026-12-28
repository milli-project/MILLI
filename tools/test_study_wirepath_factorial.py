"""Regression checks for the B03 matched stiffness analysis."""
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import mujoco as mj
import numpy as np

import milli_sim
from tools.study_wirepath_factorial import (
    aperture, check_model, digest, joints, longest, model, program, sustained,
)


class WirepathFactorial(unittest.TestCase):
    def test_matched_springs_and_unchanged_reset(self):
        with milli_sim.session():
            ref = model(11047, "nominal")
            firm = model(11047, "firm")
            upstream = model(11047, "k12")
            last = model(11047, "k3")
            self.assertFalse(joints("k3") & joints("k12"))
            self.assertEqual(joints("k3") | joints("k12"), joints("firm"))
            for case in (upstream, last):
                for field in ("dof_damping", "geom_friction", "geom_size", "body_mass", "mesh_vert"):
                    np.testing.assert_array_equal(getattr(ref.m, field), getattr(case.m, field))
                np.testing.assert_array_equal(ref.d.qpos, case.d.qpos)
                np.testing.assert_array_equal(ref.d.ctrl, case.d.ctrl)
            np.testing.assert_allclose(upstream.m.jnt_stiffness + last.m.jnt_stiffness,
                                       ref.m.jnt_stiffness + firm.m.jnt_stiffness, rtol=0., atol=0.)
            with self.assertRaises(ValueError):
                check_model(ref, last, "k12", .073)
            last.xml = last.xml.replace('name="ear20nib"', 'name="damaged"')
            with self.assertRaises(ValueError):
                check_model(ref, last, "k3", .073)

    def test_opening_from_three_asymmetric_poses(self):
        with milli_sim.session():
            x = model(11047, "k3")
            m = x.m
            d = mj.MjData(m)
            d.qpos[:] = x.d.qpos
            angles = np.array([[0., 0.], [.015, .035], [.084, .013]])
            gap, heights = aperture(m, angles)
            self.assertAlmostEqual(gap[0], 2.90)
            for i, pose in enumerate(angles):
                d.joint("ear20").qpos[0], d.joint("ear21").qpos[0] = pose
                mj.mj_forward(m, d)
                left, right = [x.c.local(d.geom(k).xpos) for k in ("ear20nib", "ear21nib")]
                self.assertAlmostEqual(gap[i], left[1]-right[1]-2*x.c.lip)
                np.testing.assert_allclose(heights[i], [left[2], right[2]], rtol=0., atol=1.e-10)

    def test_single_step_loss_interrupts_proof(self):
        c = SimpleNamespace(gates=np.zeros((3, 3)), origin=(0., 0., 10.))
        r = np.zeros((3401, 128))
        r[:, 7], r[:, 9], r[:, 89:91] = .06, .0221, .015
        r[:, 124:126] = -.011
        r[:, 70] = -.022
        ok, force = sustained(r, c)
        self.assertEqual(longest(ok & (force > .020)), 3401)
        r[1700, 124:126], r[1700, 70] = -.010, -.020
        ok, force = sustained(r, c)
        self.assertEqual(longest(ok & (force > .020)), 1700)
        r[1700, 91] = .001
        self.assertEqual(longest(sustained(r, c)[0]), 1700)
        r[1700, 70] = .020
        with self.assertRaises(AssertionError):
            sustained(r, c)
        self.assertEqual(longest(np.zeros(20, dtype=bool)), 0)

    def test_different_phases_or_controls_are_not_paired(self):
        with TemporaryDirectory() as root:
            left, right = Path(root)/"nominal", Path(root)/"firm"
            left.mkdir()
            right.mkdir()

            def save(folder, phase="draw", change=0.):
                u = np.zeros((1, 16))
                u[0, 0] = change
                np.savez(folder/"commands.npz", controls=u, phases=[phase])
                record = dict(variant=folder.name, precision="full", seed=11047,
                              commands_sha256=digest(folder/"commands.npz"),
                              control_sha256=sha256(u.data).hexdigest())
                (folder/"result.json").write_text(json.dumps(record))

            save(left)
            save(right)
            self.assertEqual(program(left, right)[0], 11047)
            save(right, phase="replace")
            with self.assertRaises(ValueError):
                program(left, right)
            save(right, change=.001)
            with self.assertRaises(ValueError):
                program(left, right)


if __name__ == "__main__":
    unittest.main()
