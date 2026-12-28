"""Headless mesh and model regressions for the Scientific reference variants."""

import unittest
from unittest.mock import patch

import numpy as np

from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.studio.component_shape import (
    TOOLS,
    machine,
    profile,
)
from engine.milli_scientific.workcells.studio.component_specs import PARTS, Part
from tools.check_scientific_reference import (
    LOADS,
    inventory,
    investigate,
    response,
    verify_mesh,
)


class Components(unittest.TestCase):
    def test_registry_and_cuts(self):
        # S26 uses the separately tracked print study.
        self.assertEqual(set(PARTS), {f"S{i:02d}" for i in range(1, 31)} - {"S26"})
        self.assertEqual(set(LOADS), set(PARTS))
        for key, specs in PARTS.items():
            with self.subTest(key=key):
                names = [n for s in specs for n in s.names.split()]
                self.assertEqual(len(names), len(set(names)))
                operations = [s for s in specs if s.operation]
                self.assertTrue(operations)
                for s in operations:
                    self.assertIn(s.operation, TOOLS)
                    for length in (0.3, 25.0):
                        r = length * 0.03
                        levels = profile(length, r, s.operation, s.locations)
                        z, depth, finish = np.array(levels).T
                        self.assertTrue((np.diff(z) > 0).all())
                        self.assertEqual(np.count_nonzero(finish), len(s.locations))
                        self.assertAlmostEqual(z.min(), -length)
                        self.assertAlmostEqual(z.max(), length)
                        self.assertTrue((depth >= 0).all())
                        self.assertLessEqual(
                            depth[finish == 1].max(), TOOLS[s.operation][1]
                        )

    def test_closed_inset_extremes(self):
        part = Part("test", "chrome", "turn", (-0.95, 0.02, 0.03, 0.95))
        for typ, size in ((5, [4.0, 0.21, 0.0]), (6, [2.0, 0.31, 7.0])):
            for radius in (0.0, 23.0):
                with self.subTest(typ=typ, radius=radius):
                    verify_mesh(typ, size, radius, part)
                    vertices, faces, _ = machine(typ, size, radius, part)
                    v = np.asarray(vertices)
                    for row in faces:
                        a, b, c = v[list(row[:3])]
                        self.assertGreater(np.linalg.norm(np.cross(b - a, c - a)), 0)

    def test_s13_grip_retains_land_centres(self):
        grip = next(s for s in PARTS["S13"] if s.names == "grip")
        levels = profile(19.0, 1.0, grip.operation, grip.locations)
        centers = [
            0.5 * (levels[i - 1][0] + row[0]) for i, row in enumerate(levels) if row[2]
        ]
        np.testing.assert_allclose(centers, -11.91 + 2.83 * np.arange(9))

    def test_invalid_geometry(self):
        for positions in ((), (0.0, 0.0), (1.0,), (-0.96,), (0.3, 0.2)):
            with self.assertRaises(ValueError):
                profile(1.0, 0.1, "edge", positions)
        part = Part("test", "enamel", "turn", (0.38,))
        for typ, size in ((4, (1, 1, 1)), (6, (1, 0, 1)), (5, (0, 1, 0))):
            with self.assertRaises(ValueError):
                machine(typ, size, 0.05, part)


class SimulatedLoading(unittest.TestCase):
    def test_roller_loss_and_reseating(self):
        from tools.check_roller_preload import JOINT, pulse
        _, scene = build("S04", 0, None)
        d, m = scene.d, scene.m
        before = d.qpos.copy()
        preload = -d.qfrc_spring[m.joint(JOINT).dofadr[0]]
        loaded = pulse(m, d, 1, 1.5 * preload)
        self.assertEqual(pulse(m, d, 1, 0.09)["contact_loss_count"], 0)
        self.assertEqual(loaded["contact_loss_count"], 1)
        self.assertTrue(loaded["contact_at_end"])
        self.assertGreater(loaded["longest_loss_ms"], 0.)
        np.testing.assert_array_equal(before, d.qpos)

    def test_failed_probe_restores_solver_options(self):
        _, scene = build("S04", 0, None)
        opt = scene.m.opt
        before = (opt.timestep, opt.tolerance)
        trials = [np.zeros((2, 61)) for _ in range(3)] + [RuntimeError("stop")]
        with (
            patch("tools.check_scientific_reference.build", return_value=(None, scene)),
            patch("tools.check_scientific_reference.signed_traces", side_effect=trials),
            self.assertRaisesRegex(RuntimeError, "stop"),
        ):
            investigate("S04", 0)
        self.assertEqual((opt.timestep, opt.tolerance), before)

    def test_no_replay_or_dynamics_mutation(self):
        _, scene = build("S02", 0, None)
        data, model = scene.d, scene.m
        dt = model.opt.timestep
        initial = {
            k: getattr(data, k).copy() for k in ("qpos", "qvel", "ctrl", "qfrc_applied")
        }
        sizes = model.geom_size.copy()
        row = inventory(scene, "S02")
        self.assertEqual(row["collision_enabled"], 4)
        self.assertEqual(row["nominal_width_px"]["count"], 12)
        self.assertGreater(row["nominal_width_px"]["median"], 0)
        sample = response(scene, "S02")
        self.assertEqual(sample["unit"], "mm")
        self.assertTrue(all(0 < q < 0.5 for q in sample["peak_125us"]))
        self.assertLess(
            sample["max_trace_delta_250_125"], sample["max_trace_delta_500_250"]
        )
        self.assertEqual(model.opt.timestep, dt)
        np.testing.assert_array_equal(model.geom_size, sizes)
        for k, v in initial.items():
            np.testing.assert_array_equal(getattr(data, k), v)


if __name__ == "__main__":
    unittest.main()
