"""Independent B03 clip and load-path regressions."""
import unittest

import milli_sim
import numpy as np

from tools.study_wirepath import prepare
from tools.study_wirepath_clip import build, drive, trial, summary


class ClipStudy(unittest.TestCase):
    def test_compiled_throat_and_controls(self):
        with milli_sim.session():
            m, d, c, nominal = build(11047, "nominal", 25.)
            self.assertEqual(d.ncon, 0)
            self.assertAlmostEqual(nominal["gap_mm"], 2.9)
            self.assertAlmostEqual(nominal["wire_mm"], 3.6)
            self.assertEqual(c.n, 36)
            self.assertAlmostEqual(d.geom("line1").xpos[1]*1000, c.row)
            self.assertAlmostEqual(d.body("keeper2").xpos[1]*1000-c.row, nominal["offset_mm"])
            broken, _, _, missing = build(11047, "broken3", 25.)
            self.assertIsNone(missing["gap_mm"])
            self.assertEqual(m.ngeom-broken.ngeom, 4)
            self.assertEqual(nominal["offset_mm"], missing["offset_mm"])
            np.testing.assert_array_equal(m.jnt_stiffness, broken.jnt_stiffness)

    def test_firm_pair_has_identical_geometry_and_start(self):
        with milli_sim.session():
            a, _ = prepare(11047, "full", "nominal")
            b, _ = prepare(11047, "full", "firm")
            for name in ("geom_pos", "geom_quat", "geom_size", "mesh_vert", "geom_friction",
                         "dof_damping", "body_mass", "actuator_gainprm"):
                np.testing.assert_array_equal(getattr(a.m, name), getattr(b.m, name))
            np.testing.assert_array_equal(a.d.qpos, b.d.qpos)
            np.testing.assert_array_equal(a.d.ctrl, b.d.ctrl)
            changed = np.flatnonzero(a.m.jnt_stiffness != b.m.jnt_stiffness)
            self.assertEqual({a.m.joint(i).name for i in changed},
                             {f"ear{j}{k}" for j in range(3) for k in range(2)})
            np.testing.assert_allclose(a.m.jnt_stiffness[changed], .032)
            np.testing.assert_allclose(b.m.jnt_stiffness[changed], .073)

    def test_unload_has_no_axial_drive(self):
        for ms in (160., 190., 219.99):
            self.assertEqual(drive(ms, -.0067, .004), 0.)
        self.assertLess(drive(120., -.001, 0.), 0.)
        self.assertGreater(drive(390., -.0067, 0.), 0.)

    def test_missing_lips_reduce_retention(self):
        with milli_sim.session():
            original = summary(*trial(11048, "nominal", 25.))
            broken = summary(*trial(11048, "broken3", 25.))
        for row in (original, broken):
            self.assertLess(abs(row["seated_z_mm"]), .15)
            self.assertGreater(row["end_height_mm"], 6.9)
            self.assertLess(row["peak_overlap_um"], 110.)
        self.assertGreater(original["pull_lip_down_N"], broken["pull_lip_down_N"]+.02)
        self.assertGreater(original["press_angle_deg"], original["recovery_angle_deg"])


if __name__ == "__main__":
    unittest.main()
