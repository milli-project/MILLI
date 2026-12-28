"""S04 support must carry the ring and react to a changing load."""

import unittest

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.placement import build
from tools.probe_scientific_rollers import load_test


class RollerLoad(unittest.TestCase):
    def test_static_support(self):
        report = load_test()
        self.assertAlmostEqual(report["roller_share"], 1.0, delta=0.01)
        self.assertAlmostEqual(report["load_slope"], 1.0, delta=0.02)
        self.assertGreater(report["compliance_um_N"], 0)
        for trial in report["trials"]:
            self.assertLess(abs(trial["other_support_z_N"]), 1e-5)

    def test_two_facet_contact_pushes_into_ring(self):
        # First released, radially free seed-0 run, step 17751. The shallow
        # contact with rim/25 inverted as the adjacent facet took the load.
        _, trial = build("S04", 0, None)
        m, d = trial.m, trial.d
        d.joint("roller/2/travel").qpos[0] = 3.844508342015782e-05
        d.joint("roller/2/spin").qpos[0] = -2.695488693244946
        d.joint("analyzer/y").qpos[0] = -2.5273146759555085e-06
        d.joint("analyzer/z").qpos[0] = -2.1214059770379302e-06
        roller = m.geom("roller/2").id
        facets = {m.geom(name).id for name in ("rim/24", "rim/25")}
        for shift in (0, -1e-7, 1e-7, 1e-6):
            d.joint("analyzer").qpos[0] = 0.47646059649049594 + shift
            mj.mj_forward(m, d)
            radial = d.body("analyzer").xpos - d.body("roller/2").xpos
            radial /= np.linalg.norm(radial)
            touched = set()
            for contact in d.contact:
                if roller not in contact.geom:
                    continue
                index = int(contact.geom1 == roller)
                other = contact.geom[index]
                if other in facets:
                    normal = contact.frame[:3] * (1 if index else -1)
                    self.assertGreater(normal @ radial, 0.99)
                    touched.add(other)
            self.assertEqual(touched, facets)
