"""Focused physical checks for the Scientific reset survey."""

import json
import os
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

from tools.probe_scientific_supports import (
    ROBOTS,
    body_row,
    extent_test,
    summary,
    support,
)


def fixture(xml):
    m = mj.MjModel.from_xml_string("<mujoco>" + xml + "</mujoco>")
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    return m, d


class Supports(unittest.TestCase):
    def test_rotated_solids_and_parallel_axis(self):
        for kind, size in (
            ("cylinder", "0.01 0.02"),
            ("capsule", "0.01 0.02"),
            ("sphere", "0.01"),
            ("box", "0.01 0.02 0.03"),
            ("ellipsoid", "0.01 0.02 0.03"),
        ):
            with self.subTest(kind=kind):
                m, d = fixture(f"""<worldbody><body name="spindle">
                    <joint type="hinge" pos=".001 -.002 .003" name="axis" axis="1 2 3"/>
                    <geom type="{kind}" mass=".02" size="{size}" euler="35 47 23" pos=".005 0 -.01"/>
                    </body></worldbody>""")
                row = body_row(m, 1, [])
                self.assertEqual(row["reference"], "uniform_match")
                self.assertEqual(row["extent"], "within_bounds")
                full = np.empty((m.nv, m.nv))
                mj.mj_fullM(m, d, full)
                self.assertAlmostEqual(full[0, 0], row["joints"][0]["uniform_kg_m2"], places=14)

    def test_variance_excludes_mass_outside_aabb_only(self):
        lo, hi, com = -np.ones(3), np.ones(3), np.zeros(3)
        self.assertEqual(extent_test(lo, hi, com, np.eye(3) * 2, 1), "within_bounds")
        self.assertEqual(extent_test(lo, hi, com, np.eye(3) * 2.01, 1), "spread_outside")
        self.assertEqual(extent_test(lo, hi, hi * 1.001, np.eye(3) * 0.01, 1), "centre_outside")

    def test_falling_body_has_no_hidden_reaction(self):
        m, d = fixture("""<worldbody><body name="weight"><freejoint/>
            <geom type="box" size=".01 .02 .03" mass="1"/></body></worldbody>""")
        s = support(m, d, [1])
        self.assertEqual(s["mount"], "free")
        self.assertEqual(s["contact_N"], [0, 0, 0])
        np.testing.assert_allclose(s["other_N"], 0, atol=1e-12)

    def test_guide_gravity_compensation_and_attachment(self):
        m, d = fixture("""<worldbody><body name="slide" gravcomp=".25">
            <joint type="slide" axis="1 0 0" name="drive"/>
            <geom type="box" size=".01 .02 .03" mass="1"/>
            <body name="pointer" pos=".1 0 0" euler="0 90 0">
            <geom type="box" size=".001 .001 .005" mass="0"/></body>
            </body></worldbody>""")
        s = support(m, d, [1, 2])
        self.assertEqual(s["mount"], "guided")
        self.assertAlmostEqual(s["other_N"][2], 0.75 * 9.81)
        self.assertAlmostEqual(s["compensated_N"], 0.25 * 9.81)
        b = body_row(m, 1, [2])
        self.assertEqual(b["reference"], "composite_or_mesh")
        self.assertAlmostEqual(b["bounds_mm"][1][0], 105)

    def test_contact_and_cable_are_distinct_load_paths(self):
        m, d = fixture("""<worldbody>
            <geom type="plane" name="base" size="1 1 .01"/>
            <site name="guide" pos=".3 0 .01"/>
            <body name="probe" pos="0 0 .0099"><freejoint/>
              <geom type="sphere" name="tip" size=".01" mass=".2"/>
              <site name="exit" pos="0 0 .0001"/>
            </body></worldbody>
            <tendon><spatial name="lead" stiffness="1" springlength=".05 .1">
              <site site="guide"/><site site="exit"/>
            </spatial></tendon>""")
        s = support(m, d, [1])
        self.assertGreater(s["from_N"]["base -> tip"][2], 0)
        self.assertAlmostEqual(s["tethers_N"]["lead"][0], 0.2)
        np.testing.assert_allclose(s["other_N"], 0, atol=1e-10)
        np.testing.assert_allclose(s["other_Nm"], 0, atol=1e-10)


@unittest.skipUnless(
    os.getenv("SCIENTIFIC_SUPPORT_ROOT"), "set SCIENTIFIC_SUPPORT_ROOT for the two surveys"
)
class Campaign(unittest.TestCase):
    def test_all_assemblies_indexed(self):
        root = Path(os.environ["SCIENTIFIC_SUPPORT_ROOT"])
        for i, name in enumerate(("nominal", "seed1")):
            report = json.loads((root / (name + ".json")).read_bytes())
            rows = report["cells"]
            self.assertEqual([x["cell"] for x in rows], sorted(ROBOTS))
            self.assertEqual(report["summary"], summary(rows))
            for station in rows:
                self.assertEqual(station["seed"], i)
                supports = {s["root"]: s for s in station["supports"]}
                self.assertTrue(supports)
                members = {root: 0 for root in supports}
                for b in station["bodies"]:
                    self.assertTrue(b["admissible_tensor"])
                    members[b["assembly"]] += b["mass_g"]
                for key, mass in members.items():
                    self.assertAlmostEqual(mass, supports[key]["mass_g"])
            self.assertEqual(summary(rows)["bodies"], 188)
            self.assertEqual(summary(rows)["free"], 17)
            self.assertLess(summary(rows)["free_peak_unaccounted_N"], 1e-5)
            self.assertLess(summary(rows)["free_peak_unaccounted_Nm"], 1e-6)


if __name__ == "__main__":
    unittest.main()
