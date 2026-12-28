"""Independent geometry, passive mechanics and dynamic controls for the FFC window."""
from dataclasses import replace
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
import milli_sim

from tools.check_ffc_window import BATCHES, WIDTHS, cases, registration
from tools.ffc_window_report import free_interval, holm, paired, read_batches, rigid_probability, wilson


def polygon_margin(c):
    """Clip a swept rectangle to the two straight segments of each guide."""
    a = math.radians(c.yaw)
    rotation = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    points = np.array([rotation @ [x, y] + [feed, c.bias]
                       for feed in (c.root, c.travel)
                       for x in (-c.reinforced, 0.) for y in (-c.width/2, c.width/2)])
    polygon = points[ConvexHull(points).vertices]
    gaps = []
    for p, q in zip(polygon, np.roll(polygon, -1, axis=0)):
        cuts = [p] if 0 <= p[0] <= c.travel else []
        for plane in (0., .37, c.travel):
            if (p[0]-plane)*(q[0]-plane) < 0:
                cuts.append(p + (q-p)*(plane-p[0])/(q[0]-p[0]))
        for x, y in cuts:
            gaps.append(c.throat/2 + .122*max(0., 1-x/.37) - abs(y))
    return min(gaps)


class FitDesign(unittest.TestCase):
    def test_paired_design(self):
        fixed, controls, floating, refinement = [list(cases(name)) for name in BATCHES]
        self.assertEqual([len(fixed), len(controls), len(floating), len(refinement)], [192, 9, 72, 24])
        for i, row in enumerate(fixed):
            seed = i//3
            self.assertEqual(row["spec"], dict(width=WIDTHS[i%3], step=20, **registration(seed)))
            self.assertEqual(row["motion"], {})
            if i < len(floating):
                self.assertEqual(row["spec"], floating[i]["spec"])
            if i < len(refinement)//2:
                for j, step in enumerate((10, 5)):
                    self.assertEqual(dict(row["spec"], step=step), refinement[2*i+j]["spec"])

    def test_geometry_and_independent_polygon_clip(self):
        with milli_sim.session():
            from flexlock.fit_window import Spec, free_margin_mm
            for width, clear in zip(WIDTHS, (.065, .035, .005)):
                nominal = Spec(width=width)
                self.assertAlmostEqual(free_margin_mm(nominal), clear)
                for i in range(64):
                    c = replace(nominal, **registration(i))
                    self.assertAlmostEqual(free_margin_mm(c), polygon_margin(c), places=11)
                    lo, hi = free_interval(width, math.radians(c.yaw))
                    self.assertEqual(lo < c.bias < hi, free_margin_mm(c) > 0.)
                    reflected = replace(c, bias=-c.bias, yaw=-c.yaw)
                    self.assertAlmostEqual(free_margin_mm(c), free_margin_mm(reflected))
                self.assertLess(rigid_probability(width), clear/.19)
            with self.assertRaises(ValueError):
                free_margin_mm(Spec(yaw=25.))

    def test_compliance_is_passive_and_relative_to_the_pickup(self):
        with milli_sim.session():
            from flexlock.fit_window import Spec, build, check_fit, DAMPING, MASS, STIFFNESS
            for width in WIDTHS:
                c = Spec(width=width, **registration(0))
                m = build(c, True)
                d = mj.MjData(m)
                mj.mj_forward(m, d)
                check_fit(c, m, d)
                dof = m.joint("float_y").dofadr[0]
                np.testing.assert_allclose(m.joint("float_y").range, [-.00025, .00025])
                self.assertAlmostEqual(m.body("fork").subtreemass[0], MASS)
                self.assertAlmostEqual(d.body("fork").xpos[1], c.bias*.001)
                self.assertEqual(d.qfrc_spring[dof], 0.)
                self.assertAlmostEqual(DAMPING/(2*math.sqrt(MASS*STIFFNESS)), .70)
                for sign in (-1, 1):
                    d.joint("float_y").qpos[0] = q = sign*.0001
                    d.joint("float_y").qvel[0] = v = sign*.01
                    mj.mj_forward(m, d)
                    self.assertAlmostEqual(d.qfrc_spring[dof], -STIFFNESS*q)
                    self.assertAlmostEqual(d.qfrc_damper[dof], -DAMPING*v)
                    self.assertEqual(d.qfrc_actuator[dof], 0.)

    def test_paired_tests_and_intervals(self):
        certain = [True]*8
        none = [False]*8
        a, b = holm([paired(certain, certain), paired(certain, none)])
        self.assertEqual(a["holm"], 1.)
        self.assertEqual(b["left_only"], 8)
        self.assertEqual(b["holm"], 4/256)
        self.assertEqual(paired(none, certain)["p"], b["p"])
        self.assertAlmostEqual(wilson(5, 10)[0], .23659, places=5)
        with self.assertRaises(ValueError):
            paired(certain, none[:-1])

    def test_mismatched_controls_and_missing_seed_are_rejected(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            for name in BATCHES:
                plan = list(cases(name))
                with (root / f"{name}.jsonl").open("x") as out:
                    print(json.dumps(dict(batch=name, count=len(plan))), file=out)
                    for case in plan:
                        result = dict(strict=True, failed=[], command_sha256="baseline",
                                      steps=739800//case["spec"].get("step", 20))
                        print(json.dumps(dict(case=case, result=result)), file=out)
            read_batches(root)
            path = root / "floating.jsonl"
            content = path.read_text()
            path.write_text(content.replace("baseline", "different", 1))
            with self.assertRaisesRegex(ValueError, "Unpaired commands"):
                read_batches(root)
            path.write_text(content.rsplit("\n", 2)[0])
            with self.assertRaisesRegex(ValueError, "incomplete"):
                read_batches(root)


class FitPhysics(unittest.TestCase):
    def test_contact_is_insufficient_for_certification(self):
        with milli_sim.session():
            from flexlock.fit_window import Spec, run
            good = run(Spec())
            short = run(Spec(), short=.42)
            self.assertTrue(good["strict"])
            self.assertGreaterEqual(good["loaded_ms"], 20)
            self.assertEqual(good["contacts"], 12)
            self.assertEqual(short["contacts"], 12)
            self.assertIn("depth", short["failed"])
            self.assertGreater(short["corner_error_um"], 300)

    def test_contact_replay_is_read_only(self):
        with milli_sim.session():
            from flexlock.fit_window import Spec, run
            from flexlock.window_replay import replay_rails
            case = next(cases("floating"))
            result = run(Spec(**case["spec"]), floating=True)
            rails = replay_rails(case, result)
            self.assertGreater(rails["stroke_um"], 1.)
            self.assertLess(rails["stroke_um"], 250.)
            self.assertGreater(rails["rail_impulse_mNs"], 0.)
            self.assertGreaterEqual(rails["insert_rail_peak_N"], result["guide_sample_peak_N"])


if __name__ == "__main__":
    unittest.main()
