"""Regressions for moving optical trim on the FFC actuator."""
import unittest

import milli_sim
from tools.check_ffc_lid import assembly, sweep


class ActuatorDetails(unittest.TestCase):
    def test_attached_fins_and_supported_hinge(self):
        with milli_sim.session():
            _, report = assembly()
        self.assertEqual(report["parts"], {
            "Mould rib": 12, "Thumb surface": 8, "Journal web": 2, "Cheek web": 2})
        self.assertLess(report["old_highest_rib_corner_mm"], -.04)
        self.assertGreater(report["min_web_overlap_mm"], .04)
        lo, hi = report["new_vertical_offsets_mm"]
        self.assertLess(lo, -.01)
        self.assertGreater(hi, .01)

    def test_missing_contact_keeps_the_same_plastic(self):
        with milli_sim.session():
            from flexlock.bench import Survey, design
            from flexlock.lever_trim import roof, trim
            from flexlock.solids import solids
            default = solids(Survey(design()))
            missing = solids(Survey(design(variant="missing")))
            self.assertEqual(list(trim(default)), list(trim(missing)))
            handle = next(s for s in default if s["n"] == "handle")
            with self.assertRaises(ValueError):
                roof(handle, -2.71, .04)  # straddles the bevel

    def test_stage_tool_passes_between_edge_strips(self):
        with milli_sim.session():
            strips, _ = assembly()
            result = sweep(strips, 20)
        self.assertLess(result["rejected_full_width_gap_upper_bound_mm"], 0)
        self.assertGreater(min(result["tool_gap_lower_bound_mm"].values()), .10)
