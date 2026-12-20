"""Regression cases for reference validation and aperture sensitivity."""
from pathlib import Path
import json
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from milli_eval.protocol_v2 import public_rules
from milli_eval.v2_rules import FUNCTION
from tools.benchmark_controls import FAULT_CHECKS, assess_control, references
from tools.benchmark_sensitivity import label, perturb, report


class ControlChecks(unittest.TestCase):
    def test_all_faults_have_a_functional_target(self):
        refs = references()
        self.assertEqual(refs.keys(), FAULT_CHECKS.keys())
        for name, (_, _, faults) in refs.items():
            with self.subTest(task=name):
                self.assertEqual(set(faults), FAULT_CHECKS[name].keys())
                for check in FAULT_CHECKS[name].values():
                    self.assertIn(public_rules(name)[check].group, FUNCTION)

    def test_early_failure_is_not_a_valid_turn_control(self):
        tape = {"metrics": {"fault": "", "strict": False}, "action_sha256": "test"}
        row = {"task": "door-key", "condition": "turn"}
        for failed, geometry, match in (("seated", "PASS", False), ("swing_deg", "PASS", True),
                                        ("swing_deg", "FAIL", False)):
            verdict = dict(functional="FAIL", groups={"safety": "PASS"},
                           failed=[failed], checks={failed: "FAIL"})
            with patch("tools.benchmark_controls.load", return_value=tape), \
                 patch("tools.benchmark_controls.assess", return_value={"checks": {"motion_geometry": geometry}}), \
                 patch("tools.benchmark_controls.public_result", return_value=verdict):
                result = assess_control(Path("."), row.copy())
                self.assertEqual(result["matched"], match)
                self.assertEqual(result["expected_failure"], "swing_deg")

    def test_bias_only_changes_apertures_and_counts_clipping(self):
        original = np.array([[.1, .2, .002, .3, .4, .00005], [.1, .2, .008, .3, .4, .009]])
        low, high = np.zeros(6), np.array([1, 1, .01, 1, 1, .01])
        adjusted, clipped = perturb(original, 2, low, high, -100)
        self.assertEqual(clipped, 1)
        np.testing.assert_array_equal(adjusted[:, [0, 1, 3, 4]], original[:, [0, 1, 3, 4]])
        np.testing.assert_allclose(adjusted[:, [2, 5]], [[.0019, 0], [.0079, .0089]])
        np.testing.assert_array_equal(perturb(original, 2, low, high, 0)[0], original)
        self.assertEqual(original[0, 5], .00005)
        with self.assertRaises(ValueError):
            perturb(original, 4, low, high, 100)

    def test_sensitivity_requires_matched_commands_and_a_safe_baseline(self):
        base = dict(task="door-key", seed=0, robot="ac", nominal_sha256="commands", layout="fixed",
                    bias_um=0, planned_steps=10, strict=True, functional="PASS", safety="PASS", fault="")
        unsafe = dict(base, bias_um=100, strict=False, safety="FAIL")
        self.assertEqual(label(base, base), "passed")
        self.assertEqual(label(unsafe, base), "unsafe")
        self.assertEqual(label(dict(unsafe, first_violation={"step": 52}), base), "geometry")
        self.assertEqual(label(unsafe, unsafe), "invalid_reference")
        self.assertEqual(label(dict(unsafe, layout="changed"), base), "mismatch")
        self.assertEqual(label(dict(unsafe, nominal_sha256="different"), base), "mismatch")
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            self.assertTrue(report(out, [unsafe, base], [0, 100]))
            rows = json.loads((out / "sensitivity.json").read_text())["rows"]
            self.assertEqual(rows[0]["status"], "unsafe")
            self.assertIn("安全失败", (out / "index.html").read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()
