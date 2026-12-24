"""Unit contract of the 30 engineering workcells. Does not use or alter competitive scores."""

import unittest
from copy import deepcopy
import numpy as np
from engine.milli_scientific.evidence import Trace
from engine.milli_scientific.workcells.measurement import measured
from engine.milli_scientific.workcells.expanded.spring import HELIX


def grade(**values):
    return dict(primary=85.0, pass_task=True, failures=[], **values)


def dwell(*, miss=False):
    # A single short reading breaks the high load interval in two.
    units = {
        **{"held/" + g: "bit" for g in HELIX},
        "foot": "N",
        "crown": "N",
        "signal": "N",
        "rotation": "deg",
        "ecc": "mm",
    }
    n = 1500
    y = np.zeros((n, len(units)))
    y[:, list(units).index("foot")] = 1.0
    for name in ("crown", "signal"):
        j = list(units).index(name)
        y[40:650, j] = 2.00
        y[710:1370, j] = 4.0
    y[770, list(units).index("signal")] = 4.101
    y[240, list(units).index("crown")] = 2.108
    if miss:
        y[950, list(units).index("crown")] = 4.3
    return Trace(units, np.full(n, 500000), y, endpoint=y[-1])


class DimensionalConsistency(unittest.TestCase):
    def test_role_and_units(self):
        for task, values, field, unit in [
            ("S01", {"offset_mm": 0.04}, 0.04, "mm"),
            ("S05", {"near_mm": 0.12, "far_mm": 0.03}, 0.12, "mm"),
            ("S11", {"repeat_error_mm": 0.004}, 0.004, "mm"),
            ("S20", {"offset_mm": 0.04}, 0.04, "mm"),
            ("S21", {"center_mm": -0.11}, 0.11, "mm"),
            ("S22", {"maximum_x_mm": 0.012}, 0.012, "mm"),
            ("S23", {"lateral_mm": 0.47}, 0.47, "mm"),
            (
                "S26",
                {"points": [{"error_mm": x} for x in [0.1, 0.4, 0.2, 0.3, 0.1]]},
                0.4,
                "mm",
            ),
            ("S27", {"pointer_mm": -0.48}, 0.48, "mm"),
            ("S29", {"mismatch_mm": 0.232}, 0.232, "mm"),
            ("S30", {"ax_deg": 0.011, "ay_deg": -0.045}, 0.045, "deg"),
        ]:
            with self.subTest(task=task):
                g = grade(**values)
                snapshot = deepcopy(g)
                r = measured(task, g)
                self.assertEqual(
                    (r["value"], r["unit"], r["within_bound"]), (field, unit, True)
                )
                self.assertEqual(snapshot, g)

    def test_threshold_and_process(self):
        g = grade(offset_mm=0.15)
        g.update(failures=["shallow"], pass_task=False)
        self.assertTrue(measured("S20", g)["within_bound"])
        self.assertFalse(g["pass_task"])
        g["offset_mm"] = np.nextafter(0.15, 1.0)
        self.assertFalse(measured("S20", g)["within_bound"])
        g.update(failures=["no_drive"], offset_mm=0.0)
        self.assertIsNone(measured("S20", g)["value"])

    def test_missing_physical_observation_is_not_zero(self):
        for key, reason, extra in [
            ("S09", "missed_adjustment", {}),
            ("S15", "sequence", {}),
            ("S16", "wrong_pad1", {"peak_N": [0.43, 0.0]}),
            ("S17", "proof", {}),
            ("S18", "unseatedlow", {}),
            ("S23", "short", {"lateral_mm": 0.12}),
            ("S24", "onset", {}),
            ("S26", "five_distinct_landings", {"points": []}),
        ]:
            with self.subTest(key=key):
                r = measured(
                    key, dict(primary=0.0, pass_task=False, failures=[reason], **extra)
                )
                self.assertIsNone(r["within_bound"])
                self.assertIsNone(r["value"])
                self.assertTrue(r["missing_observations"])

    def test_plateaux(self):
        data = measured("S25", grade(), dwell())
        self.assertEqual(data["unit"], "N")
        self.assertAlmostEqual(data["value"], 0.108, places=12)
        self.assertEqual([p["hold_ms"] for p in data["plateaux"]], [305.0, 330.0])
        self.assertIsNone(measured("S25", grade(), dwell(miss=True))["value"])
        with self.assertRaises(ValueError):
            measured("S25", grade())


if __name__ == "__main__":
    unittest.main()
