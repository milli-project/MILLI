"""Focused timing controls. Set SCIENTIFIC_TIMING_ROOT for the paired dynamic records."""

import json
import os
import unittest
from pathlib import Path

import numpy as np

from engine.milli_scientific.evidence import Trace
from tools.probe_scientific_timing import CELLS, onset, scope, terminal_ms


class ClockChecks(unittest.TestCase):
    def test_terminal_guard_has_no_duration(self):
        dt = np.array([500000, 500000, 500000])
        self.assertEqual(terminal_ms([False, True, True, True], dt), 1.0)
        self.assertEqual(terminal_ms([True, True, True, False], dt), 0.0)
        self.assertEqual(terminal_ms([False, False, False, True], dt), 0.0)
        self.assertEqual(terminal_ms([True, True, True, True], dt), 1.5)
        with self.assertRaisesRegex(ValueError, "guard"):
            terminal_ms([True] * 3, dt)

    def test_voltage_is_checked_independently_of_frequency(self):
        samples = np.array([[240, 0, 0], [241, 0, 1], [241, 0, 0], [242, 0, 1]], float)
        data = Trace({"cycle": "count", "residual": "ratio", "output": "V"}, np.full(4, 500000), samples)
        self.assertEqual(scope(data, 1.0, 0.24)["wrong_voltage_samples"], 0)
        data.samples[1:3, 2] = [0, 1]
        self.assertEqual(scope(data, 1.0, 0.24)["inverted_spans"], [(1, 3)])
        data.samples[1, 0] = 240
        with self.assertRaisesRegex(ValueError, "cycle counter"):
            scope(data, 1.0, 0.24)

    def test_onset_cannot_use_later_motion_or_bridge_a_dip(self):
        v = np.zeros((160, 1))
        v[20:] = 2.0
        data = Trace({"relative": "mm/s"}, np.full(160, 500000), v)
        self.assertEqual(onset(data, 3)["continuous_ms"], 50)
        self.assertTrue(onset(data, 3)["qualified_at_declaration"])
        data.samples[20] = np.nextafter(2.0, 0.0)
        self.assertEqual(onset(data, 3)["continuous_ms"], 49.5)
        self.assertFalse(onset(data, 3)["qualified_at_declaration"])
        data.samples[95] = 1
        self.assertEqual(onset(data, 3)["continuous_ms"], 12.0)


@unittest.skipUnless(os.getenv("SCIENTIFIC_TIMING_ROOT"), "set SCIENTIFIC_TIMING_ROOT for dynamic pairs")
class RealCampaign(unittest.TestCase):
    def test_measured_pairs(self):
        root = Path(os.environ["SCIENTIFIC_TIMING_ROOT"])
        audit = json.loads((root / "audit.json").read_bytes())
        self.assertEqual(sorted(row["cell"] for row in audit), CELLS)
        self.assertEqual(sum(len(row["terminal"]) for row in audit), 27)

        def read(name):
            return {r["cell"]: r for r in json.loads((root / (name + ".json")).read_bytes())}

        a, b = read("before"), read("after")
        self.assertEqual(a["S20"]["waveform"]["wrong_half_cycles"], 12967)
        self.assertEqual(b["S20"]["waveform"]["wrong_voltage_samples"], 0)
        self.assertEqual(a["S20"]["measurement"], b["S20"]["measurement"])
        for cell in ("S20", "S24"):
            self.assertTrue(a[cell]["strict"] and b[cell]["strict"])
            self.assertTrue(a[cell]["same_actions"] and a[cell]["same_positions"])
        self.assertFalse(a["S24"]["onset"]["qualified_at_declaration"])
        self.assertTrue(b["S24"]["onset"]["qualified_at_declaration"])
        self.assertEqual(a["S24"]["onset"]["tick"] + 1, b["S24"]["onset"]["tick"])
        p, q = [next((root / name / "S20").glob("S20-*")) for name in ("before", "after")]
        for filename in ("episode.npz", "measure.npz", "dense.npz"):
            with np.load(p / filename) as old, np.load(q / filename) as new:
                self.assertEqual(old.files, new.files)
                for field in old.files:
                    x, y = old[field], new[field]
                    if filename == "measure.npz" and field in ("samples", "endpoint"):
                        keep = old["names"] != "output"
                        x, y = x[..., keep], y[..., keep]
                    self.assertTrue(np.array_equal(x, y), f"{filename}/{field}")


if __name__ == "__main__":
    unittest.main()
