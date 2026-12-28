"""Reject mismatched control windows, altered negative controls and missing rows."""
import copy
import json
from pathlib import Path
import unittest

from tools.m3_thread_report import summary


class FrictionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1]/"docs/realism/studies/m3-friction.jsonl"
        cls.rows = [json.loads(s) for s in path.read_text().splitlines()]

    def test_three_times_and_resolutions(self):
        cases = summary(self.rows)
        self.assertEqual(len(cases), 9)
        self.assertEqual({r["step_us"] for r in cases}, {31.25, 62.5, 125.})
        self.assertEqual({r["start_ms"] for r in cases}, {10400, 40000, 51200})
        for r in cases:
            low, native, high = r["mean_torque_mNm"]
            self.assertLess(low, native)
            self.assertLess(native, high)

    def test_refuse_swaps(self):
        for name in ("motor_sha256", "start_sha256", "witness_sha256", "end_sha256"):
            rows = copy.deepcopy(self.rows)
            rows[1][name] = "0"*64
            with self.assertRaises(ValueError):
                summary(rows)
        for rows in (self.rows[:-1], self.rows + [self.rows[-1]]):
            with self.assertRaises(ValueError):
                summary(rows)
