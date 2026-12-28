"""The replay must stop at the first different input request or action."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from tools.probe_scientific_feedback import (
    Diverged,
    Recording,
    Replay,
    compare_meter,
    public_check,
    replay,
)


def sample(cell="S13"):
    packets = [{"tick": t, "display": {"dial": v}} for t, v in enumerate((0.0, 1.6, 0.0))]
    frames = [(t, {"name": "head", "K": [1]}, np.full((3, 4, 3), 30 + t, np.uint8)) for t in (0, 2)]
    return Recording({"key": cell}, np.ones((2, 1)), packets, frames)


class SensorFaults(unittest.TestCase):
    def test_no_future_feedback_after_first_difference(self):
        data = sample()
        port = Replay(data, "recorded")
        with self.assertRaisesRegex(Diverged, "missed_image"):
            port.step([1])
        with self.assertRaisesRegex(Diverged, "image_schedule"):
            port.image("wrist")
        port.image("head")
        with self.assertRaisesRegex(Diverged, "command"):
            port.step([np.nextafter(1.0, 0.0)])
        self.assertEqual(port.tick, 0)
        with self.assertRaisesRegex(Diverged, "early_return"):
            port.check_end()
        port.step([1])
        port.step([1])
        with self.assertRaisesRegex(Diverged, "early_return"):
            port.check_end()
        port.image("head")
        port.check_end()
        with self.assertRaisesRegex(Diverged, "extra_image"):
            port.image("head")

    def test_image_copy_and_frozen_camera(self):
        data = sample("S04")
        port = Replay(data, "stale_reading", 2)
        image, lens = port.image("head")
        image.fill(55)
        lens["K"][0] = 6
        port.step([1])
        port.step([1])
        stale, cal = port.image("head")
        self.assertTrue((stale == 30).all())
        self.assertEqual(cal["K"], [1])
        self.assertEqual(port.changed, [[2, "head"]])
        self.assertTrue((data.frames[1][2] == 32).all())
        data.frames[1][1]["K"] = [2]
        port = Replay(data, "freeze")
        port.image("head")
        port.step([1])
        port.step([1])
        with self.assertRaisesRegex(ValueError, "moving camera"):
            port.image("head")

    def test_blackout_keeps_instrument_and_numeric_readings(self):
        data = sample("S30")
        data.frames.insert(1, (1, {"name": "vial"}, np.full((2, 2), 77, np.uint8)))
        port = Replay(data, "black_rgb")
        self.assertFalse(port.image("head")[0].any())
        self.assertEqual(port.step([1])["display"]["dial"], 1.6)
        self.assertTrue((port.image("vial")[0] == 77).all())
        self.assertEqual(port.changed, [[0, "head"]])

    def test_stale_measurement_does_not_rewrite_baseline(self):
        def read_dial(port):
            port.image("head")
            v = port.step([1])["display"]["dial"]
            port.step([1])
            port.image("head")
            return {
                "policy": "native",
                "ticks": 2,
                "events": [
                    {"event": "zero", "tick": 0, "value": 0.0},
                    {"event": "measurement", "tick": 1, "value": v},
                ],
            }

        data = sample()
        with patch("tools.probe_scientific_feedback.control", read_dial):
            original = replay(data)
            stale = replay(data, "stale_reading", 1)
            self.assertEqual(stale["status"], "identical_commands_and_requests")
            self.assertEqual(stale["altered_inputs"], 1)
            self.assertEqual(stale["readout"]["value"], 0.0)
            self.assertEqual(original["readout"]["value"], 1.6)
            self.assertEqual(replay(data), original)

    def test_invalid_controller_or_unrelated_exception_is_not_an_effect(self):
        data = sample("S04")
        with patch("tools.probe_scientific_feedback.control", side_effect=Diverged("command")):
            for fault in ("recorded", "black_rgb", "freeze"):
                with self.assertRaisesRegex(ValueError, "unmodified"):
                    replay(data, fault)
        with (
            patch("tools.probe_scientific_feedback.control", side_effect=ValueError("unexpected")),
            self.assertRaisesRegex(ValueError, "unexpected"),
        ):
            replay(data, "black_rgb")

    def test_boundary_alignment_and_terminal_guard(self):
        trace = SimpleNamespace(
            units={"dial_mm": "mm", "power": "1", "radial": "mm"},
            index={"dial_mm": 0, "power": 1, "radial": 2},
            samples=np.zeros((120, 3)),
            endpoint=np.array([0, 0.002, 0.1]),
        )
        trace.samples[39, 0], trace.samples[79, 0] = 0.11, 1.71
        dial = {"field": "measurement_minus_zero", "value": 0.0, "unit": "mm", "zero_tick": 1, "tick": 2}
        self.assertAlmostEqual(compare_meter(dial, trace)["error_in_divisions_or_pixels"], 160)
        power = {"field": "power", "value": 0.002, "unit": "1", "tick": 3}
        self.assertEqual(compare_meter(power, trace)["absolute_error"], 0)
        vial = {"field": "posthoc_bubble_radius", "value": 0.3, "unit": "mm", "tick": 3, "pixels_mm": 17}
        self.assertAlmostEqual(compare_meter(vial, trace)["error_in_divisions_or_pixels"], 3.4)
        for invalid in (dict(dial, tick=4), dict(dial, zero_tick=0), dict(dial, unit="deg")):
            with self.assertRaisesRegex(ValueError, "clock or units"):
                compare_meter(invalid, trace)

    def test_public_checks_have_no_access_to_trace_or_future_readings(self):
        dial = dict.fromkeys(range(1, 15), 1.60)
        dial[0] = dial[15] = 0.0
        goal = {"key": "S13"}
        sample = {"tick": 14, "unit": "mm"}
        self.assertEqual(public_check(sample, goal, {})["status"], "insufficient_history")
        dial[14] = 1.61
        self.assertEqual(public_check(sample, goal, dial)["status"], "within_limit")
        dial[14] = 0.0
        self.assertEqual(public_check(sample, goal, dial)["status"], "warning")
        for goal, value, unit in (
            ({"key": "S04", "layout": {"base": 0.00042}}, 0.00082, "1"),
            ({"key": "S30"}, 0.30, "mm"),
        ):
            for delta, expected in ((0.0, "within_limit"), (1e-6, "warning")):
                self.assertEqual(
                    public_check({"unit": unit, "value": value + delta}, goal, {})["status"], expected
                )


if __name__ == "__main__":
    unittest.main()
