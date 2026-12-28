"""Tests for instrument scoring, with optional independent checks of measured traces.

Synthetic rows exercise decisions only. To add real-trace checks, point
SCIENTIFIC_REGRESSION_ROOT at a directory containing Sxx/measure.npz episodes.
These tests never modify episodes or inject state into a scored simulation.
"""

import os
import unittest
from pathlib import Path

import numpy as np

from engine.milli_scientific.evidence import Trace
from engine.milli_scientific.workcells import benchtest
from engine.milli_scientific.workcells.grading import load
from engine.milli_scientific.workcells.expanded import (
    height,
    kelvin,
    responses,
    reticle,
    scanner,
)


def fixture(key, intervals):
    module, scene = benchtest.setup(key)
    benchtest.Trial(scene)
    rows = {name: np.zeros(intervals + 1) for name in scene.units}

    def grade():
        measurements = np.column_stack([rows[k] for k in scene.units])
        trace = Trace(
            scene.units,
            np.full(intervals, 500_000),
            measurements[:-1],
            endpoint=measurements[-1],
            run_id="synthetic-unit",
        )
        return module.score(trace, scene)

    return rows, grade


class TemporalTests(unittest.TestCase):
    def test_height_zero_matches_live_clock_and_terminal_seat(self):
        from engine.milli_scientific.workcells.verification import check_evaluation

        v, grade = fixture("S15", 2400)
        v["speed"][1000] = 1
        v["clear"][:] = 0.2
        v["land15"][:900] = v["land15"][2000:] = 0.1
        v["land16"][1200:1700] = 0.1
        v["edge15"][:] = v["edge16"][:] = 0.5
        v["deflection"][:] = 0.06
        for field in ("dial_mm", "gauge", "high"):
            v[field][:] = 15.0
            v[field][1200:1700] = 16.0
        v["dial_mm"][400] = 15.006
        for n in (199, 200, 201):
            gauge = height.Instrument()
            gauge.ready(None, None)
            for field in ("zeroA", "zeroB", "up", "down"):
                v[field][200:200+n] = 1.0
            for offset in range(n):
                gauge.update_zero(offset * 0.0005, True, v["dial_mm"][200 + offset])
            gauge.update_zero(n * 0.0005, False, 99.0)
            result = grade()
            self.assertEqual(result["pass_task"], n == 201, result)
            self.assertEqual(result["zero_reference_mm"], gauge._reference)
            self.assertEqual(result["reset_count"], int(n == 201))
        self.assertEqual(result["seated_ms"][-1], 200)
        self.assertEqual(result["hold_ms"], 200)
        self.assertEqual(result["timing_revision"], "s15-clock-v2")
        self.assertTrue(result["last_seat_at_guard"])

        old = result.copy()
        del old["timing_revision"], old["last_seat_at_guard"]
        old["seated_ms"] = [450.0, 250.0, 200.5]
        check_evaluation({"key": "S15", "evaluation": old}, result)
        for changed in (dict(old, seated_ms=[450, 250, 201]), dict(old, reset_count=2),
                        dict(old, pass_task=False), dict(old, timing_revision="other")):
            with self.assertRaisesRegex(ValueError, "stored score"):
                check_evaluation({"key": "S15", "evaluation": changed}, result)
        v["up"][400] = 0.05
        rejected = grade()
        self.assertIn("zero", rejected["failures"])
        with self.assertRaisesRegex(ValueError, "s15-clock-v2"):
            check_evaluation({"key": "S15", "evaluation": old}, rejected)
        v["up"][400] = 1.0
        # 399 integrated samples plus the guard is only 199.5 ms.
        v["deflection"][2000] = 0.0
        self.assertIn("sequence", grade()["failures"])

    def test_hook_clock_and_unloading(self):
        v, grade = fixture("S17", 2800)
        v["held/barrel/grip"][:500] = 3
        v["held/sleeve/grip"][:500] = 12
        v["force/barrel/grip"][:500] = v["force/sleeve/grip"][:500] = 1.0
        v["pads"][:500] = 15
        v["opening"][:500] = 0.2
        v["y"][:150] = 3.0
        v["z"][:300] = -1.5
        v["clear"][:300] = 0.4
        v["retention"][500:] = 0.15
        v["nose_N"][500:] = v["lip_N"][500:] = 0.2
        profile = np.repeat(
            [0.025, 0.05, 0.075] + [0.10] * 16 + [0.075, 0.05, 0.025, 0, 0], 40
        )
        v["pull"][1200:2160] = profile
        result = grade()
        self.assertTrue(result["pass_task"], result)
        self.assertEqual(result["proof_ms"], 320)
        v["pull"][2100] = 0.01
        self.assertIn("proof_cycle", grade()["failures"])
        v["pull"][:] = 0
        v["pull"][-200:] = 0.1
        self.assertIn(
            "proof", grade()["failures"]
        )  # 199 intervals and a terminal guard.
        v["pull"][-201] = 0.1
        result = grade()
        self.assertNotIn("proof", result["failures"])
        self.assertIn("proof_cycle", result["failures"])
        self.assertIn("hold", result["failures"])

    def test_independent_slide_and_needle_gates(self):
        v, grade = fixture("S19", 1200)
        v["held/handle"][:] = v["pads"][:] = 3
        v["force/handle"][:] = 1
        for start, end, sign in ((0, 150, -1), (225, 375, 1), (500, 1201, 0)):
            v["touch"][start:end] = 0.2
            v["swing"][start:end] = v["delta"][start:end] = sign
        for feed, speed, expected in (
            (1.499, 0.0, True),
            (1.5, 0.0, False),
            (-1.5, 0.0, False),
            (0.0, 1.5, False),
        ):
            v["feed"][500:] = feed
            v["speed"][500:] = speed
            self.assertEqual(grade()["pass_task"], expected)
        t = np.arange(701) * 0.0005
        x = 0.08 * np.sin(40 * np.pi * t)
        v["delta"][500:] = v["position"][500:] = x
        v["speed"][500:] = 0.0
        v["feed"][500:] = np.gradient(x, 0.0005)
        result = grade()
        self.assertGreater(result["final_feed_peak_mm_s"], 10)
        self.assertIn("null", result["failures"])

    def test_scan_dropouts_not_hidden_by_grip(self):
        v, grade = fixture("S23", 8740)
        v["y"][:] = np.r_[np.linspace(-105, 105, 8401), np.full(340, 105.0)]
        v["pitch"][:] = 28
        v["z"][-340:] = 5
        v["dock"][0] = 0.2
        for n, release in (
            (0, False),
            (20, False),
            (21, False),
            (40, False),
            (40, True),
        ):
            v["held/grip"][:] = v["pads"][:] = 3
            v["force/grip"][:] = 1
            interval = slice(4800, 4800 + n)
            for shoe in ("left", "right"):
                v[shoe][:8401] = 0.1
                v[shoe][interval] = 0.0
            if release:
                v["held/grip"][interval] = v["pads"][interval] = v["force/grip"][
                    interval
                ] = 0
            result = grade()
            self.assertEqual(result["windows"], 7)
            self.assertGreater(result["coverage"], 0.99)
            self.assertEqual(result["longest_ms"], n / 2)
            self.assertEqual("lift" in result["failures"], n > 20)
            self.assertEqual("lost_grip" in result["failures"], release)
            self.assertEqual(result["pass_task"], n <= 20 and not release)


class InstrumentTests(unittest.TestCase):
    def test_reticle_reconstructed_from_pixels(self):
        for pitch in (9.92, 10, 10.25):
            scene = reticle.Instrument(pitch=pitch)
            self.assertAlmostEqual(
                reticle.optical_pitch(scene, 0.15), pitch, delta=0.01
            )
        with self.assertRaises(ValueError):
            reticle.Instrument(pitch=0)

    def test_zero_latch_ignores_duplicate_reads(self):
        gauge = height.Instrument()
        gauge.ready(None, None)
        for i in range(3):
            gauge.update_zero(0.0, True, 14.8)
        gauge.update_zero(0.0995, True, 14.81)
        self.assertIsNone(gauge._reference)
        gauge.update_zero(0.1, True, 14.82)
        gauge.update_zero(0.2, True, 14.83)
        self.assertEqual(gauge._reference, 14.82)
        gauge.update_zero(0.3, False, 16.0)
        self.assertEqual(gauge._reference, 14.82)
        gauge.update_zero(0.0, False, 14.0)
        self.assertIsNone(gauge._reference)

    def test_liftoff_reference_and_foot(self):
        row = dict(count=4, angle=0, axis_deg=0, foil_N=0.3, steel_N=0, pz=21.12)
        self.assertEqual(responses.film(row, 21), 120)
        row.update(pz=21.0, foil_N=0, steel_N=0.3)
        self.assertEqual(responses.film(row, 21), 0)
        row["count"] = 3
        self.assertIsNone(responses.film(row, 21))

    def test_coupon_and_kelvin(self):
        self.assertIsNone(
            responses.two_wire(dict(correct0=0.0, correct1=0.3))["resistance_ohm"]
        )
        measured = responses.two_wire(dict(correct0=0.3, correct1=0.3))
        self.assertAlmostEqual(measured["resistance_ohm"], 0.004)
        lighter = responses.two_wire(dict(correct0=0.1, correct1=0.1))
        self.assertGreater(lighter["resistance_ohm"], measured["resistance_ohm"])
        tags = [kelvin.branch(k, j) for k in kelvin.HEADS for j in kelvin.SIDES]
        row = {k: 0.3 for k in tags}
        row.update({k + "/fault": 0 for k in tags})
        ref = responses.four_wire(row, tags, None)
        self.assertAlmostEqual(ref["resistance_mohm"], 10.0)
        row[tags[0]] = 0.05
        probe = responses.four_wire(row, tags, None)
        self.assertGreater(probe["source_mv"], ref["source_mv"])
        self.assertAlmostEqual(probe["sense_mv"], ref["sense_mv"])
        self.assertIsNone(responses.four_wire(row, tags, tags[2])["sense_mv"])

    def test_park_guides_are_real_and_optional(self):
        for install in (True, False):
            _, scene = benchtest.setup("S18", variant={"park_guides": install})
            trial = benchtest.Trial(scene)
            geoms = [
                trial.m.geom(i)
                for i in range(trial.m.ngeom)
                if "/park_stop" in trial.m.geom(i).name
            ]
            self.assertEqual(len(geoms), 4 if install else 0)
            for stop in geoms:
                self.assertNotEqual(stop.contype[0], 0)
                self.assertAlmostEqual(stop.size[2] * 2000, 51.60)
            self.assertIsNone(scene.indicate(trial.m, trial.d)["sense_mv"])

    def test_scan_anomaly_and_liftoff(self):
        row = dict(
            lx=-14.0, rx=14.0, lz=0.0, rz=0.0, y=0.0, left=0.1, right=0.1, tilt=0.0
        )

        def sample():
            return responses.scan(row, scanner.CENTERS, scanner.HEAD_RADIUS, 3, 0.35)

        self.assertAlmostEqual(sample()["in_phase"], 0.65)
        row["y"] = -2.0
        a = sample()
        row["y"] = 2.0
        b = sample()
        self.assertGreater(b["quadrature"], 0.0)
        self.assertEqual(-a["quadrature"], b["quadrature"])
        row["rz"] = 0.5
        self.assertLess(sample()["in_phase"], b["in_phase"])
        row["right"] = 0.0
        self.assertFalse(sample()["signal_valid"])
        self.assertIsNone(sample()["in_phase"])


ROOT = os.environ.get("SCIENTIFIC_REGRESSION_ROOT")


@unittest.skipUnless(ROOT, "set SCIENTIFIC_REGRESSION_ROOT to add measured-trace tests")
class MeasuredTests(unittest.TestCase):
    def example(self, key):
        module, scene = benchtest.setup(key)
        t = load(Path(ROOT) / key / "measure.npz")
        benchtest.Trial(scene)
        baseline = module.score(t, scene)
        self.assertTrue(baseline["pass_task"], (key, baseline))
        return module, scene, t

    def test_reference_and_perturbed(self):
        for key in (
            "S08",
            "S13",
            "S14",
            "S15",
            "S16",
            "S17",
            "S18",
            "S19",
            "S20",
            "S23",
        ):
            with self.subTest(key=key):
                module, scene, trace = self.example(key)
                v = {k: trace.samples[:, j] for k, j in trace.index.items()}
                if key == "S08":
                    scene.pitch = 10.3
                    reason = "optical_scale"
                elif key in ("S13", "S15"):
                    interval = slice(
                        int(np.argmax(v["upper_N" if key == "S13" else "land15"])), None
                    )
                    v["travel"][interval] += 0.025
                    reason = "drag" if key == "S13" else "scrape"
                elif key == "S17":
                    start = int(np.flatnonzero(v["pull"] >= 0.09999)[0])
                    stop = start + 199
                    trace = Trace(
                        trace.units,
                        trace.dt_ns[:stop],
                        trace.samples[:stop],
                        endpoint=trace.samples[stop],
                    )
                    reason = "proof"
                elif key == "S19":
                    v["feed"][-600:] = 1.51
                    reason = "null"
                elif key == "S20":
                    i = np.flatnonzero((v["wall_a"] + v["wall_b"]) > 0.00035)
                    v["wall_a"][i[1:]] = v["wall_b"][i[1:]] = 0.0
                    reason = "no_drive"
                elif key == "S23":
                    start = int(np.argmin(abs(v["y"] - 15.0)))
                    band = slice(start, start + 40)
                    for name in ("left", "right", "held/grip", "force/grip"):
                        v[name][band] = 0.0
                    reason = "lift"
                else:
                    continue
                grade = module.score(trace, scene)
                self.assertIn(reason, grade["failures"], (key, grade))


if __name__ == "__main__":
    unittest.main()
