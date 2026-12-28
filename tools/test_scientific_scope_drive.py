"""Validate S07–S10 handwheel solids separately from their reflected drive inertia."""

import itertools
import json
import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from engine.milli_scientific.workcells.grading import load
from engine.milli_scientific.workcells.verification import verify_pack
from tools import probe_scientific_scope_drive as drive
from tools.scientific_inertial_replay import compare_intervals


class Wheel(unittest.TestCase):
    def test_substep_drift_does_not_hide_between_command_frames(self):
        with TemporaryDirectory() as folder:
            a, b = Path(folder) / "a", Path(folder) / "b"
            q = np.zeros((41, 1))
            for p in (a, b):
                p.mkdir()
                np.savez(p / "dense.npz", q=q)
            q[17, 0] = 1e-10
            np.savez(b / "dense.npz", q=q)
            with self.assertRaisesRegex(ValueError, "dense.npz/q"):
                compare_intervals(a, b)

    def test_drawing_alone_cannot_identify_the_solver_reset(self):
        old = {"compiled": "wheel", "initial_sha256": "old", "hz": 50}
        self.assertTrue(drive.matching_setup(old, old))
        self.assertFalse(drive.matching_setup(old, {**old, "compiled": "different"}))
        with self.assertRaisesRegex(ValueError, "different reset"):
            drive.matching_setup(old, {**old, "initial_sha256": "different"})

    def test_uniform_reference_by_triangle_integration(self):
        solids = [
            trimesh.creation.cylinder(radius=22, height=5, sections=1024),
            trimesh.creation.cylinder(radius=7, height=1.5, sections=1024),
            trimesh.creation.box(extents=[18, 18, 22]),
        ]
        for piece, z in zip(solids, (-15, -11.75, 0), strict=True):
            piece.apply_translation([0, 0, z])
            self.assertTrue(piece.is_volume)
        for a, b in itertools.pairwise(solids):
            self.assertEqual(a.bounds[1, 2], b.bounds[0, 2])
        unit = trimesh.util.concatenate(solids)
        expected = unit.moment_inertia[2, 2] * 53e-9 / unit.volume
        ref = drive.solid(drive.bench("S08"), "eyering")
        np.testing.assert_allclose(ref["volume_mm3"], unit.volume, rtol=1e-5)
        np.testing.assert_allclose(ref["uniform_kg_m2"], expected, rtol=1e-5)
        np.testing.assert_allclose(ref["uniform_z_mm"], unit.center_mass[2], rtol=1e-5)
        np.testing.assert_allclose(ref["uniform_part_limits_kg_m2"], 53e-9 * np.array([24.5, 242]))

    def test_step_overlap_is_detected(self):
        m = drive.bench("S08")
        m.geom("longitudinal/stem").pos[2] -= 1e-4
        with self.assertRaisesRegex(ValueError, "overlap"):
            drive.solid(m, "longitudinal")

    def test_opposed_couples_cancel_drag_in_both_directions(self):
        count = 0
        for cell in drive.CELLS:
            for key, wheel in drive.survey(cell).items():
                with self.subTest(cell=cell, wheel=key):
                    count += 1
                    g = wheel["solid"]
                    expected = g["axial_kg_m2"] + g["armature_kg_m2"]
                    forward, reverse = wheel["couple"]
                    for data in (forward, reverse):
                        self.assertAlmostEqual(data["couple_Nm"], 0.00225)
                        self.assertAlmostEqual(data["inferred_kg_m2"] / expected, 1, places=9)
                    np.testing.assert_allclose(
                        forward["negative_positive_acc_rad_s2"],
                        -np.array(reverse["negative_positive_acc_rad_s2"])[::-1],
                    )
        self.assertEqual(count, 16)

    def test_unexcited_channel_is_not_measured_zero(self):
        history = np.zeros((10, 4))
        held = np.zeros(10, dtype=bool)
        history[5:, 1] = 90
        history[5:, 0] = 0.0018
        self.assertIsNone(drive.response(history, held)["fit"])
        held[:5] = True
        self.assertIsNone(drive.response(history, held)["fit"])
        held[5:] = True
        self.assertAlmostEqual(drive.response(history, held)["fit"]["effective_kg_m2"], 2e-5)


@unittest.skipUnless(os.getenv("SCOPE_DRIVE_ROOT"), "set SCOPE_DRIVE_ROOT for the eight replays")
class Campaign(unittest.TestCase):
    def test_split_nut_sensitivity_uses_the_same_dense_record(self):
        root = Path(os.environ["SCOPE_DRIVE_ROOT"]) / "S08"
        for label in ("before", "after"):
            solved = json.loads((root / f"solver-{label}.json").read_bytes())
            playback = json.loads((root / f"{label}.json").read_bytes())["S08"]["replay"]
            self.assertEqual(solved["model"], playback["model"])
            self.assertEqual(solved["source_actions"], playback["actions"])
            self.assertEqual(solved["physics_steps"], playback["steps"])
            trials = solved["trials"]
            self.assertTrue(trials[0]["same_positions"])
            self.assertEqual(trials[0]["max_stage_path_delta_um"], 0)
            self.assertAlmostEqual(
                max(trials[0]["nut_xy_span_um"]), playback["score"]["play_um"], places=12
            )
            self.assertEqual(trials[0]["tolerance"], solved["initial_tolerance"])
            for r in trials:
                self.assertLess(r["max_iterations"], solved["iterations"])
            strict = [r for r in trials if r["tolerance"] <= 1e-16 and r["warmstart"]]
            self.assertEqual(len(strict), 2)
            np.testing.assert_allclose(
                strict[0]["nut_xy_span_um"], strict[1]["nut_xy_span_um"], rtol=0.01
            )
            self.assertLess(max(strict[-1]["nut_xy_span_um"]), max(trials[0]["nut_xy_span_um"]))

    def test_bidirectional_travel_and_recorded_nut_motion(self):
        root = Path(os.environ["SCOPE_DRIVE_ROOT"]) / "S08"
        peaks = {}
        for label in ("before", "after"):
            row = json.loads((root / f"return-{label}.json").read_bytes())["S08"]["return"]
            (path,) = (root / label / "S08").glob("S08-*")
            self.assertEqual(row["preload"], drive.preload(load(path / "measure.npz")))
            ep = json.loads((path / "episode.json").read_bytes())
            self.assertEqual(row["model"], ep["identity"]["compiled"])
            self.assertEqual(
                max(v["span_um"] for v in row["preload"].values()), ep["evaluation"]["play_um"]
            )
            peaks[label] = {}
            for pulse in row["reversals"]:
                key = (pulse["step_us"], pulse["initial_sign"])
                self.assertNotIn(key, peaks[label])
                peaks[label][key] = pulse["peak_um"]
                self.assertLess(abs(pulse["return_um"]), 1e-5)
                self.assertLess(pulse["max_transfer_error_um"], 0.01)
                self.assertAlmostEqual(pulse["peak_deg"], pulse["peak_um"], delta=0.01)
            self.assertEqual(len(peaks[label]), 8)
        self.assertEqual(peaks["before"].keys(), peaks["after"].keys())
        for k, original in peaks["before"].items():
            self.assertGreater(peaks["after"][k], original)

    def test_all_replays(self):
        root = Path(os.environ["SCOPE_DRIVE_ROOT"])
        for cell, module in drive.CELLS.items():
            with self.subTest(cell=cell):
                baseline = None
                for label in ("before", "after"):
                    folder = root / cell / label
                    result = json.loads(folder.with_suffix(".json").read_bytes())[cell]
                    report = result["replay"]
                    (path,) = (folder / cell).glob(f"{cell}-*")
                    ep = verify_pack(path)
                    self.assertEqual(report["model"], ep["identity"]["compiled"])
                    self.assertEqual(report["actions"], ep["action_hash"])
                    self.assertEqual(report["states"], ep["state_hash"])
                    self.assertEqual(report["score"], ep["evaluation"])
                    self.assertTrue(report["strict"])
                    if baseline is None:
                        baseline = report
                        self.assertEqual(report["model"], report["source_model"])
                        self.assertEqual(report["states"], report["source_states"])
                    else:
                        for k in ("actions", "source_model", "source_states", "steps"):
                            self.assertEqual(report[k], baseline[k])
                        self.assertNotEqual(report["model"], baseline["model"])
                        self.assertNotEqual(report["states"], baseline["states"])
                    trace = load(path / "measure.npz")
                    with np.load(folder / cell / "drive.npz", allow_pickle=False) as raw:
                        names = raw["names"].tolist()
                        data = raw["torque_acc_angle_speed"]
                    self.assertEqual(names, list(module.KEYS))
                    self.assertEqual(data.shape, (report["steps"], len(names), 4))
                    for i, name in enumerate(names):
                        shape = result["wheels"][name]["solid"]
                        ratio = shape["z_variance_mm2"] / shape["variance_bound_mm2"]
                        if label == "before":
                            self.assertGreater(ratio, 5)
                        else:
                            self.assertLess(ratio, 1)
                        touch = trace.samples[:, trace.index[f"held/{name}/grip"]] > 0
                        measured = drive.response(data[:, i], touch)
                        self.assertEqual(measured, report["wheels"][name])
                        self.assertIsNotNone(measured["fit"])
                        np.testing.assert_allclose(
                            measured["fit"]["effective_kg_m2"],
                            shape["axial_kg_m2"] + shape["armature_kg_m2"],
                            rtol=0.001,
                        )
