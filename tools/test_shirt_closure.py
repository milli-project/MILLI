"""Geometry, visibility and replay guards for the reference shirt closure."""

import itertools
import json
import unittest
from contextlib import closing
from pathlib import Path

import numpy as np

import milli_sim
from tools.check_shirt_closure import KEY, MOTIONS, RESETS, inspect, motion, reset

DOCS = Path(__file__).resolve().parents[1] / "docs/realism"


def evidence(arm):
    rows = (DOCS / "shirt-closure.jsonl").read_text(encoding="utf-8").splitlines()
    return [r for r in map(json.loads, rows) if r["arm"] == arm]


class ShirtClosureTests(unittest.TestCase):
    def test_hinge_and_seams(self):
        with milli_sim.session():
            from milli_living.shirt import FACING, GAP, RIB, SLOT
            from milli_living.shirt_binding import deform

        for side in (-1, 1):
            x = side * np.linspace(GAP / 2, FACING / 2, 401)
            flat = np.column_stack((x, np.zeros((len(x), 2))))
            pivot = np.array([side * RIB, 0.0, 0.0])
            np.testing.assert_allclose(deform(flat, side, pivot, np.eye(3)), flat)
            for angle in (-0.75, 0.75):
                c, s = np.cos(angle), side * np.sin(angle)
                rotation = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
                for slide in (-0.035, 0.0, 5.94, 6.71):
                    hinge = pivot + [side * slide, 0, 0]
                    actual = deform(flat, side, hinge, rotation)
                    # Even the largest observed failed stroke preserves the
                    # order of material points from the lip to the seam.
                    self.assertTrue(np.all(np.diff(side * actual[:, 0]) > 0))
                    fixed = np.abs(x) >= FACING / 2 - 1.46
                    np.testing.assert_allclose(actual[fixed], flat[fixed], atol=1e-12)
                    edge = flat[np.abs(x) <= RIB] + [0, 0, 0.487]
                    np.testing.assert_allclose(
                        deform(edge, side, hinge, rotation), (edge - pivot) @ rotation.T + hinge
                    )
                    for end in (-1, 1):
                        tack = flat + [0, end * SLOT / 2, 0]
                        np.testing.assert_allclose(deform(tack, side, hinge, rotation), tack)

    def test_sewing_envelope(self):
        with milli_sim.session():
            from milli_living.shirt import GAP, THICK, THREAD_R
            from milli_living.shirt_binding import edges, sewing

        for side in (-1, 1):
            for line, radius in edges(side):
                middle = np.abs(line[:, 1]) < 5.875
                if middle.any():
                    self.assertGreaterEqual((side * line[middle, 0]).min() - radius, GAP / 2 - 1e-9)
                else:
                    self.assertGreater((side * line[:, 1]).min() - radius, 7.5)
        passes = 0
        for path, radius in sewing():
            self.assertLessEqual(path[:, 2].max() + radius, THICK / 2)
            shank = path[:, 2] - radius <= -THICK / 2
            self.assertLessEqual(np.linalg.norm(path[shank, :2], axis=1).max() + radius, THREAD_R)
            # Each upper strand goes into one hole and out of another.
            holes = np.array([[2, 0], [0, 2], [-2, 0], [0, -2]])
            for start, end in itertools.pairwise(path):
                if start[2] * end[2] < 0:
                    u = -start[2] / (end[2] - start[2])
                    crossing = ((1 - u) * start + u * end)[:2]
                    self.assertLess(np.linalg.norm(holes - crossing, axis=1).min() + radius, 1.0)
                    passes += 1
        self.assertEqual(passes, 12)

    def test_tilted_support_and_thickness(self):
        with milli_sim.session():
            from milli_living.shirt_binding import allowance, deform, rows

        axis = np.array([0.0, 0.0, 1.0])
        for side in (-1, 1):
            pressed = np.array([0.0, side * 2.04, 0.0])
            clear = pressed + [0, 0, 3]
            lengths, relief = allowance(pressed, axis)
            self.assertGreater(side * (relief[1] - relief[0]), 0)
            self.assertLess(side * (lengths[1] - lengths[0]), 0)
            np.testing.assert_allclose(allowance(clear, axis)[1], 0)
            y = rows()
            flat = np.column_stack((np.ones_like(y), y, np.zeros_like(y)))
            coords = deform(flat, 1, np.array([7.5, 0, 0]), np.eye(3), (pressed, axis))
            self.assertTrue(np.all(np.diff(coords[:, 1]) > 0))
            self.assertLessEqual(np.abs(coords[:, 1] - y).max(), 0.1)
            np.testing.assert_allclose(coords[np.abs(y) <= 6.85], flat[np.abs(y) <= 6.85])

            # A tilted 2 mm thick rim loads the end off centre. At that
            # position the edge still needs room to turn past the rim.
            tilted = np.array([side * 0.6, 0.0, 0.8])
            center = np.array([3.0 * side, 2.02 * side, 1.35])
            end = side * np.array([[3.6, 7.5, 0], [14.54, 7.5, 0]])
            hinge = np.array([side * 7.5, 0, 0])
            actual = deform(end, side, hinge, np.eye(3), (center, tilted))
            self.assertGreater(side * actual[0, 1], abs(center[1]) + 5.5 + 0.03)
            self.assertLessEqual(side * actual[0, 1], 7.6)
            np.testing.assert_allclose(actual[1], end[1])

        surface = np.array([[2, 0, 0.525], [2, 0, -0.525], [8, 0, 0.525], [8, 0, -0.525]])
        for z in (1.45, -1.45):
            pose = np.array([0.0, 0.0, z]), axis
            updated = deform(surface, 1, np.array([7.5, 0, 0]), np.eye(3), pose)
            np.testing.assert_allclose(updated[:2, 2], [0.445, -0.445], atol=0.0003)
            np.testing.assert_allclose(updated[:2].mean(axis=0), surface[:2].mean(axis=0))
            np.testing.assert_allclose(updated[2:], surface[2:])

    def test_initial_occlusion(self):
        rows = evidence("ac")
        self.assertEqual([r["seed"] for r in rows], RESETS)
        for row in rows:
            for camera in (row["head"], row["reference"]["local_head"]):
                for view in camera.values():
                    self.assertGreater(view["silhouette_px"], 0)
                    self.assertEqual(view["visible_px"] < view["silhouette_px"], row["draped"])
        hidden = next(r for r in rows if r["seed"] == 4)["head"]["640"]
        self.assertEqual((hidden["visible_px"], hidden["silhouette_px"]), (1, 49))
        self.assertEqual(hidden["blockers"], {"lip-1": 35, "lip1": 10, "facing": 3})

    def test_examples_and_ablation(self):
        rows = evidence("piper")
        self.assertEqual(
            [(r["seed"], r["fault"]) for r in rows], [(s, f) for s in MOTIONS for f in ("", "press")]
        )
        for seed in MOTIONS:
            normal, control = [r for r in rows if r["seed"] == seed]
            self.assertEqual(normal["physical_reset_sha256"], control["physical_reset_sha256"])
            self.assertFalse(control["success"])
            for result in (normal, control):
                self.assertTrue(result["geometry_valid"] and result["released"])
                self.assertGreater(result["disc_lip_steps"], 0)
                self.assertGreater(result["hand_steps"], 0)
                previous, current = result["reference-r1"], result["reference"]
                for name in ("cloth", "normal", "cord_tangent", "tip", "seam"):
                    self.assertLess(current[name + "_error_mm"], 0.001)
                self.assertLess(current["cord_error_mm"], 0.125)
                self.assertGreaterEqual(current["min_lip_thickness_mm"], 0.787)
                self.assertLessEqual(current["max_tack_give_mm"], 0.1001)
                self.assertLess(current["peak_fabric_in_disc_mm"], 0.001)
                self.assertGreater(result["loaded_points"], 0)
                scan = current["mesh_scan"]
                self.assertEqual(scan["frames"], result["steps"] + 1)
                self.assertEqual(scan["nonadjacent_frames"], 0)
                self.assertEqual(scan["disc_frames"], 0)
                self.assertEqual(scan["thread_checks"], current["thread_overlap_frames"])
                self.assertTrue(all(c["loaded_shank_depth_mm"] > 0 for c in scan["thread_contacts"]))
                self.assertLess(current["peak_thread_in_lip_mm"], previous["peak_thread_in_lip_mm"])
            if seed == 3:
                self.assertTrue(normal["through"] and not normal["retained"])
                self.assertGreater(normal["disc_low_mm"], 0.525)
                self.assertGreater(max(normal["spread_mm"]), 0.39)
                self.assertTrue(normal["reference"]["mesh_scan"]["thread_contacts"])
            if seed == 4:
                self.assertGreater(normal["end_load_fraction"], 0.8)
                self.assertLess(normal["reference"]["loaded_rms_mm"], 0.05)
                self.assertGreater(normal["reference-r1"]["loaded_rms_mm"], 1.0)
            if seed == 5:
                self.assertTrue(normal["through"] and not normal["retained"])
                self.assertLess(normal["disc_low_mm"], 0)
            if seed == 41:
                self.assertTrue(normal["retained"] and normal["success"])
                self.assertGreaterEqual(normal["stable_s"], 0.2)
                self.assertGreater(normal["released_retained_steps"], 0)
                self.assertGreater(normal["reference-r1"]["retained_thread_in_lip_mm"], 0.4)
                self.assertEqual(normal["reference"]["retained_thread_in_lip_mm"], 0.0)
                self.assertFalse(control["through"] or control["retained"])

    @unittest.skipUnless(milli_sim.RGB_PYTHON.is_file(), "Blender geometry requires MILLI RGB support")
    def test_live_mesh_probe(self):
        with milli_sim.session():
            from milli_living import task

            with closing(task(KEY, "ac").open("proprio", hz=20, horizon=1)) as env:
                rows = [reset(env, seed) for seed in (0, 4)]
        inspect(rows, ("realistic", "reference-r1", "reference"), scan_reference=True)
        clear, draped = rows
        for row in rows:
            self.assertEqual(row["realistic"], row["reference-r1"])
        self.assertEqual(
            clear["reference"]["local_head"]["640"]["visible_px"],
            clear["reference"]["local_head"]["640"]["silhouette_px"],
        )
        self.assertLess(draped["reference"]["cloth_error_mm"], 0.001)
        self.assertGreater(draped["reference-r1"]["cloth_error_mm"], 0.1)
        self.assertLess(draped["reference"]["local_head"]["640"]["visible_px"], 4)

    @unittest.skipUnless(milli_sim.RGB_PYTHON.is_file(), "Blender geometry requires MILLI RGB support")
    def test_live_loaded_mesh(self):
        with milli_sim.session():
            from milli_living import task

            with closing(task(KEY, "piper").open("proprio", hz=50)) as env:
                rows = [motion(env, seed, "") for seed in (4, 12, 41)]
        # Include the transient corner contact and subsequent overtravel
        # uncovered between the peak load and the last frame in trial 12.
        for row in rows:
            frames = row["frames"]
            peak = max(
                range(1, len(frames)),
                key=lambda i: max(
                    (p[-1] for points in frames[i]["loads"].values() for p in points), default=0.0
                ),
            )
            samples = {peak, len(frames) - 1}
            if row["seed"] == 12:
                samples.update((173, 199))
            selected = sorted(samples)
            row["frames"] = [frames[i] for i in selected]
            row["loaded_shank_depth_mm"] = [row["loaded_shank_depth_mm"][i] for i in selected]
            row["released_retained_steps"] = [
                j for j, i in enumerate(selected) if i in row["released_retained_steps"]
            ]
        inspect(rows, scan_reference=True)
        damaged, offset, fastened = rows
        self.assertTrue(damaged["damaged"] and offset["damaged"] and fastened["success"])
        for row in rows:
            before, after = row["reference-r1"], row["reference"]
            self.assertLess(after["loaded_rms_mm"], before["loaded_rms_mm"])
            self.assertLess(after["loaded_rms_mm"], 0.2)
            self.assertEqual(after["mesh_scan"]["disc_frames"], 0)
            self.assertEqual(after["mesh_scan"]["nonadjacent_frames"], 0)
        self.assertEqual(fastened["reference"]["retained_thread_in_lip_mm"], 0.0)


if __name__ == "__main__":
    unittest.main()
