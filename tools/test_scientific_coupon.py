"""Independent geometry and force closure checks for the S22 specimen."""

import json
import os
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np
import trimesh

from engine.milli_scientific.workcells.verification import verify_pack
from tools import probe_scientific_coupon as probe


class Coupon(unittest.TestCase):
    def test_collision_partition_matches_source_solid(self):
        # Reconstruct the compiled solids independently of both STL integration
        # and the engine's assigned mass tensor. Adjacent parts share only faces.
        m = probe.isolated()
        pieces = []
        for g in range(m.ngeom):
            if m.geom_type[g] == mj.mjtGeom.mjGEOM_BOX:
                solid = trimesh.creation.box(extents=m.geom_size[g] * 2)
            else:
                self.assertEqual(m.geom_type[g], mj.mjtGeom.mjGEOM_MESH)
                a = m.geom_dataid[g]
                i, j = m.mesh_vertadr[a], m.mesh_faceadr[a]
                solid = trimesh.Trimesh(
                    vertices=m.mesh_vert[i : i + m.mesh_vertnum[a]],
                    faces=m.mesh_face[j : j + m.mesh_facenum[a]],
                    process=False,
                )
            transform = np.eye(4)
            transform[:3, :3] = probe.axes(m.geom_quat[g])
            transform[:3, 3] = m.geom_pos[g]
            solid.apply_transform(transform)
            self.assertTrue(solid.is_volume)
            pieces.append(solid)
        self.assertEqual(len(pieces), 21)
        combined = trimesh.util.concatenate(pieces)
        volume, size, tensor = probe.reference()
        self.assertAlmostEqual(combined.volume * 1e9, volume, delta=0.001)
        np.testing.assert_allclose(combined.extents * 1000, size, rtol=1e-7)
        np.testing.assert_allclose(combined.center_mass, 0, atol=1e-10)
        measured = combined.moment_inertia * (probe.MASS / combined.volume)
        np.testing.assert_allclose(measured, tensor, rtol=1e-6, atol=1e-16)

    def test_torque_is_applied_about_each_axis(self):
        r = probe.impulse()
        expected = r["torque_Nm"] * r["duration_s"] / np.array(r["compiled_kg_m2"])
        np.testing.assert_allclose(r["speed_rad_s"], expected, rtol=1e-10)
        self.assertLess(r["max_cross_axis_rad_s"], 1e-12)

    def test_proof_is_not_a_substitute_for_transmitted_load(self):
        u = np.repeat([0.25, 0.5, 0.75] + [1.0] * 16 + [0.75, 0.50, 0.25, 0.0, 0.0], 40)
        weight = probe.MASS * 9.81
        data = np.stack([u, u, u * -1 + weight, np.zeros_like(u)], axis=1)
        a = probe.proof(data)
        self.assertLess(a["max_imbalance_N"], 1e-14)
        data[210, 2] -= weight
        b = probe.proof(data)
        self.assertEqual(a["load_N"], b["load_N"])
        self.assertAlmostEqual(b["max_imbalance_N"], weight)
        data[440, 0] = 0
        with self.assertRaisesRegex(ValueError, "proof schedule"):
            probe.proof(data)


@unittest.skipUnless(
    os.getenv("S22_DYNAMICS_ROOT"), "set S22_DYNAMICS_ROOT for paired control history"
)
class PairedDynamics(unittest.TestCase):
    def test_trajectory_and_proof(self):
        root = Path(os.environ["S22_DYNAMICS_ROOT"])
        a, b = [json.loads((root / (name + ".json")).read_bytes()) for name in ("before", "after")]
        self.assertTrue(all(-0.23 < x < -0.21 for x in a["impulse"]["inertia_relative_error"]))
        self.assertTrue(all(0.27 < x < 0.29 for x in a["impulse"]["speed_relative_error"]))
        for key in ("inertia_relative_error", "speed_relative_error"):
            np.testing.assert_allclose(b["impulse"][key], 0, atol=1e-10)
        self.assertEqual(len(a["tray"]), 6)
        for old, new in zip(a["tray"], b["tray"], strict=True):
            self.assertEqual(old["tilt_deg"], new["tilt_deg"])
            self.assertAlmostEqual(
                old["inertia_relative_error"], a["impulse"]["inertia_relative_error"][1], places=9
            )
            self.assertAlmostEqual(new["inertia_relative_error"], 0, places=9)
            self.assertGreater(old["peak_200ms_rad_s"], new["peak_200ms_rad_s"])
        ref = a["replay"]
        self.assertTrue(ref["same_model"] and ref["same_states"])
        self.assertNotEqual(ref["model"], b["replay"]["model"])
        self.assertNotEqual(ref["states"], b["replay"]["states"])
        for name, row in (("before", ref), ("after", b["replay"])):
            self.assertTrue(row["strict"])
            self.assertEqual(row["steps"], 48640)
            self.assertEqual(row["actions"], ref["actions"])
            (path,) = (root / name).glob("S22-*")
            ep = verify_pack(path)
            self.assertEqual(ep["identity"]["compiled"], row["model"])
            self.assertEqual(ep["state_hash"], row["states"])
            self.assertEqual(ep["action_hash"], row["actions"])
            with np.load(root / name / "proof.npz", allow_pickle=False) as data:
                actual = probe.proof(data["load_upper_lower_acc"])
            self.assertEqual(actual, row["proof"])
            self.assertLess(actual["max_imbalance_N"], 1e-8)
            self.assertEqual(actual["plateau_steps"], 640)
            self.assertGreater(actual["upper_range_N"][0], 0.98)
            self.assertLess(actual["lower_range_N"][1], -0.93)


if __name__ == "__main__":
    unittest.main()
