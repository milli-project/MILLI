"""Geometry and source correspondence of the S14/S29 withdrawal study."""

import json
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.core import ease
from tools.probe_scientific_withdrawal import attached, bottom, height, moves

STUDIES = Path(__file__).resolve().parents[1] / "docs/realism/studies"


class WithdrawalGeometry(unittest.TestCase):
    def test_tilted_cap_key_and_finger(self):
        m = mj.MjModel.from_xml_string("""
            <mujoco>
              <worldbody>
                <geom name="cap" type="cylinder" pos="0 0 10" size="1 2" euler="30 0 0"/>
                <body name="hand">
                  <geom name="pad" type="box" pos="0 0 8" size="1 2 3" euler="0 45 0"/>
                  <body>
                    <geom name="guard" type="box" pos="0 0 6" size="2 3 4"/>
                  </body>
                </body>
              </worldbody>
            </mujoco>
        """)
        d = mj.MjData(m)
        mj.mj_fwdPosition(m, d)
        self.assertAlmostEqual(height(m, d, [0])[0], 10 + 0.5 + np.sqrt(3))
        ids = attached(m, [m.body("hand").id])
        np.testing.assert_array_equal(ids, [1, 2])
        np.testing.assert_allclose(height(m, d, ids), [8 + np.sqrt(8), 10])
        centers = d.geom_xpos[ids, 2][None]
        up = d.geom_xmat[ids, 6:][None]
        self.assertAlmostEqual(bottom(m, ids[:1], centers, up)[0], 8 - np.sqrt(8))
        self.assertAlmostEqual(bottom(m, ids, centers, up)[0], 2)

    def test_mesh_support_uses_compiled_pose(self):
        m = mj.MjModel.from_xml_string("""
            <mujoco>
              <asset><mesh name="wedge" vertex="0 0 0  1 0 0  0 2 0  0 0 3"/></asset>
              <worldbody>
                <geom type="mesh" mesh="wedge" pos="0 0 5" euler="0 90 0"/>
              </worldbody>
            </mujoco>
        """)
        d = mj.MjData(m)
        mj.mj_fwdPosition(m, d)
        z = bottom(m, [0], d.geom_xpos[None, :, 2], d.geom_xmat[None, :, 6:])
        self.assertAlmostEqual(z[0], 4, places=6)

    def test_ramp_interval_and_missing_or_duplicate_segments(self):
        actions = np.zeros((45, 7))
        actions[4:39, -1] = (26 + 22 * ease(np.arange(35) / 34)) / 1000
        self.assertEqual(moves("S14", actions), [("probe", 0, 5, 39)])
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            moves("S14", np.tile(actions, (2, 1)))
        actions[5, -1] = 0.0
        with self.assertRaisesRegex(ValueError, "missing"):
            moves("S14", actions)

    def test_recorded_segments_match_accepted_native_packets(self):
        recorded = json.loads((STUDIES / "spatial-control.json").read_bytes())
        data = json.loads((STUDIES / "spatial-withdrawal.json").read_bytes())
        self.assertEqual(data["solver"], recorded["solver"])
        self.assertEqual((data["physics_hz"], data["control_hz"]), (2000, 50))
        native = {(r["key"], r["seed"]): r for r in recorded["native"]}
        self.assertCountEqual(
            [(r["key"], r["seed"]) for r in data["rows"]],
            [(key, seed) for key in ("S14", "S29") for seed in (0, 7, 13, 31)],
        )
        for row in data["rows"]:
            key, seed = row["key"], row["seed"]
            source = native[key, seed]
            with self.subTest(key=key, seed=seed):
                self.assertTrue(source["strict"])
                for field in ("compiled", "action_hash", "state_hash"):
                    self.assertEqual(row[field], source[field])
                self.assertRegex(row["dense_hash"], r"^[0-9a-f]{64}$")
                self.assertEqual(len(row["segments"]), 1 if key == "S14" else 5)
                for item in row["segments"]:
                    start, end = item["control_interval"]
                    self.assertLessEqual(end, source["controls"])
                    self.assertEqual(item["samples"], 40 * (end - start) + 1)
                    self.assertEqual(item["contact_samples"], 0)
                    if key == "S29":
                        np.testing.assert_allclose(item["top_range_mm"], [111.5, 111.5])
                        self.assertEqual(len(item["thread_advance_range_um"]), 2)
                    for field in (
                        "tcp_min_z_gap",
                        "finger_min_z_gap",
                        "mesh_min_z_gap",
                        "min_3d_to_top",
                    ):
                        self.assertTrue(40 * start <= item[field]["step"] <= 40 * end)
                        self.assertGreater(item[field]["mm"], 0)
                    distance = item["min_3d_to_top"]
                    self.assertLessEqual(distance["xy_mm"], distance["mm"])
                    self.assertLessEqual(item["finger_min_z_gap"]["mm"], distance["mm"])


if __name__ == "__main__":
    unittest.main()
