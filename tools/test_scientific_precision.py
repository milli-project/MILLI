"""Compiled S02 contacts and internal geometry checks, independent of archived runs."""

from itertools import combinations, product
import unittest

import mujoco as mj
import numpy as np

from engine.milli_scientific.evidence import Trace
from engine.milli_scientific.workcells.core import Trial, rot
from engine.milli_scientific.workcells.expanded import carriers
from engine.milli_scientific.workcells.interface_audit import audit_internal, internal_pairs
from engine.milli_scientific.workcells.skin import rig_mask


def box_bounds(m, d, name):
    geom = m.geom(name)
    center = 1000 * d.geom_xpos[geom.id]
    extent = 1000 * (np.abs(d.geom_xmat[geom.id].reshape(3, 3)) @ geom.size)
    return center - extent, center + extent


def pair(m, a, b):
    return tuple(sorted((m.geom(a).id, m.geom(b).id)))


class CarrierContactTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bench = Trial(carriers.Instrument())

    def setUp(self):
        self.m = self.bench.m
        self.d = mj.MjData(self.m)
        self.d.qpos[:] = self.bench.d.qpos
        mj.mj_forward(self.m, self.d)

    def glass_over_guide(self, name, slot, gap_mm):
        # Lay the cassette across the guide, glass down. Both heavy frame
        # edges clear the guide so no other cassette surface carries load.
        m, d = self.m, self.d
        guide = slot + "/guide-left"
        half_z = m.geom(guide).size[2] + m.geom(name + "/glass").size[0]
        pose = d.joint(name + "/free").qpos
        pose[:3] = d.geom(guide).xpos + [0.018, 0, half_z + gap_mm * 0.001]
        mj.mju_mat2Quat(pose[3:], rot("y", -90).ravel())
        mj.mj_forward(m, d)
        return self.bench.scene.read(m, d)

    def test_glass_on_each_slot_including_swapped_cassettes(self):
        m, d, scene = self.m, self.d, self.bench.scene
        for name, slot in product(carriers.KINDS, repeat=2):
            with self.subTest(cassette=name, slot=slot):
                d.qpos[:] = self.bench.d.qpos
                channel = name + "/glass-load"
                clear = self.glass_over_guide(name, slot, 0.010)
                self.assertEqual(clear[channel], 0)
                loaded = self.glass_over_guide(name, slot, -0.002)
                self.assertLess(loaded["internal"], scene.internal_limit)
                self.assertGreater(loaded[channel], 1e-6)
                other = next(k for k in carriers.KINDS if k != name)
                self.assertEqual(loaded[other + "/glass-load"], 0)
                target = pair(m, name + "/glass", slot + "/guide-left")
                force = np.zeros(6)
                total = 0.0
                for i, c in enumerate(d.contact):
                    if tuple(sorted(c.geom)) == target:
                        mj.mj_contactForce(m, d, i, force)
                        total += force[0]
                self.assertAlmostEqual(total, loaded[channel])
                # A brief contact followed by a clear endpoint must still be
                # reported. Only the glass-specific failure is under test.
                for row, expected in ((clear, False), (loaded, True)):
                    trace = Trace(
                        scene.units,
                        [500000],
                        [[row[field] for field in scene.units]],
                        endpoint=[clear[field] for field in scene.units],
                    )
                    score = carriers.score(trace, scene)
                    self.assertEqual(name + "/glass_contact" in score["failures"], expected)

    def test_protected_parts_are_registered_on_both_sides(self):
        m, scene = self.m, self.bench.scene
        candidates = set(internal_pairs(m, rig_mask(m, scene)))
        for name, slot in product(carriers.KINDS, repeat=2):
            guards = [f"{stem}-{side}" for stem in ("guide", "ledge") for side in ("left", "right")]
            for t, u in product((-1, 1), repeat=2):
                guards.extend(f"way{t}{u}{suffix}" for suffix in ("", "-heel", "-rib"))
                guards.extend(f"leaf{t}{u}{suffix}" for suffix in ("", "-tail"))
            for guard in guards:
                ids = pair(m, name + "/glass", slot + "/" + guard)
                self.assertIn(ids, candidates)
                self.assertEqual(scene.watched[ids], name + "/glass-load")

    def test_glass_force_gate_is_independent_of_surface_threshold(self):
        ids = pair(self.m, "sample/glass", "reference/guide-left")
        states = []
        for gap in (0.010, -0.002, -0.2):
            self.glass_over_guide("sample", "reference", gap)
            states.append(self.d.qpos.copy())
        self.assertTrue(audit_internal(self.m, states[:2], [ids], 2000)["valid"])
        result = audit_internal(self.m, states, [ids], 2000)
        self.assertFalse(result["valid"])
        self.assertEqual({hit["first"] for hit in result["hits"]}, {2})

    def test_swept_tail_volume_clears_all_guide_pieces(self):
        m, d = self.m, self.d
        for slot, t, u in product(carriers.KINDS, (-1, 1), (-1, 1)):
            leaf = f"{slot}/leaf{t}{u}"
            tail = leaf + "-tail"
            self.assertNotEqual(m.geom(tail).contype[0], 0)
            limits = m.joint(leaf).range
            np.testing.assert_allclose(1000 * limits, [-0.12, 0.95])
            bounds = []
            for q in limits:
                d.joint(leaf).qpos[0] = q
                mj.mj_fwdPosition(m, d)
                np.testing.assert_allclose(d.geom(tail).xmat.reshape(3, 3), np.eye(3), atol=1e-12)
                bounds.append(box_bounds(m, d, tail))
            # Translation is purely axial. The bounding box of both endpoint
            # boxes is the exact swept volume over the continuous travel.
            lo = np.minimum(bounds[0][0], bounds[1][0])
            hi = np.maximum(bounds[0][1], bounds[1][1])
            np.testing.assert_allclose(hi - lo, [1.45, 3.25, 14.5], atol=1e-9)
            way = f"{slot}/way{t}{u}"
            for suffix, minimum in (("", 0.11), ("-heel", 0.05), ("-rib", 0.075)):
                a, b = box_bounds(m, d, way + suffix)
                separation = np.linalg.norm(np.maximum(np.maximum(lo - b, a - hi), 0.0))
                self.assertGreaterEqual(separation, minimum - 1e-9, tail + suffix)
            _, left = box_bounds(m, d, f"{slot}/way{t}-1")
            right, _ = box_bounds(m, d, f"{slot}/way{t}1")
            self.assertAlmostEqual(right[0] - left[0], 7.2)

    def test_invalid_shims_rejected_before_assembly(self):
        for height in (-0.01, float("-inf"), float("inf"), float("nan")):
            with self.subTest(height=height), self.assertRaises(ValueError):
                carriers.Instrument(shim=height)

    def test_shoulder_recesses_have_support_without_overlapping_solids(self):
        for shim in (0.0, 0.15):
            bench = self.bench if not shim else Trial(carriers.Instrument(shim=shim))
            for slot in carriers.KINDS:
                m, d = bench.m, bench.d
                base, top = box_bounds(m, d, slot + "/base")
                layers = ["deck-centre", "deck-side1", "deck-side-1", "deck-end1", "deck-end-1"]
                for side in ("left", "right"):
                    ledge = "ledge-" + side
                    low, high = box_bounds(m, d, slot + "/" + ledge)
                    lift = shim if slot == "reference" and side == "right" else 0.0
                    self.assertAlmostEqual(high[2] - top[2], 0.8 + lift)
                    if lift:
                        support = "shim-" + side
                        start, end = box_bounds(m, d, slot + "/" + support)
                        np.testing.assert_allclose(end[:2], high[:2])
                        np.testing.assert_allclose(start[:2], low[:2])
                        self.assertAlmostEqual(end[2], low[2])
                        layers.append(support)
                    else:
                        layers.append(ledge)
                for name, layer in product(carriers.KINDS, ["base", *layers]):
                    ids = pair(m, name + "/glass", slot + "/" + layer)
                    self.assertEqual(bench.scene.watched[ids], name + "/glass-load")
                patches = [box_bounds(m, d, slot + "/" + layer) for layer in layers]
                area = 0.0
                for a, b in patches:
                    self.assertAlmostEqual(a[2], top[2])
                    self.assertTrue(np.all(a[:2] >= base[:2] - 1e-9))
                    self.assertTrue(np.all(b[:2] <= top[:2] + 1e-9))
                    area += np.prod((b - a)[:2])
                for (a, b), (c, e) in combinations(patches, 2):
                    overlap = np.minimum(b, e) - np.maximum(a, c)
                    self.assertLessEqual(np.min(overlap[:2]), 1e-9)
                self.assertAlmostEqual(area, np.prod((top - base)[:2]))


class InternalAuditTests(unittest.TestCase):
    @staticmethod
    def probe():
        return mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <geom name="plate" type="box" size=".01 .01 .002" pos=".11 -.04 .007"/>
          <body name="holder" pos=".11 -.04 .012">
            <joint name="slide" type="slide" axis="0 0 -1"/>
            <geom name="ball" type="sphere" size=".002"/>
          </body>
        </worldbody></mujoco>
        """)

    def test_contact_below_threshold_and_bidirectional_depth_witness(self):
        m = self.probe()
        pairs = internal_pairs(m, np.zeros(m.ngeom, bool))
        self.assertEqual(pairs, [(0, 1)])
        clear = audit_internal(m, [[0], [0.001], [0.001099]], pairs, 2000)
        self.assertTrue(clear["valid"])
        self.assertEqual(clear["hits"], [])
        overlap = audit_internal(m, [[0], [0.00115], [0.0014]], pairs, 2000)
        self.assertFalse(overlap["valid"])
        hits = {h["source"]: h for h in overlap["hits"]}
        self.assertEqual(set(hits), {"plate", "ball"})
        for hit in hits.values():
            self.assertEqual(hit["first"], 1)
            self.assertEqual(hit["frame"], 2)
            self.assertAlmostEqual(hit["time_s"], 0.001)
            self.assertGreater(hit["depth_mm"], 0.1)
        self.assertAlmostEqual(hits["ball"]["depth_mm"], 0.4, places=6)
        np.testing.assert_allclose(hits["ball"]["world_mm"], [110, -40, 8.6], atol=1e-6)

    def test_explicit_pairs_masks_welds_parent_filter_and_exclusions(self):
        m = mj.MjModel.from_xml_string("""
        <mujoco>
          <default><geom type="sphere" size=".002" contype="1" conaffinity="2"/></default>
          <worldbody>
            <geom name="base"/>
            <geom name="hidden" contype="0" conaffinity="0"/>
            <body name="carrier">
              <freejoint/>
              <geom name="rail" contype="2" conaffinity="0"/>
              <geom name="attached"/>
              <body name="weld"><geom name="rigid"/></body>
              <body name="leaf"><joint type="slide"/><geom name="tongue"/></body>
            </body>
            <body name="excluded"><freejoint/><geom name="bar"/></body>
            <body name="tool"><freejoint/><geom name="tip"/></body>
            <body name="forced"><freejoint/><geom name="contact" contype="0" conaffinity="0"/></body>
          </worldbody>
          <contact>
            <pair geom1="hidden" geom2="contact"/>
            <exclude body1="carrier" body2="excluded"/>
          </contact>
        </mujoco>
        """)
        robot = np.zeros(m.ngeom, bool)
        robot[m.geom("tip").id] = True
        expected = {pair(m, "hidden", "contact"), pair(m, "base", "rail")}
        self.assertEqual(set(internal_pairs(m, robot)), expected)
        m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_FILTERPARENT
        self.assertEqual(set(internal_pairs(m, robot)), expected | {pair(m, "rail", "tongue")})
        robot[m.geom("hidden").id] = True
        self.assertNotIn(pair(m, "hidden", "contact"), internal_pairs(m, robot))

    def test_invalid_samples_thresholds_and_pair_indices(self):
        m = self.probe()
        for states, pairs, hz, limit in (
            ([], [(0, 1)], 2000, 0.1),
            ([[0, 0]], [(0, 1)], 2000, 0.1),
            ([[np.nan]], [(0, 1)], 2000, 0.1),
            ([[0]], [], 2000, 0.1),
            ([[0]], [(0, 0)], 2000, 0.1),
            ([[0]], [(0, m.ngeom)], 2000, 0.1),
            ([[0]], [(-1, 1)], 2000, 0.1),
            ([[0]], [(0, 1)], 0, 0.1),
            ([[0]], [(0, 1)], 2000, float("inf")),
            ([[0]], [(0, 1)], 2000, 0),
        ):
            with self.subTest(states=states, pairs=pairs, hz=hz, limit=limit):
                with self.assertRaises(ValueError):
                    audit_internal(m, states, pairs, hz, limit)


if __name__ == "__main__":
    unittest.main()
