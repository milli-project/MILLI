"""S01–S10 narrow-phase regression tests. All offsets are test probes, not task commands."""

import unittest
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

from engine.milli_scientific.workcells import mirrors, wheel
from engine.milli_scientific.workcells.benchtest import setup, Trial
from engine.milli_scientific.workcells.core import add, FIXED
from engine.milli_scientific.workcells.expanded import carriers
from engine.milli_scientific.workcells.expanded.scope import axial_gap
from engine.milli_robots.rig import LEFT


def trial(key, **variant):
    return Trial(setup(key, variant=variant)[1])


def contacts(m, d):
    mj.mj_fwdPosition(m, d)
    return {frozenset((m.geom(i).name, m.geom(j).name)) for i, j in d.contact.geom}


def local_vertices(m, name):
    geom = m.geom(name)
    mesh = m.geom_dataid[geom.id]
    start = m.mesh_vertadr[mesh]
    xyz = m.mesh_vert[start : start + m.mesh_vertnum[mesh]].astype(float)
    R = np.empty(9)
    mj.mju_quat2Mat(R, geom.quat)
    return (xyz @ R.reshape(3, 3).T + geom.pos) * 1000


def sag_um(m, name, radius, axis=2):
    """Measure arc chords after compilation, including the mesh's local rotation."""
    xyz = local_vertices(m, name)
    xy = np.delete(xyz, axis, axis=1)
    xy = xy[abs(np.linalg.norm(xy, axis=1) - radius) < 0.0001]
    angle = np.sort(np.arctan2(xy[:, 1], xy[:, 0]))
    if len(angle) < 4:
        raise ValueError("missing running arc")
    return radius * 1000 * (1 - np.cos(np.max(np.diff(angle)) * 0.5))


class PrecisionInterfaces(unittest.TestCase):
    def test_s01_detents(self):
        b = trial("S01")
        m, d = b.m, b.d
        self.assertGreater(b.scene.read(m, d)["ball_N"], 0.05)
        for i in range(24):
            d.joint("s01_push").qpos[0] = 0
            d.joint("s01_spin").qpos[0] = np.deg2rad(15 * i)
            hits = [pair for pair in contacts(m, d) if "s01_ball" in pair]
            self.assertEqual(len(hits), 1 if i % 2 else 2)
        radii = wheel.clearances()
        for j in range(6):
            self.assertGreater(radii[j], 11.0)
            self.assertGreaterEqual(m.geom(f"s01_glass{j + 1}").size[0] * 1000, max(radii))

    def test_s02_shoes_and_shoulders(self):
        b = trial("S02")
        m, d = b.m, b.d
        for i, key in enumerate(carriers.KINDS):
            for t in (-1, 1):
                for u in (-1, 1):
                    d.joint(f"{key}/leaf{t}{u}").qpos[0] = 0.279e-3
            for lift in (18.0, 0.0):
                d.joint(key + "/free").qpos[:3] = (carriers.SLOTS[i] + [0, 0, lift - 0.001]) * 0.001
                pairs = contacts(m, d)
                for t, side in ((-1, "left"), (1, "right")):
                    edge = key + "/" + side
                    for u in (-1, 1):
                        self.assertIn({edge, f"{key}/leaf{t}{u}"}, pairs)
                    self.assertEqual({edge, key + "/ledge-" + side} in pairs, lift == 0)
                self.assertFalse(any(key + "/glass" in pair for pair in pairs))

    def test_s03_release_preserves_spring(self):
        b = trial("S03")
        m, d = b.m, b.d
        initial = b.scene.read(m, d)
        self.assertGreater(min(initial[k] for k in ("thrust", "faceA", "faceB", "brake")), 1)
        d.joint("turn").qpos[0] = np.deg2rad(-12)
        d.joint("feed").qpos[0] = -0.795e-3 / 30
        mj.mj_step(m, d, 80)
        mj.mj_forward(m, d)
        open_state = b.scene.read(m, d)
        self.assertLess(open_state["thrust"], 0.10)
        self.assertGreater(open_state["brake"], 0.05)

    def test_s04_roller_profile(self):
        b = trial("S04")
        self.assertLess(sag_um(b.m, "rim/00", 34, axis=0), 0.33)
        loads = b.scene.read(b.m, b.d)
        for j in range(3):
            self.assertGreater(loads[f"bearing{j}"], 0)
            self.assertTrue(b.m.geom(f"roller/{j}/head").contype[0])

    def test_s05_mesh_registration(self):
        m = trial("S05").m
        for mount in "AB":
            for axis in mirrors.NAMES:
                thread = f"{mount}/thread_{axis}"
                exterior = local_vertices(m, thread)
                self.assertEqual(m.mesh_facenum[m.geom_dataid[m.geom(thread).id]], 3460)
                segments = [f"{mount}/crest_{axis}/{i:03d}" for i in range(432)]
                teeth = np.vstack([local_vertices(m, g) for g in segments])
                for a, b in [(teeth, exterior), (exterior, teeth)]:
                    self.assertLess(cKDTree(b).query(a)[0].max(), 0.00001)
                self.assertTrue(all(m.geom(g).conaffinity[0] & LEFT for g in segments))

    def test_s05_crest_and_valley(self):
        # Probe the actual MJCF weld with the contact category of a left-hand tool.
        root = ET.Element("mujoco")
        add(root, "compiler", angle="radian")
        add(root, "option", timestep=".0005")
        world = add(root, "worldbody")
        scene = mirrors.Mirrors()
        mirrors.add_mount(root, 0, scene.centers[0], scene.resistance)
        probe = add(world, "body", name="probe")
        add(probe, "freejoint", name="test")
        add(
            probe,
            "geom",
            name="stylus",
            type="sphere",
            size=".00002",
            mass=".0001",
            contype=LEFT,
            conaffinity=FIXED,
        )
        m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        screw = d.body("A/screw_yaw")
        # At the middle of each crest chord the 20 um stylus overlaps by 5 um.
        # Half a pitch farther it must clear both flanks and the core.
        for j in range(36):
            theta = (j + 0.5) * np.pi / 18
            r = 1.494 * np.cos(np.pi / 36) + 0.015
            for offset in (0, 0.25):
                p = np.array(
                    [
                        np.cos(theta) * r,
                        12.58 + theta * 0.5 / (2 * np.pi) + offset,
                        -np.sin(theta) * r,
                    ]
                )
                d.joint("test").qpos[:3] = screw.xpos + screw.xmat.reshape(3, 3) @ p * 0.001
                pairs = contacts(m, d)
                hits = [pair for pair in pairs if "stylus" in pair]
                expected = [] if offset else [{"stylus", f"A/crest_yaw/{216 + j:03d}"}]
                self.assertEqual(hits, expected)
        d.joint("test").qpos[:3] = 0
        # Apply opposing torques only on this isolated bench, never in a task controller.
        angles = []
        for sign in (1, 0, -1, 0):
            d.joint("A/turn_yaw").qfrc_applied[0] = sign * 0.00055
            mj.mj_step(m, d, 200)
            mj.mj_forward(m, d)
            angle = d.joint("A/turn_yaw").qpos[0]
            shift = d.joint("A/travel_yaw").qpos[0]
            self.assertLess(abs(shift - angle * 0.0005 / (2 * np.pi)), 5e-6)
            self.assertIn({"A/tip_yaw", "A/ball_yaw"}, contacts(m, d))
            angles.append(angle)
        self.assertGreater(angles[1], 0.05)
        self.assertLess(abs(angles[-1]), 0.001)

    def test_s06_lift_stop(self):
        b = trial("S06")
        m, d = b.m, b.d
        for side in ("left", "right"):
            self.assertGreater(b.scene.read(m, d)[side], 0.04)
        for lift in (0.120, 0.130):
            d.joint("bearing").qpos[0] = lift * 0.001
            hits = contacts(m, d)
            for side in (-1, 1):
                self.assertEqual({"extrusion", f"keeper{side}"} in hits, lift > 0.125)

    def test_s07_front_hits_before_nose(self):
        b = trial("S07")
        m, d = b.m, b.d
        for sector in range(1, 7):
            self.assertLess(sag_um(m, f"click/0/{sector}", 41), 0.40)
        d.joint("index").qpos[0] = np.pi / 2
        for height in (0.52, 0.53):
            d.joint("stage/z").qpos[0] = height * 0.001
            pairs = contacts(m, d)
            self.assertEqual({"glass/1/front", "slide"} in pairs, height > 0.524)
            self.assertNotIn({"glass/1/nose", "slide"}, pairs)
            self.assertAlmostEqual(b.scene.measure(m, d, {})["clearance"], 0.524 - height, places=6)

    def test_s08_preloaded_stage(self):
        b = trial("S08")
        m, d = b.m, b.d
        before = b.scene.measure(m, d, {})
        for a in "xy":
            limits = m.joint("lost/" + a).range
            self.assertAlmostEqual(np.ptp(limits) * 1e6, 1.6)
            self.assertGreater(before["lost_" + a], 0)
        self.assertAlmostEqual(axial_gap(b.scene, m, d, "glass/0/front"), 6.164)
        d.joint("lost/x").qpos[0] = -0.8e-6
        after = b.scene.measure(m, d, {})
        self.assertAlmostEqual(after["x_um"] - before["x_um"], -0.8 - before["lost_x"])
        self.assertEqual(after["y_um"], before["y_um"])

    def test_s09_loaded_sector_sweep(self):
        b = trial("S09")
        m, d = b.m, b.d
        self.assertLess(sag_um(m, "rim/0", 64), 0.45)
        # Sweep one repeated sector with two lateral offsets and a 25 um compression.
        # A spurious axial contact used to report 9 mm of penetration.
        for j in range(3):
            d.joint(f"guide/{j}/slide").qpos[0] = -25e-6
            self.assertTrue(m.geom(f"guide/{j}/hub").contype[0])
        for offset in (-20e-6, 0, 20e-6):
            d.joint("runout/u").qpos[0] = offset
            for angle in np.linspace(0, 12, 2401):
                d.joint("stage/turn").qpos[0] = np.deg2rad(angle)
                mj.mj_fwdPosition(m, d)
                self.assertGreaterEqual(d.ncon, 3)
                self.assertLess(-min(d.contact.dist), 50e-6)

    def test_s10_missing_follower(self):
        for missing in (-1, 3):
            b = trial("S10", broken=missing)
            m, d = b.m, b.d
            pairs = contacts(m, d)
            for i in range(8):
                key = f"leaf/{i}"
                self.assertEqual(any(key + "/pin" in p for p in pairs), i != missing)
                if i != missing:
                    self.assertTrue(m.geom(key + "/post").contype[0])
                    self.assertTrue(m.geom(key + "/post").conaffinity[0] & LEFT)
                else:
                    self.assertNotIn(key + "/post", b.scene.geom)


if __name__ == "__main__":
    unittest.main()
