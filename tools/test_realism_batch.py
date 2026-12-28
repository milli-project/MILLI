"""Contract checks for resumable surveys, task indexing and offline visibility."""
from argparse import Namespace
from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from tools import realism_batch, realism_review
from tools.check_workpiece_views import TARGETS, attach_views, measure, sensitivity, validate_view
from tools.realism import catalog
from tools.realism_state import reset_identity


class TaskIndex(unittest.TestCase):
    def test_join_uses_all_registered_physical_tasks(self):
        rows = catalog()
        self.assertEqual(set(TARGETS), {r["id"] for r in rows})
        index = realism_review.task_index(rows)
        tasks = [t for entries in index.values() for t in entries]
        self.assertEqual(len({t["key"] for t in tasks}), 93)
        self.assertEqual(len(index["04"]), 5)
        self.assertEqual(sum("rules" in t for t in tasks), 63)
        self.assertEqual(sum("primary" in t for t in tasks), 30)
        self.assertEqual(sum(len(t["robots"]) for t in tasks), 591)
        rules = [rule for task in tasks for rule in task.get("rules", ())]
        self.assertTrue(any(rule["credit_evidence"] for rule in rules))
        self.assertTrue(any(rule["requires"] for rule in rules))
        self.assertTrue(any(rule["group"] == "safety" and rule["score_axis"] is None for rule in rules))
        self.assertTrue(all(t["axes"] and t["robots"] for t in tasks))
        with self.assertRaises(ValueError):
            realism_review.task_index(rows + rows[:1])
        with self.assertRaises(ValueError):
            realism_review.task_index(rows[1:])

    def test_remote_assembly_and_diagnostics_are_distinct(self):
        from tools.check_remote import sample
        with redirect_stdout(StringIO()):
            loaded = sample(9, "loaded")
            reversed_cell = sample(9, "reversed")
        self.assertEqual(loaded["lifted"], 0)
        self.assertEqual(loaded["seated_cells"], [1, 2])
        self.assertTrue(loaded["success"])
        self.assertGreaterEqual(loaded["stable_s"], .2)
        self.assertIsNone(reversed_cell["seated_cells"][1])
        self.assertFalse(reversed_cell["success"])


class Resume(unittest.TestCase):
    def test_interruption_does_not_publish_partial_capture(self):
        row = dict(id="S01", domain="scientific")
        def interrupted(root, cell, profile, *args):
            temp = root / cell / profile
            temp.mkdir(parents=True)
            (temp / "head.png").write_bytes(b"x")
            raise RuntimeError("interrupted")
        with TemporaryDirectory() as tmp, patch.object(realism_batch, "capture", side_effect=interrupted):
            root = Path(tmp)
            with self.assertRaisesRegex(RuntimeError, "interrupted"):
                realism_batch.render(row, "reference", root, Namespace(threads=2, lab_samples=3))
            self.assertFalse((root / "S01" / "reference").exists())
            self.assertFalse(list(root.rglob("head.png")))

    def test_existing_evidence_cannot_be_overwritten(self):
        with TemporaryDirectory() as tmp, patch.object(realism_batch, "capture") as render:
            root = Path(tmp)
            target = root / "S01" / "reference"
            target.mkdir(parents=True)
            file = target / "head.png"
            file.write_bytes(b"previous")
            with self.assertRaises(FileNotFoundError):
                realism_batch.render(dict(id="S01", domain="scientific"), "reference", root, Namespace())
            self.assertEqual(file.read_bytes(), b"previous")
            render.assert_not_called()


class FirstHit(unittest.TestCase):
    def setUp(self):
        self.model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <body name="tool" pos="0 0 -1">
            <geom type="box" size=".16 .16 .01" group="3"/>
          </body>
          <body name="screen" pos=".10 0 -.5">
            <geom type="box" size=".10 .20 .01" group="2"/>
          </body>
        </worldbody></mujoco>""")
        self.data = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        self.camera = dict(xyz=[0., 0., 0.], R=np.eye(3), K=[400., 400., 319.5, 239.5])

    def test_first_hit_and_metric_sampling(self):
        before = reset_identity(self.model, self.data)
        groups = self.model.geom_group.copy()
        result = measure(self.model, self.data, "tool", self.camera, width=160)
        self.assertGreater(result["visible_px"], 0)
        self.assertAlmostEqual(result["visible_fraction"], .5)
        self.assertEqual(result["visible_origin_px"], [64, 44])
        self.assertEqual(result["visible_extent_px"], [16, 32])
        samples = []
        self.assertEqual(measure(self.model, self.data, "tool", self.camera, width=160, surfaces=samples), result)
        self.assertEqual(len(samples), result["visible_px"])
        u, v, gid, xyz = samples[0]
        self.assertEqual((u, v), (64, 44))
        self.assertEqual(self.model.body(self.model.geom_bodyid[gid]).name, "tool")
        np.testing.assert_allclose(xyz, [-.155*.99, .155*.99, -.99])
        for origin in ([-1, 0], [145, 2], [1, 89], [1.0, 20]):
            with self.assertRaisesRegex(ValueError, "pixel bounds"):
                validate_view(dict(result, visible_origin_px=origin), 160)
        self.assertEqual(result["blockers"], {"screen": result["visible_px"]})
        self.assertAlmostEqual(result["horizontal_mm_per_px"], 9.9)
        self.assertAlmostEqual(result["median_depth_mm"], 990.)
        self.assertEqual(before, reset_identity(self.model, self.data))
        np.testing.assert_array_equal(groups, self.model.geom_group)

    def test_camera_geometry_filter_applies_to_target_and_blocker(self):
        front = self.model.body("screen").geomadr[0]
        back = self.model.body("tool").geomadr[0]
        self.model.geom_group[front], self.model.geom_group[back] = 4, 2
        groups = self.model.geom_group.copy()
        view = measure(self.model, self.data, "tool", self.camera, width=160, groups=(0, 1, 2))
        self.assertEqual(view["visible_fraction"], 1.)
        with self.assertRaisesRegex(ValueError, "No camera geom"):
            measure(self.model, self.data, "screen", self.camera, width=160, groups=(0, 1, 2))
        np.testing.assert_array_equal(self.model.geom_group, groups)

    def test_near_plane_segments_and_out_of_frame(self):
        for kwargs in (dict(near=.6), dict(segments=["screen"])):
            result = measure(self.model, self.data, "tool", self.camera, width=160, **kwargs)
            self.assertEqual(result["visible_fraction"], 1.)
        camera = dict(self.camera, xyz=[0., 0., -2.])
        result = measure(self.model, self.data, "tool", camera, width=160)
        self.assertEqual(result["silhouette_px"], 0)
        self.assertIsNone(result["visible_fraction"])

    def test_views_must_match_the_physics_record(self):
        view = measure(self.model, self.data, "tool", self.camera, width=160)
        cameras = {name: view for name in ("head", "left_wrist", "right_wrist")}
        record = dict(id="01", body=TARGETS["01"], width=160, segments=[], cameras=cameras,
                      seed=12, physical_reset_sha256="0"*64)
        row = dict(id="01", seed=12, changes=cameras, motion=dict(physical_reset_sha256="0"*64))
        with TemporaryDirectory() as folder:
            path = Path(folder)/"views.jsonl"
            path.write_text(json.dumps(record)+"\n")
            attach_views([row], path)
            self.assertEqual(row["visibility"], record)
            with self.assertRaisesRegex(ValueError, "distinct fixed"):
                sensitivity([row], [path])
            alt = Path(folder)/"more.jsonl"
            alt.write_text(json.dumps(dict(record, width=320))+"\n")
            self.assertEqual(sensitivity([row], [alt]), dict(widths=[160, 320], views=3, visible=3))
            alt.write_text(json.dumps(dict(record, width=320, seed=3))+"\n")
            with self.assertRaisesRegex(ValueError, "Mismatched view"):
                sensitivity([row], [alt])
            for diff in [dict(seed=6), dict(motion={}), dict(motion=dict(physical_reset_sha256="1"*64))]:
                with self.assertRaises(ValueError):
                    attach_views([{**row, **diff}], path)
            path.write_text((json.dumps(record)+"\n")*2)
            with self.assertRaises(ValueError):
                attach_views([row], path)
        for change in (dict(visible_fraction=.9), dict(visible_px=-1), dict(median_depth_mm=np.nan),
                       dict(blockers={}), dict(visible_extent_px=[1, 1])):
            with self.assertRaises(ValueError):
                validate_view({**view, **change}, 160)
