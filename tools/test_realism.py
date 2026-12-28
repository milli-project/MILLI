"""Evidence checks and fixed-case regressions. These tests do not require Blender."""
from argparse import Namespace
from collections import Counter
from hashlib import sha256
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

import milli_sim
from engine import visual_profile
from engine.milli_scientific.workcells.studio import fonts
from tools import build_visual_review, realism, realism_review, visual_survey
from tools.realism_state import matched_reset, reset_identity


class Registry(unittest.TestCase):
    def test_reset_covers_workpiece_and_camera_beyond_joint_positions(self):
        import mujoco as mj
        model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <camera pos="0 0 1"/>
          <geom type="box" size=".2 .2 .01"/>
          <body pos="0 0 .02"><freejoint/><geom type="sphere" size=".011"/></body>
        </worldbody></mujoco>""")
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        qpos = data.qpos.copy()
        before = reset_identity(model, data)
        self.assertGreater(data.ncon, 0)
        for field in (model.geom_size, data.cam_xpos, data.geom_xmat, data.contact.dist):
            original = field.flat[0]
            field.flat[0] += .001
            self.assertNotEqual(reset_identity(model, data), before)
            field.flat[0] = original
        np.testing.assert_array_equal(qpos, data.qpos)
        self.assertEqual(reset_identity(model, data), before)
        data.qvel[0] = np.nan
        with self.assertRaisesRegex(ValueError, "Non-finite"):
            reset_identity(model, data)

    def test_legacy_reset_records_are_not_silently_mixed(self):
        record = {"physical_reset_sha256": "f"*64}
        self.assertIsNone(matched_reset([{}, {}]))
        self.assertEqual(matched_reset([record]*4, required=True), "f"*64)
        for bad in [{}, {"physical_reset_sha256": "0"*64}, {"physical_reset_sha256": None}]:
            with self.assertRaises(ValueError):
                matched_reset([record, bad])
        with self.assertRaises(ValueError):
            matched_reset([{}], required=True)

    def test_failed_capture_restores_profile(self):
        with patch.dict(os.environ, MILLI_VISUAL_PROFILE="legacy"), patch.object(
                visual_survey, "_capture", side_effect=RuntimeError("render failed")):
            with self.assertRaisesRegex(RuntimeError, "render failed"):
                visual_survey.reset_view("04", "reference", Namespace(), Path("."))
            self.assertEqual(os.environ.get("MILLI_VISUAL_PROFILE"), "legacy")

    def test_catalog_covers_all_scenes(self):
        rows = realism.catalog()
        self.assertEqual(Counter(row["domain"] for row in rows),
                         dict(industrial=15, everyday=30, scientific=30))
        self.assertEqual(sum(len(row["tasks"]) for row in rows), 93)
        self.assertEqual(set(realism_review.notes()), {r["id"] for r in rows})
        for row in rows:
            with self.subTest(cell=row["id"]):
                self.assertTrue(any(s["kind"] == "scene" for s in row["sources"]))
                for ref in row["sources"]:
                    self.assertTrue(ref["url"].startswith(("https://", "http://")))
                    self.assertTrue(ref["scope"])

    def test_scientific_comparison(self):
        from engine.milli_scientific.workcells.sensor import studio_appearance
        args = Namespace(lab_samples=3)
        row = next(r for r in realism.catalog() if r["id"] == "S26")
        with TemporaryDirectory() as folder:
            root = Path(folder)
            for level, profile in enumerate(realism_review.PASSES):
                path = root / "S26" / profile
                path.mkdir(parents=True)
                picture = path / "head.png"
                Image.new("RGB", (640, 480), (10 * level, 0, 0)).save(picture)
                stamp = studio_appearance("S26", profile).get("visual_profile", "studio")
                self.assertEqual(stamp, ("studio", "s26-print-v1", "s26-print-v4")[level])
                meta = dict(key="S26", seed=0, width=640, height=480, samples=3, threads=2,
                            robot="piper", profile=profile, visual_revision=stamp,
                            cameras={"head": sha256(picture.read_bytes()).hexdigest()},
                            state_sha256="a"*64, lens=dict(name="head"), max_projection_error_px=.0001)
                file = path / "metadata.json"
                file.write_text(json.dumps(meta))
            (root / "physics").mkdir()
            probe = dict(key="S26", seed=0, hz=50, strict=False, fault="", trace="b"*64,
                         command_offset_rad=.0003, peak_joint_excursion_rad=.0001,
                         samples=[dict(time_s=i/50, contacts=1, peak_normal_N=3, deepest_mm=.005)
                                  for i in range(4)])
            (root / "physics/S26.json").write_text(json.dumps(probe))
            record = realism_review.station(root, row, args)
            self.assertEqual(record["changes"]["head"], [[307200, 307200]] * 3)
            with self.assertRaisesRegex(ValueError, "physical reset"):
                realism_review.station(root, row, Namespace(lab_samples=3, require_physical_reset=True))
            for profile in realism_review.PASSES:
                path = root / "S26" / profile / "metadata.json"
                path.write_text(json.dumps(dict(realism.read(path), physical_reset_sha256="9"*64)))
            for identity in ("0"*64, None):
                (root / "physics/S26.json").write_text(json.dumps(dict(probe, physical_reset_sha256=identity)))
                with self.assertRaisesRegex(ValueError, "physical reset"):
                    realism_review.station(root, row, args)
            probe["physical_reset_sha256"] = meta["physical_reset_sha256"] = "9"*64
            (root / "physics/S26.json").write_text(json.dumps(probe))
            self.assertEqual(realism_review.station(root, row, args)["motion"]["physical_reset_sha256"], "9"*64)
            for key, bad in [("visual_revision", "s26-print-v2"), ("max_projection_error_px", .002),
                             ("lens", dict(name="head", K=[1])), ("state_sha256", "c"*64)]:
                with self.subTest(key=key), self.assertRaises(ValueError):
                    file.write_text(json.dumps(dict(meta, **{key: bad})))
                    realism_review.station(root, row, args)
            for key, bad in [("strict", True), ("samples", []), ("fault", "early stop"), ("seed", 7)]:
                with self.subTest(key=key), self.assertRaises(ValueError):
                    realism_review.validate_mechanics(row, dict(probe, **{key: bad}), 0)

    def test_comparison_rejects_stale_or_mixed_frames(self):
        args = Namespace(width=800, samples=12, threads=5, seed=4, capture=False)
        row = dict(id="keycap", key="life/keycap", domain="everyday")
        with TemporaryDirectory() as folder, patch.dict(os.environ, clear=False):
            os.environ.pop("MILLI_VISUAL_SEED", None)
            root = Path(folder)
            profiles = ["realistic", "reference"]
            for profile in profiles:
                p = root / "keycap" / profile
                p.mkdir(parents=True)
                hashes = {}
                for name in ("head", "left_wrist", "right_wrist"):
                    img = p / (name + ".png")
                    Image.new("RGB", (800, 600)).save(img)
                    hashes[name] = sha256(img.read_bytes()).hexdigest()
                meta = dict(key=row["key"], seed=4, state_sha256="c"*64, cameras=hashes,
                            width=800, samples=12, profile=profile,
                            visual_revision=visual_profile.revision(profile, None, cell="keycap"))
                file = p / "metadata.json"
                file.write_text(json.dumps(meta))
            self.assertEqual(len(realism.audit(row, root, profiles, args)), 2)
            views = build_visual_review.station(root, "keycap", {})["views"]
            self.assertEqual(len(views), 3)
            self.assertTrue(all("reference" in v and "realistic" in v and "legacy" not in v for v in views))
            for key, bad in [("state_sha256", "a"*64), ("cameras", {}), ("samples", 5),
                             ("seed", 7), ("visual_revision", "visual-v1-reference")]:
                with self.subTest(key=key), self.assertRaises(ValueError):
                    file.write_text(json.dumps(dict(meta, **{key: bad})))
                    realism.audit(row, root, profiles, args)
            file.write_text(json.dumps(meta))
            (p/"head.png").write_bytes(b"invalid")
            with self.assertRaisesRegex(ValueError, "Changed image"):
                realism.audit(row, root, profiles, args)

    def test_reference_keeps_the_existing_realistic_stage(self):
        with patch.dict(os.environ, MILLI_VISUAL_PROFILE="reference", MILLI_VISUAL_SEED="44"):
            self.assertEqual(visual_profile.stamp(), "visual-v7-reference-s44")
            self.assertEqual(visual_profile.stamp(cell="01"), "visual-v5-reference-s44")
            self.assertEqual(visual_profile.stamp(cell="shirt-button"), "visual-v6-reference-s44")
            self.assertEqual(visual_profile.stamp(cell="10"), "visual-v4-reference-s44")
            self.assertEqual(visual_profile.stamp(cell="04"), "visual-v7-reference-s44")
            self.assertEqual(visual_profile.reference_pass(), 2)
            with patch.dict(os.environ, MILLI_VISUAL_PROFILE="reference-r1"):
                self.assertEqual(visual_profile.reference_pass(), 1)
                self.assertEqual(visual_profile.stamp(), "visual-v3-reference-r1-s44")
            stages = []
            scene = Namespace(view_settings=Namespace(exposure=0), objects=[], cycles=Namespace())
            visual_profile.configure(scene, lambda _, s: stages.append(s), {})
            self.assertEqual(stages, ["realistic"])
            tag = {"options": {"observation": "rgb_proprio"}}
            visual_profile.record(tag)
            visual_profile.check(tag)
            os.environ["MILLI_VISUAL_PROFILE"] = "realistic"
            self.assertEqual(visual_profile.stamp(), "visual-v1-realistic-s44")
            with self.assertRaises(ValueError):
                visual_profile.check(tag)

    def test_studio_font_fallback(self):
        with TemporaryDirectory() as path, patch.object(fonts, "SYSTEM_FONTS", Path(path)):
            for key in fonts.STYLES:
                self.assertTrue(fonts.font_path(key).is_file())
                self.assertEqual(fonts.font_path(key), fonts.BUNDLED)
            path = Path(path) / fonts.STYLES["bold"][0]
            path.parent.mkdir()
            path.touch()
            self.assertEqual(fonts.font_path("bold"), path)


class Clearance(unittest.TestCase):
    def test_connector_resets_and_one_hold(self):
        # 01 and 03 previously failed at independently checked sweep minima.
        for key in ("01", "02", "03", "09"):
            with self.subTest(task=key), milli_sim.environment(
                f"base/{key}-ac-n00", observation="proprio", command="joint", hz=20, horizon=1
            ) as (case, env):
                obs, _ = env.reset(seed=case.seed)
                gaps = obs["target_gripper"]
                action = np.column_stack([obs["target_q"].reshape(len(gaps), -1), gaps]).ravel()
                new, _, _, timed_out, _ = env.step(action)
                self.assertTrue(timed_out)
                self.assertTrue(np.isfinite(new["q"]).all())
