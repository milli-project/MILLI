"""Exercise campaign status and real short evidence packets without rendering mounted RGB."""

import json
import os
import unittest
from contextlib import redirect_stdout
from hashlib import sha256
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from examples.environment import hold
from milli_sim import environment
from tools.check_scientific_campaign import (
    campaign,
    compare,
    exposures,
    main,
    runtime_failure,
)


class CampaignStatus(unittest.TestCase):
    def test_in_flight_and_failed_runs(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "timing").write_text(
                "2026-12-28 00:01:02 S01 start\n"
                "2026-12-28 00:01:03 S02 start\n"
                "2026-12-28 00:01:04 S02 failed\n"
                "2026-12-28 00:01:05 S03 complete\n"
                "2026-12-28 00:01:06 S04 failed\n"
            )
            # The producer may already have begun to serialize its packet.
            folder = root / "S01" / "S01-in-progress"
            folder.mkdir(parents=True)
            for name in ("episode.json", "engineering.json"):
                (folder / name).write_text("{")
            (root / "S02.log").write_text("RuntimeError: crown has insufficient colour contrast\n")
            (root / "S06.log").write_text("")
            for stem in ("one", "two"):
                (root / "S07" / ("S07-" + stem)).mkdir(parents=True)
            rows = {r["cell"]: r["cycles"] for r in campaign(root)["rows"]}
            self.assertEqual(len(rows), 30)
            self.assertEqual(rows["S01"]["status"], "pending")
            self.assertEqual(rows["S02"]["status"], "failed")
            self.assertEqual(rows["S02"]["failure"], "perception")
            self.assertEqual(rows["S03"]["failure"], "missing_evidence")
            self.assertEqual(rows["S04"]["failure"], "process_exit")
            self.assertEqual(rows["S05"]["status"], "not_run")
            self.assertEqual(rows["S06"]["status"], "incomplete")
            self.assertEqual(rows["S07"]["failure"], "ambiguous")
            self.assertNotIn("measurement", rows["S02"])

    def test_terminal_diagnostics_and_cli(self):
        with TemporaryDirectory() as tmp, redirect_stdout(StringIO()):
            root = Path(tmp)
            log = root / "S24.log"
            for text, kind in (
                ("RuntimeError: Cycles failed to expose", "renderer"),
                ("RuntimeError: Command budget exhausted", "horizon"),
                ("NotImplementedError: camera", "unsupported"),
                ("ValueError: test", "runtime"),
            ):
                log.write_text("RuntimeError: old exception\n" + text + "\n")
                self.assertEqual(runtime_failure(log)["failure"], kind)
            for cell, args, expected in [
                ("S24", [], 0),
                ("S24", ["--require-pass"], 1),
                ("S25", [], 0),
                ("S25", ["--require-complete"], 1),
            ]:
                with patch("sys.argv", ["campaign", tmp, "--cells", cell, *args]):
                    self.assertEqual(main(), expected)
            with self.assertRaises(ValueError):
                campaign(root, root)
            with self.assertRaises(ValueError):
                campaign(root, cells=["S01", "S01"])

    def test_pairing_requires_same_reset_and_design(self):
        a = {
            "status": "passed",
            "robot": "piper",
            "model": "a",
            "reset": "b",
            "seed": 0,
            "actions": "u",
            "states": "q",
            "cameras": {"mode": "cycles_rgb", "schedule": [[1, "head"]], "rgb_sha256": ["a"]},
            "measurement": {"field": "offset", "value": 0.03, "unit": "mm", "upper_inclusive": 0.05},
        }
        b = dict(
            a,
            actions="v",
            states="r",
            cameras={"mode": "mujoco_rgb", "schedule": [[0, "head"]]},
            measurement=dict(a["measurement"], value=0.01),
        )
        pair = compare("S26", a, b)
        self.assertAlmostEqual(pair["delta_cycles_minus_native"], 0.02)
        self.assertFalse(pair["same_requests"])
        self.assertFalse(pair["same_joint_stream"])
        self.assertFalse(pair["same_positions"])
        same_poses = dict(a, cameras=dict(a["cameras"], mode="mujoco_rgb", rgb_sha256=["b"]))
        self.assertEqual(compare("S26", a, same_poses)["different_rgb_frames"], 1)
        self.assertEqual(compare("S05", a, b)["status"], "unsupported")
        self.assertEqual(compare("S26", a, dict(b, reset="c"))["status"], "mismatch")
        self.assertEqual(
            compare("S26", a, dict(b, measurement=dict(b["measurement"], unit="N")))["status"], "mismatch"
        )
        self.assertNotIn("delta_cycles_minus_native", compare("S26", dict(a, status="failed"), b))

    def test_no_rgb_does_not_waive_identity_and_measurement_checks(self):
        for cell, mode, status in (("S05", "profiler", "unsupported"), ("S06", "instrument_only", "instrument_only")):
            with self.subTest(cell=cell):
                side = dict(
                    cameras=dict(mode=mode, schedule=[[0, "screen"]], rgb_sha256=[]),
                    robot="panda", seed=13, model="m", reset="r", installation={"mount": 1},
                    measurement=dict(field="offset", unit="mm", upper_inclusive=0.1),
                )
                self.assertEqual(compare(cell, side, side)["status"], status)
                for missing in ({"status": "not_run"}, {"cameras": {"schedule": []}}):
                    self.assertEqual(compare(cell, side, missing), {"status": "unavailable"})
                for change in (dict(seed=0), dict(reset="different"), dict(model="other"),
                               dict(installation={"mount": 2}), dict(measurement=dict(side["measurement"], unit="m"))):
                    self.assertEqual(compare(cell, side, dict(side, **change))["status"], "mismatch")
        rgb = dict(side, cameras=dict(mode="cycles_rgb", schedule=[[0, "head"]], rgb_sha256=["a"]))
        self.assertEqual(compare("S06", rgb, side)["status"], "mismatch")

    def test_profiler_reads_both_screens_at_measured_ticks(self):
        ep = {
            "key": "S05",
            "observation_backend": "profiler",
            "capture_receipts": ["a", "b"],
            "captures": [
                {"lens": {"name": "near_screen"}, "tick": 29},
                {"lens": {"name": "far_screen"}, "tick": 87},
            ],
        }
        audit = {
            "observations": {"frames": 2, "max_projection_error_px": None},
            "recording": {"manual_frames": 2, "manual_rerendered": 2},
        }
        calls = [{"op": "profile", "tick": 116}]
        self.assertEqual(exposures(None, ep, audit, calls)["mode"], "profiler")
        ep["captures"][1]["tick"] += 1
        with self.assertRaisesRegex(ValueError, "profiler exposure clocks"):
            exposures(None, ep, audit, calls)


class InstrumentPackets(unittest.TestCase):
    """Two held S06 trials use the instrument port. Cycles should never start."""

    @classmethod
    def setUpClass(cls):
        cls.directory = TemporaryDirectory()
        cls.root = Path(cls.directory.name)
        cls.addClassCleanup(cls.directory.cleanup)
        cls.cycles = cls.root / "cycles"
        cls.native = cls.root / "controllers"
        for folder, samples in ((cls.cycles, 12), (cls.native, 0)):
            with (
                patch.dict(os.environ, MILLI_VISUAL_PROFILE="reference"),
                environment(
                    "S06",
                    command="joint",
                    observation="proprio",
                    hz=50,
                    horizon=1,
                    cycles=samples,
                    out=folder / "S06",
                ) as (_, env),
            ):
                obs, _ = env.reset(seed=0)
                env.image("screen")
                env.step(hold(obs))
                if samples:
                    cls.path = env.path

    def test_valid_failed_task_is_not_rgb(self):
        result = campaign(self.cycles, self.native, cells=["S06"])
        row = result["rows"][0]
        for side in ("cycles", "native"):
            item = row[side]
            self.assertEqual(item["status"], "failed")
            self.assertEqual(item["failure"], "task")
            self.assertEqual(item["public_calls"], 1)
            self.assertEqual(item["measurement"]["unit"], "mm")
            self.assertEqual(result["counts"][side], {"instrument_only": {"failed": 1}})
            self.assertEqual(
                result["totals"][side]["instrument_only"],
                {"physical_steps": 40, "control_steps": 1, "rgb_frames": 0, "instrument_frames": 1},
            )
        self.assertEqual(row["comparison"]["status"], "instrument_only")

    def test_standalone_and_paired_reviews_use_verified_model(self):
        from tools.realism_review import controller
        native = campaign(self.cycles, self.native, cells=["S06"])["rows"][0]["native"]
        self.assertEqual(controller(self.root, "S06"), controller(self.root, "S06", native))
        self.assertFalse(controller(self.root, "S06", native)["strict"])
        ep = next((self.native/"S06").glob("*/episode.json"))
        original = ep.read_bytes()
        try:
            trial = json.loads(original)
            trial["identity"]["compiled"] = "0"*64
            ep.write_text(json.dumps(trial))
            with self.assertRaisesRegex(ValueError, "different trial"):
                controller(self.root, "S06")
        finally:
            ep.write_bytes(original)

    def test_wrong_camera_budget_and_conditions(self):
        for wrong in ({"samples": 8}, {"profile": "reference-r1"}, {"seed": 20}):
            row = campaign(self.cycles, cells=["S06"], **wrong)["rows"][0]["cycles"]
            self.assertEqual(row["status"], "invalid")
        row = campaign(self.native, cells=["S06"])["rows"][0]["cycles"]
        self.assertEqual(row["status"], "invalid")

    def test_mutated_commands_grade_and_pixels(self):
        # Recalculate the manifest to exercise independent command conversion
        # and regrading rather than merely probing file checksums.
        ep = self.path / "episode.json"
        ledger = self.path / "engineering.json"
        frame = self.path / json.loads(ep.read_bytes())["captures"][0]["file"]
        original = {f: f.read_bytes() for f in (ep, ledger, frame)}
        for field in ("command", "measurement", "pixels"):
            with self.subTest(field=field):
                try:
                    event, record = json.loads(original[ep]), json.loads(original[ledger])
                    if field == "command":
                        record["public_calls"][0]["action"][0] += 0.001
                    elif field == "measurement":
                        record["report"]["measurement"]["value"] = 0
                    else:
                        frame.write_bytes(b"truncated")
                    ledger.write_text(json.dumps(record))
                    event["recording"]["engineering_sha256"] = sha256(ledger.read_bytes()).hexdigest()
                    ep.write_text(json.dumps(event))
                    row = campaign(self.cycles, cells=["S06"])["rows"][0]["cycles"]
                    self.assertEqual(row["status"], "invalid")
                    self.assertNotIn("physical_steps", row)
                finally:
                    for f, data in original.items():
                        f.write_bytes(data)


if __name__ == "__main__":
    unittest.main()
