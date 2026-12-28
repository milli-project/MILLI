"""A portable report must remain self-consistent even outside its source tree."""

import json
import unittest
from copy import deepcopy
from hashlib import sha256
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from PIL import Image

from tools.check_scientific_campaign import compare, summarize
from tools.realism_archive import verify, write
from tools.realism_cli import main


def png(value, rgb=True, size=(4, 3)):
    image = Image.new("RGB" if rgb else "L", size, value)
    buf = BytesIO()
    image.save(buf, "PNG")
    return buf.getvalue(), sha256(image.tobytes()).hexdigest()


class PortableReview(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.station()

    def add(self, name, blob):
        dest = self.root / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(blob)
        if dest not in self.files:
            self.files.append(dest)

    def save(self, name, obj):
        self.add(name, json.dumps(obj).encode())

    def publish(self):
        self.save("review.json", self.doc)
        script = "const data=" + json.dumps(self.doc, separators=(",", ":")) + ";"
        self.add("review.html", script.encode())
        write(self.root, self.files)
        return verify(self.root / "review.zip")

    def station(self, cell="S04", domain="scientific"):
        self.files = []
        science = domain == "scientific"
        hz, robot = (50, "panda") if science else (20, "ac")
        sensors = ["head"] if science else ["head", "left_wrist", "right_wrist"]
        profiles = ["realistic", "reference-r1", "reference"]
        row = self.row = {
            "id": cell,
            "domain": domain,
            "key": cell,
            "tasks": [{"robots": [robot]}],
            "hashes": [],
            "seed": 0,
            "state": "d" * 64,
            "path": cell if science else domain + "/" + cell,
            "robot": robot,
            "threads": [1, 1, 1],
            "samples": 4,
            "changes": dict.fromkeys(sensors, [[12, 12]] * 3),
        }
        probe = self.probe = {
            "key": cell,
            "seed": 0,
            "hz": hz,
            "strict": False,
            "fault": "",
            "trace": "e" * 64,
            "physical_reset_sha256": "f" * 64,
            "command_offset_rad": 0.0003,
            "peak_joint_excursion_rad": 0.0002,
            "samples": [
                {"time_s": i / hz, "contacts": 1, "peak_normal_N": 2.0, "deepest_mm": 0.03} for i in range(4)
            ],
        }
        row["motion"] = {k: probe[k] for k in ("hz", "trace", "physical_reset_sha256", "command_offset_rad")}
        row["motion"].update(max_normal_N=2.0, max_depth_mm=0.03)
        self.save(f"physics/{cell}.json", probe)
        for i, p in enumerate(profiles):
            prefix = row["path"] + "/" + p + "/"
            cameras = {}
            for camera in sensors:
                blob, _ = png(10 * i)
                cameras[camera] = sha256(blob).hexdigest()
                self.add(prefix + camera + ".png", blob)
            info = {
                "key": cell,
                "seed": 0,
                "profile": p,
                "state_sha256": row["state"],
                "cameras": cameras,
                "physical_reset_sha256": probe["physical_reset_sha256"],
                "width": 4,
                "samples": 4,
                "threads": 1,
                "robot": robot,
            }
            self.save(prefix + "metadata.json", info)
            row["hashes"].append(cameras)
        counts = {
            "cells": 1,
            "tasks": 1,
            "registered_pairs": 1,
            "frames": 3 * len(sensors),
            "max_depth_mm": 0.03,
        }
        self.doc = {"profiles": profiles, "counts": counts, "rows": [row]}

    def test_roundtrip_and_replacement(self):
        self.assertEqual(self.publish()["frames"], 3)
        path = self.root / "review.zip"
        original = path.read_bytes()
        (self.root / "S04/realistic/head.png").write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "Image mismatch"):
            self.publish()
        self.assertEqual(path.read_bytes(), original)

    def test_missing_and_damaged_member(self):
        self.publish()
        for modified in (None, b"modified"):
            with ZipFile(self.root / "review.zip") as source, ZipFile(self.root / "bad.zip", "w") as dest:
                for name in source.namelist():
                    if name != "review.html":
                        dest.writestr(name, source.read(name))
                    elif modified:
                        dest.writestr(name, modified)
            with self.assertRaises(ValueError):
                verify(self.root / "bad.zip")

    def test_mixed_physics_and_duplicate_targets(self):
        (self.root / "physics/S04.json").write_text("{}")
        with self.assertRaisesRegex(ValueError, "Inconsistent reset"):
            self.publish()
        with self.assertRaisesRegex(ValueError, "Duplicate archive"):
            write(self.root, self.files * 2)
        with self.assertRaises(SystemExit):
            main(["unknown"])

    def test_camera_settings_and_visibility_identity(self):
        name = "S04/reference/metadata.json"
        original = json.loads((self.root / name).read_bytes())
        for k, v in (("robot", "ac"), ("samples", 1), ("width", 8), ("lens", {"name": "wrist"})):
            with self.subTest(key=k):
                self.save(name, {**original, k: v})
                with self.assertRaisesRegex(ValueError, "Different record"):
                    self.publish()
        self.save(name, original)
        self.row["visibility"] = {"id": "S04", "seed": 1, "physical_reset_sha256": "f" * 64}
        with self.assertRaisesRegex(ValueError, "visibility"):
            self.publish()

    def test_wrong_probe_with_same_reset(self):
        for key, value in [("seed", 99), ("trace", "0" * 64), ("hz", 20), ("command_offset_rad", 0.003)]:
            with self.subTest(key=key):
                self.save("physics/S04.json", {**self.probe, key: value})
                with self.assertRaises(ValueError):
                    self.publish()
        self.probe["samples"][0]["peak_normal_N"] = 800
        self.save("physics/S04.json", self.probe)
        with self.assertRaisesRegex(ValueError, "mechanical summary"):
            self.publish()

    def test_missing_or_stale_model(self):
        from tools.physics_fingerprint import FORMAT, MODEL, section

        groups = {key: {} for key in MODEL}
        groups["inertia"]["body_mass"] = "1" * 64
        groups.update(
            geometry={}, contact={}, option={"timestep": 0.0005, "ccd_tolerance": 1e-10, "tolerance": 1e-10}
        )
        model = {
            "case": {"key": "S04", "domain": "scientific", "arm": "panda", "seed": 0, "hz": 50},
            "mechanics": section(groups),
            "observations": section({"sensors": {}, "selection": {}, "other_geometry": {}}),
            "integration": section({"state": {"time": "0" * 64}}),
            "physical_reset_sha256": "f" * 64,
        }
        self.row["fingerprint"] = {
            "mujoco": "3.16.0",
            "mechanics": model["mechanics"]["sha256"],
            "observations": model["observations"]["sha256"],
        }
        data = {"format": FORMAT, "mujoco": "3.16.0", "cells": {"S04": model}}
        name = "model-fingerprint.json"
        with self.assertRaisesRegex(ValueError, "Missing review member"):
            self.publish()
        self.save(name, data)
        self.publish()
        groups["option"]["tolerance"] = 1e-15
        self.save(name, data)
        with self.assertRaisesRegex(ValueError, "mechanics"):
            self.publish()
        model["mechanics"] = section(groups)
        self.save(name, data)
        with self.assertRaisesRegex(ValueError, "Different model audit"):
            self.publish()

    def campaign(self):
        # UI orders by sensor and repetition, while the audit orders by acquisition.
        slots = {}
        cell = self.row["id"]
        trial = self.row["campaign"] = {"cell": cell}
        for side, k in [("native", 0), ("cycles", 1)]:
            schedule = [[0, "head"], [0, "meter"], [0, "head"]]
            if side == "native":
                schedule.append([5, "head"])
            if cell == "S05":
                schedule = [[29, "near_screen"], [87, "far_screen"]]
            elif cell == "S06":
                schedule = [[0, "screen"]]
            captures = []
            for i, (tick, name) in enumerate(schedule):
                key = tick, name, int(i == 2)
                rgb = name == "head"
                slot = slots.setdefault(
                    key, {"tick": tick, "sensor": name, "repeat": key[2], "images": {}, "rgb": rgb}
                )
                size = (640, 480) if rgb else (240, 240)
                blob, receipt = png(10 * k + i, rgb, size)
                path = f"observations/{cell}/{side}/{i:04d}.png"
                self.add(path, blob)
                slot["images"][side] = {
                    "index": i,
                    "size": list(size),
                    "pixels": receipt,
                    "file": path,
                    "rgb": rgb,
                }
                captures.append(receipt)
            rgb = [receipt for receipt, (_, name) in zip(captures, schedule, strict=True) if name == "head"]
            backend = "profiler" if cell == "S05" else "cycles" if k else "mujoco"
            steps = 116 if cell == "S05" else 5
            sensors = {
                "schedule": schedule,
                "mode": "profiler" if cell == "S05" else backend + "_rgb" if rgb else "instrument_only",
                "rgb": {"head": len(rgb)} if rgb else {},
                "instruments": {name: 1 for _, name in schedule if name != "head"},
                "capture_receipts": captures,
                "rgb_sha256": rgb,
            }
            trial[side] = {
                "cameras": sensors,
                "status": "passed",
                "actions": "u",
                "states": "q",
                "control_steps": steps,
                "physical_steps": steps * 40,
                "robot": "panda",
                "backend": backend,
                "samples": 12 if backend == "cycles" else None,
                "seed": 0,
                "model": "drawing",
                "reset": "start",
                "measurement": {"field": "err", "unit": "mm", "upper_inclusive": 1, "value": k * 0.1},
            }
        trial["requests"] = [slots[k] for k in sorted(slots)]
        trial["comparison"] = compare(cell, trial["cycles"], trial["native"])
        self.doc["campaign"] = {
            "samples": 12,
            "exposures": (
                {"mounted": 5, "instruments": 2, "matching_requests": 3, "single_requests": 1}
                if rgb else {"mounted": 0, "instruments": 2 * len(slots), "matching_requests": len(slots), "single_requests": 0}
            ),
            **summarize([trial], ("native", "cycles")),
        }
        return trial

    def test_electronic_only_runs_cannot_claim_an_rgb_comparison(self):
        for cell, status in (("S05", "unsupported"), ("S06", "instrument_only")):
            with self.subTest(cell=cell):
                self.station(cell)
                trial = self.campaign()
                self.assertEqual(trial["comparison"]["status"], status)
                self.publish()
                trial["comparison"]["status"] = "paired"
                with self.assertRaisesRegex(ValueError, "sensor comparison"):
                    self.publish()
                trial["comparison"]["status"] = status
                trial["cycles"]["cameras"]["mode"] = "cycles_rgb"
                with self.assertRaisesRegex(ValueError, "controller protocol"):
                    self.publish()

    def test_stale_comparison_and_group_totals(self):
        trial = self.campaign()
        original = trial["comparison"]
        for k, v in (("same_requests", True), ("same_positions", 1), ("different_rgb_frames", 2),
                     ("delta_cycles_minus_native", -0.1)):
            with self.subTest(field=k):
                trial["comparison"] = dict(original, **{k: v})
                with self.assertRaisesRegex(ValueError, "sensor comparison"):
                    self.publish()
        trial["comparison"] = original
        self.doc["campaign"]["totals"]["cycles"]["cycles_rgb"]["rgb_frames"] += 1
        with self.assertRaisesRegex(ValueError, "controller totals"):
            self.publish()

    def test_same_instrument_bytes_must_have_same_visible_pixels(self):
        self.station("S06")
        trial = self.campaign()
        ref = trial["requests"][0]["images"]["native"]
        for mode, options in (("P", {}), ("L", {"transparency": 0})):
            image = Image.new(mode, (240, 240), 0)
            if mode == "P":
                image.putpalette([255] * 768)
            self.assertEqual(sha256(image.tobytes()).hexdigest(), ref["pixels"])
            buf = BytesIO()
            image.save(buf, "PNG", **options)
            self.add(ref["file"], buf.getvalue())
            with self.assertRaisesRegex(ValueError, "Capture receipt"):
                self.publish()
        blob, receipt = png(0, False, (480, 120))
        self.assertEqual(receipt, ref["pixels"])
        ref["size"] = [480, 120]
        self.add(ref["file"], blob)
        with self.assertRaisesRegex(ValueError, "mixed request"):
            self.publish()

    def test_spatial_complete_and_missing_recordings(self):
        trial = self.row["spatial"] = deepcopy(self.campaign())
        for side in ("native", "cycles"):
            trial[side].update(seed=13, installation=dict(robot="panda", spatial=True, paired=False))
        for slot in trial["requests"]:
            for ref in slot["images"].values():
                source = self.root / ref["file"]
                ref["file"] = ref["file"].replace("observations/", "spatial/")
                self.add(ref["file"], source.read_bytes())
        study = self.doc["spatial"] = dict(deepcopy(self.doc["campaign"]), seed=13, complete_pairs=1)
        self.publish()
        trial["cycles"]["installation"]["transform"] = {"yaw_deg": 7}
        with self.assertRaisesRegex(ValueError, "controller setup"):
            self.publish()
        trial["cycles"] = {"status": "failed", "failure": "perception"}
        self.files = [file for file in self.files if "spatial" not in file.relative_to(self.root).parts]
        study.update(complete_pairs=0, exposures=dict.fromkeys(study["exposures"], 0),
                     **summarize([trial], ("native", "cycles")))
        del trial["requests"]
        with self.assertRaisesRegex(ValueError, "without two recordings"):
            self.publish()
        trial["comparison"] = {"status": "unavailable"}
        self.publish()
        trial["requests"] = []
        with self.assertRaisesRegex(ValueError, "without two recordings"):
            self.publish()
        del trial["requests"]
        trial["cycles"]["status"] = "passed"
        with self.assertRaisesRegex(ValueError, "Missing controller evidence"):
            self.publish()
        trial["cycles"]["status"] = "failed"
        trial["native"]["seed"] = 0
        with self.assertRaisesRegex(ValueError, "controller protocol"):
            self.publish()

    def test_sensor_order_legacy_rgb_and_new_instrument_receipts(self):
        trial = self.campaign()
        self.assertEqual(self.publish()["requests"], 7)
        sensors = trial["native"]["cameras"]
        sensors["capture_receipts"][1] = "0" * 64
        with self.assertRaisesRegex(ValueError, "audited sensor"):
            self.publish()
        del sensors["capture_receipts"]
        self.assertEqual(self.publish()["requests"], 7)
        sensors["rgb_sha256"][0] = "0" * 64
        with self.assertRaisesRegex(ValueError, "audited sensor"):
            self.publish()

    def test_request_setup_sensor_and_time_must_match(self):
        trial = self.campaign()
        trial["native"]["model"] = "different"
        with self.assertRaisesRegex(ValueError, "controller setup"):
            self.publish()
        trial["native"]["model"] = trial["cycles"]["model"]
        trial["cycles"]["cameras"]["schedule"][1] = [8, "meter"]
        with self.assertRaisesRegex(ValueError, "mixed request"):
            self.publish()

    def test_swapped_images_duplicate_slots_and_totals(self):
        trial = self.campaign()
        slots = trial["requests"]
        refs = slots[0]["images"]
        refs["native"], refs["cycles"] = refs["cycles"], refs["native"]
        with self.assertRaisesRegex(ValueError, "mixed request"):
            self.publish()
        refs["native"], refs["cycles"] = refs["cycles"], refs["native"]
        slots.append(deepcopy(slots[-1]))
        with self.assertRaisesRegex(ValueError, "duplicate request"):
            self.publish()
        slots.pop()
        self.doc["campaign"]["exposures"]["matching_requests"] += 1
        with self.assertRaisesRegex(ValueError, "exposure totals"):
            self.publish()

    def test_opening_evidence_and_unreferenced_files(self):
        self.station("chest-stocked", "everyday")
        cases = []
        for index in range(2):
            pictures = []
            for i, t in enumerate((0.0, 1.75, 2.75, 3.55)):
                path = f"opening/chest-stocked-{index}-{i}.png"
                blob, pixels = png((index + 1) * i)
                self.add(path, blob)
                pictures.append({"file": path, "time": t, "pixels": pixels})
            cases.append({"reset": "same", "pictures": pictures})
        self.row["opening"] = {"cases": cases}
        self.publish()
        self.add("unexpected.png", blob)
        with self.assertRaisesRegex(ValueError, "Unreferenced"):
            self.publish()
        self.files.pop()
        self.files.remove(self.root / path)
        with self.assertRaisesRegex(ValueError, "Missing review member"):
            self.publish()

    def test_m3_dashboard_and_camera_inventory(self):
        self.station("04", "industrial")
        name = "1-drive"
        r = {
            "trial": 1,
            "mode": "drive",
            "commands": 2000,
            "raw_sha256": "raw",
            "decision": {"passed": True, "failed": []},
        }
        p = {"speed": {"peak_ratio": 0.5}, "pitch_mm": 0.5, "peak_abs_torque_mNm": 20.0}
        packet = {"archive": name, "width": 4, "raw_sha256": "raw", "frames": [{"step": 0, "cameras": {}}]}
        prefix = "m3/frames/" + name + "/"
        for cam in ("head", "right_wrist"):
            blob, pixels = png(23)
            path = "0000000-" + cam + ".png"
            self.add(prefix + path, blob)
            packet["frames"][0]["cameras"][cam] = {"file": path, "rgb_sha256": pixels}
        self.save(prefix + "frames.json", packet)
        summary = {"record": r, "physics": p, "exposures": packet}
        self.save("m3/summary.json", [summary])
        blob = json.dumps({"runs": [dict(summary, windows={})]}).encode()
        self.add("m3/loads.json", blob)
        self.add("m3/index.html", b"const data=" + blob + b";")
        self.row["loads"] = [
            {
                "name": name,
                "trial": 1,
                "mode": "drive",
                "variant": "base",
                "seconds": 2.0,
                "passed": True,
                "failed": [],
                "peak_speed": 0.5,
                "pitch_mm": 0.5,
                "peak_mNm": 20.0,
            }
        ]
        self.publish()
        self.files.remove(self.root / prefix / path)
        with self.assertRaisesRegex(ValueError, "Missing review member"):
            self.publish()
