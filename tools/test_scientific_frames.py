"""Keep independent reader histories and never invent a missing exposure."""
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from PIL import Image

from tools.scientific_frames import align


def fixture(directory, ticks, backend):
    path = directory/"S04"/"S04-example"
    path.mkdir(parents=True)
    data = dict(key="S04", action_hash="actions", recording=dict(engineering_sha256="eng"),
                observation_backend=backend, captures=[], capture_receipts=[])
    schedule = []
    for n, tick in enumerate(ticks):
        lens = {"name": "scope"} if n == 0 else {"name": "head", "K": [2, 2, 1, 1]}
        filename = f"{n}.png"
        image = Image.new("RGB", (640, 480), (0, 0, n)) if n else Image.new("L", (240, 240), 0)
        image.save(path/filename)
        data["captures"].append(dict(lens=lens, file=filename, tick=tick))
        data["capture_receipts"].append(sha256(image.tobytes()).hexdigest())
        schedule.append([tick, lens["name"]])
    (path/"episode.json").write_text(json.dumps(data))
    return dict(episode=path.name, actions="actions", engineering_sha256="eng", backend=backend,
                control_steps=30, cameras=dict(schedule=schedule, rgb_sha256=data["capture_receipts"][1:],
                                              capture_receipts=data["capture_receipts"]))


class RequestedFrames(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.roots = dict(native=Path(tmp.name)/"native", cycles=Path(tmp.name)/"cycles")
        self.item = dict(id="S04", campaign=dict(
            native=fixture(self.roots["native"], [0, 0, 0, 30], "mujoco"),
            cycles=fixture(self.roots["cycles"], [0, 0, 20], "cycles")))

    def test_match_tick_sensor_and_occurrence(self):
        slots, paths = align(self.roots, self.item)
        self.assertEqual(len(paths), 7)
        self.assertEqual([(s["tick"], s["sensor"], s["repeat"], sorted(s["images"])) for s in slots], [
            (0, "head", 0, ["cycles", "native"]), (0, "head", 1, ["native"]),
            (0, "scope", 0, ["cycles", "native"]), (20, "head", 0, ["cycles"]),
            (30, "head", 0, ["native"]),
        ])
        self.assertFalse(slots[2]["rgb"])
        self.assertEqual(slots[-1]["images"]["native"]["index"], 3)

    def test_refuse_renamed_or_modified_input(self):
        path = self.roots["cycles"]/"S04"/"S04-example"
        (path/"0.png").write_bytes((path/"1.png").read_bytes())
        with self.assertRaisesRegex(ValueError, "Corrupt frame"):
            align(self.roots, self.item)
        sample = json.loads((path/"episode.json").read_bytes())
        sample["captures"][0]["file"] = "../frame.png"
        (path/"episode.json").write_text(json.dumps(sample))
        with self.assertRaisesRegex(ValueError, "filename"):
            align(self.roots, self.item)

    def test_edited_image_with_new_local_receipt(self):
        path = self.roots["cycles"]/"S04"/"S04-example"
        data = json.loads((path/"episode.json").read_bytes())
        (path/"1.png").write_bytes((path/"2.png").read_bytes())
        data["capture_receipts"][1] = data["capture_receipts"][2]
        (path/"episode.json").write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "Changed sensor receipts"):
            align(self.roots, self.item)

    def test_equal_sample_hash_is_not_a_display_contract(self):
        file = self.roots["native"]/"S04"/"S04-example"/"0.png"
        with Image.open(file) as im:
            samples = im.tobytes()
        palette = Image.new("P", (240, 240))
        palette.putpalette([255, 0, 0])
        for replacement in (palette, Image.new("L", (480, 120))):
            self.assertEqual(replacement.tobytes(), samples)
            replacement.save(file)
            with self.assertRaisesRegex(ValueError, "Corrupt frame"):
                align(self.roots, self.item)

    def test_legacy_instrument_receipt_requires_original_ledger(self):
        path = self.roots["native"]/"S04"/"S04-example"
        record = self.item["campaign"]["native"]
        data = json.loads((path/"episode.json").read_bytes())
        ledger = json.dumps(dict(capture_receipts=record["cameras"].pop("capture_receipts"))).encode()
        (path/"engineering.json").write_bytes(ledger)
        data["recording"]["engineering_sha256"] = record["engineering_sha256"] = sha256(ledger).hexdigest()
        (path/"episode.json").write_text(json.dumps(data))
        self.assertEqual(len(align(self.roots, self.item)[1]), 7)
        (path/"engineering.json").write_bytes(ledger+b" ")
        with self.assertRaisesRegex(ValueError, "Changed engineering ledger"):
            align(self.roots, self.item)
