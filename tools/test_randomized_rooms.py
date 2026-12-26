"""Reproducible room replacement and material sampling across renderers."""
import json
import unittest
from pathlib import Path

from engine.randomization.background import CATALOG
from engine.randomization.manager import RandomizationManager, check_record

NATIVE = Path(__file__).resolve().parents[1] / "configs/randomization/native.yaml"


class RoomSampling(unittest.TestCase):
    def test_enclosed_rooms_and_distinct_furnishings(self):
        # Floors and ceilings span four walls. Changing the room should leave
        # the other streams and the table-relative origin alone.
        reference = RandomizationManager(NATIVE).sample(7)
        signatures = {"home": "lamp", "office": "fabric", "factory": "pegboard",
                      "laboratory": "ceramic"}
        for name, spec in CATALOG["rooms"].items():
            with self.subTest(room=name):
                manager = RandomizationManager(NATIVE, background={"categories": [name]})
                plan = manager.sample(7)
                self.assertEqual(plan, json.loads(json.dumps(manager.sample(7), allow_nan=False)))
                check_record(plan)
                self.assertEqual(plan["seeds"], reference["seeds"])
                for key in ("materials", "lighting"):
                    self.assertEqual(plan["visual"][key], reference["visual"][key])
                room = plan["visual"]["background"]
                self.assertEqual((room["room_version"], room["category"]), (1, name))
                parts = room["props"]
                shell = {p["role"]: p for p in parts if "role" in p}
                self.assertEqual(set(shell), {"floor", "ceiling", "front", "rear", "left", "right"})
                self.assertIn(signatures[name], {part["finish"] for part in parts})
                floor = shell["floor"]
                self.assertAlmostEqual(floor["position"][2] + floor["size"][2] / 2, -.73)
                self.assertEqual(floor["finish"], spec["floor_finish"])
                for axis, (lo, hi) in enumerate([("front", "rear"), ("right", "left"),
                                                ("floor", "ceiling")]):
                    low, high = shell[lo], shell[hi]
                    inside = low["position"][axis] + low["size"][axis]/2
                    outside = high["position"][axis] - high["size"][axis]/2
                    self.assertLess(inside, 0)
                    self.assertGreater(outside, 0)
                    for panel in (shell["floor"], shell["ceiling"]) if axis < 2 else (shell["rear"],):
                        self.assertAlmostEqual(panel["size"][axis], outside-inside)
                for part in parts:
                    self.assertTrue(all(v > 0 for v in part["size"]))
                    self.assertTrue(all(0 <= c <= 1 for c in part["color"]))
                self.assertNotEqual(parts, manager.sample(8)["visual"]["background"]["props"])

    def test_native_sampling_and_legacy_plans(self):
        manager = RandomizationManager(NATIVE)
        legacy = RandomizationManager(NATIVE, materials={"targets": ["table"], "textures": True})
        for seed in (4, 7, 11, 53):
            new, old = manager.sample(seed), legacy.sample(seed)
            self.assertEqual(new["seeds"], old["seeds"])
            self.assertEqual(new["visual"]["background"], old["visual"]["background"])
            self.assertIn("preset", new["visual"]["materials"][0])
            self.assertNotIn("preset", old["visual"]["materials"][0])
            old["visual"]["background"].pop("room_version")
            check_record(old)
        color = RandomizationManager(background={"type": "color"}).sample(1)["visual"]["background"]
        self.assertNotIn("room_version", color)
        self.assertEqual(color["props"], [])
        with self.assertRaisesRegex(ValueError, "Unknown background"):
            RandomizationManager(background={"categories": ["invalid"]}).sample(1)


if __name__ == "__main__":
    unittest.main()
