"""Integration checks against the native CPU Cycles workers and robot cameras."""
import json
import math
import os
from pathlib import Path
import runpy
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
ENGINE = ROOT / "engine"
sys.path[:0] = [str(ROOT), str(ENGINE)]
from engine.runtime_paths import RGB_PYTHON


def industrial(root, task):
    """Send the installed arm meshes, link poses and calibrated head camera."""
    import mujoco as mj
    import numpy as np
    from engine.robot_views import ac_shapes
    from engine.scene import Scene

    scene = Scene.load(ROOT / "scenes/industrial" / (task + ".json"))
    scene.compile()
    items = {item.name: item for item in scene.instances}
    arm = mj.MjModel.from_xml_path(str(scene.assets[items["arm"].asset].path))
    target = items["rj45_switch" if task == "rj45" else "usb_c_target"]
    feed = items[task + "_feed"]
    cfg = dict(scene=task, variation=0, dim=False, width=160, spp=1, threads=2,
               shapes=ac_shapes(arm, root), light=.92, warm=.018,
               C=(np.asarray(target.position)*1000).tolist(), P=(np.asarray(feed.position)*1000).tolist(),
               A=2*math.atan2(target.quat[3], target.quat[0]))
    (root / "scene.json").write_text(json.dumps(cfg))

    def pose(frame):
        matrix = np.eye(4)
        matrix[:3, :3] = frame.xmat.reshape(3, 3)
        matrix[:3, 3] = frame.xpos * 1000
        return matrix.tolist()

    transforms = {p["body"]: pose(scene.data.body("arm/" + p["body"])) for p in cfg["shapes"]}
    if task == "usb_c":
        transforms["cable"] = pose(scene.data.body("usb_c_plug/plug"))
    cameras = json.loads((ENGINE / "workbench/precisioncell/data/cameras.json").read_text())
    packet = dict(camera="head", K=cameras["head"]["K"], mount=pose(scene.data.camera("arm/head")),
                  transforms=transforms, seq=0)
    (root / "packet.json").write_text(json.dumps(packet))


def scientific(root, task):
    from engine.milli_scientific.workcells.benchtest import setup, Trial
    from engine.milli_scientific.workcells.frames import geometry
    from engine.milli_scientific.workcells.live_optics import rows
    trial = Trial(setup(task)[1])
    lens = next(k for k in trial.rig.poses(trial.d) if k["name"] == "head")
    rows(trial, list(geometry(trial, root)), root, lens)


def worker(root, task, room):
    if task.startswith("S"):
        sys.path.insert(0, str(ENGINE / "milli_scientific/workcells"))
        from studio.observer import Optics, s
        camera = Optics(root, root, 1)
        observation = camera.rig.ep["observations"]["0"]
        lens = next(c for c in observation["cameras"] if c["name"] == "head")
        assert camera.register(lens) < .002
        assert any(obj.get("assembly") == "machine" for obj in s.objects)
        assert any(obj.get("assembly") == "mount" for obj in s.objects)
        assert all(obj.name in s.objects for obj in camera.rig.items.values())
        assert s.camera.data.clip_end == (1200 if room else 800)
        if room:
            s.render.resolution_percentage = 25
            camera.expose(lens, "output", 0)
    else:
        path = ENGINE / ("ethernet/renderer.py" if task == "rj45" else "usbbay/render.py")
        sys.path.insert(0, str(path.parent))
        sys.argv = [str(path), str(root)]
        g = runpy.run_path(str(path))
        s = g["s"]
        assert "Desk" in s.objects and "right_link17" in g["graph"]
        assert ("Mounting plate" if task == "rj45" else "Bedplate") in s.objects
        assert ("Safety return" in s.objects) != room
        assert ("Side return" in s.objects) != room
        assert sum(o.name.startswith("Bench leg") for o in s.objects) == (4 if room else 0)
        if room:
            assert s.objects["Window"].hide_render and not s.objects["Work light"].hide_render
            packet = json.loads((root / "packet.json").read_text())
            assert g["render"](packet)["projection"] < .004
    assert any(o.type == "LIGHT" and not o.hide_render and o.data.energy > 0 for o in s.objects)
    if room:
        # Check the installed geometry, including each worker's coordinate frame.
        plan = json.loads((root / "plan.json").read_text())["background"]
        generated = s.collection.children["MILLI room / " + plan["category"]]
        assert len(generated.objects) == len(plan["props"])
        floor = generated.objects["_milli_decor_0"]
        rear = generated.objects["_milli_decor_2"]
        is_science = task.startswith("S")
        assert abs(floor.location.z + floor.dimensions.z / 2 + (98.3 if is_science else 730)) < .001
        assert abs((rear.location.y if is_science else rear.location.x) - (216 if is_science else 2160)) < .001
        assert not s.world or s.world.name not in ("Electronics lab", "Soft bounce")


@unittest.skipUnless(RGB_PYTHON.is_file(), "requires the MILLI Blender interpreter")
class RoomWorkers(unittest.TestCase):
    def check_worker(self, task, category):
        from engine.randomization import RandomizationManager
        from PIL import Image
        with TemporaryDirectory() as temp:
            root = Path(temp)
            (scientific if task.startswith("S") else industrial)(root, task)
            env = dict(os.environ, CUDA_VISIBLE_DEVICES="", THREADS="2", OMP_NUM_THREADS="2",
                       MILLI_VISUAL_PROFILE="realistic", PYTHONDONTWRITEBYTECODE="1")
            for room in (False, True):
                options = dict(categories=[category]) if room else dict(type="color")
                visual = RandomizationManager(seed=8, background=options).sample()["visual"]
                path = root / "plan.json"
                path.write_text(json.dumps(visual))
                env["MILLI_RANDOMIZATION_FILE"] = str(path)
                if not room and task == "usb_c":
                    env.pop("MILLI_RANDOMIZATION_FILE")
                result = subprocess.run([str(RGB_PYTHON), "-u", __file__, "--worker", str(root),
                                         task, str(int(room))], cwd=ENGINE, stdin=subprocess.DEVNULL,
                                        env=env, capture_output=True, timeout=180)
                self.assertEqual(result.returncode, 0,
                                 (result.stdout + result.stderr)[-2000:].decode(errors="replace"))
            with Image.open(root / "output.png") as frame:
                self.assertEqual(frame.size, (160, 120))
                lo, hi = frame.convert("L").getextrema()
                self.assertGreater(hi - lo, 30)

    def test_usb(self):
        self.check_worker("usb_c", "office")

    def test_ethernet(self):
        self.check_worker("rj45", "factory")

    def test_scientific(self):
        self.check_worker("S01", "laboratory")

    def test_scientific_expansion(self):
        self.check_worker("S02", "home")


if __name__ == "__main__":
    if "--worker" in sys.argv:
        worker(Path(sys.argv[2]), sys.argv[3], bool(int(sys.argv[4])))
    else:
        unittest.main()
