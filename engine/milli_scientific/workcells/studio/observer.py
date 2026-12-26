"""A pinhole Cycles sensor with the same intrinsics and extrinsics as the MILLI camera.

The live worker accepts a forward-kinematics frame and a camera calibration and only
returns RGB. It cannot write to the simulator. The offline mode checks recorded frames.
"""

import argparse
import json
import sys
from pathlib import Path
from .photo import b, s, os
from .equipment import Rig, WORLD
from .laboratory import dress
from mathutils import Matrix, Vector
from bpy_extras.object_utils import world_to_camera_view
import numpy as np
from hashlib import sha256


class Optics:
    def __init__(self, root, out, samples):
        self.rig = Rig(root)
        visual = {}
        if os.environ.get("MILLI_RANDOMIZATION_FILE"):
            sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
            from rendering.blender import apply_from_environment, visual_from_environment
            visual = visual_from_environment()
        replace_room = visual.get("background", {}).get("room_version") == 1
        dress(self.rig, replace_room=replace_room)
        if replace_room:
            s.world = None
        if visual:
            instances = {}
            for col, obj in self.rig.items.items():
                geom = self.rig.catalog[str(self.rig.ids[col])]
                for key in ("body", "name"):
                    instances.setdefault(geom[key], []).append(obj)
            # The metrology bench has a 98.3 cm working height. WORLD maps
            # MuJoCo +X (forward) onto Blender +Y, just as for the camera.
            apply_from_environment(s, visual=visual, units_per_meter=100, basis=WORLD,
                                   instances=instances, room_offset=-.253 if replace_room else 0.)
        self.out = out
        out.mkdir(exist_ok=True, parents=True)
        c = b.data.cameras.new("Calibrated camera")
        c.clip_start = 0.3
        c.clip_end = 1200 if replace_room else 800
        c.sensor_fit = "HORIZONTAL"
        c.sensor_width = 36
        c.dof.use_dof = False
        self.cam = b.data.objects.new("MILLI RGB", c)
        s.collection.objects.link(self.cam)
        s.camera = self.cam
        s.render.resolution_percentage = 100
        s.render.resolution_x = 640
        s.render.resolution_y = 480
        s.render.image_settings.file_format = "PNG"
        s.render.image_settings.color_mode = "RGB"
        s.render.image_settings.color_depth = "8"
        s.render.threads = int(os.environ.get("THREADS", "4"))
        s.cycles.samples = samples
        s.cycles.seed = 1843
        s.cycles.adaptive_threshold = 0.025
        s.render.use_persistent_data = True

    def register(self, lens):
        fx, fy, u, v = lens["K"]
        if not np.allclose([u, v, fx], [319.5, 239.5, fy], rtol=0.0, atol=1.0e-6):
            raise ValueError("non-centred or non-square pixels")
        origin = WORLD @ Vector(lens["xyz"]) * 100
        Q = WORLD @ Matrix(lens["R"])
        M = Q.to_4x4()
        M.translation = origin
        self.cam.matrix_world = M
        self.cam.data.lens = fx * 36.0 / 640.0
        b.context.view_layer.update()
        # Compare Blender raster coordinates to independent rays from the supplied K.
        errs = []
        for x, y in [(0, 0), (639, 0), (0, 479), (639, 479), (u, v), (160.37, 320.1)]:
            p = origin + Q @ Vector(((x - u) / fx, (v - y) / fy, -1.0)) * 24.0
            w, h, _ = world_to_camera_view(s, self.cam, p)
            errs.append(float(np.hypot(640 * w - 0.5 - x, 480 * (1 - h) - 0.5 - y)))
        if max(errs) > 0.002:
            raise RuntimeError(f"projection disagrees by {max(errs)} px")
        return max(errs)

    def expose(self, lens, stem, tick):
        if Path(stem).name != stem:
            raise ValueError("output name")
        residual = self.register(lens)
        target = (self.out / (stem + ".png")).resolve()
        s.render.filepath = str(target)
        b.ops.render.render(write_still=True)
        report = dict(
            lens=lens,
            tick=tick,
            samples=s.cycles.samples,
            engine="Cycles " + b.app.version_string,
            max_projection_error_px=residual,
            sha256=sha256(target.read_bytes()).hexdigest(),
        )
        (self.out / (stem + ".json")).write_text(json.dumps(report, indent=2) + "\n")
        return report


def main():
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("samples", type=int)
    p.add_argument("--ack", type=int)
    p.add_argument("--episode", type=Path)
    p.add_argument("--events", nargs="*")
    args = p.parse_args()
    rgb = Optics(args.root, args.out, args.samples)
    if args.episode:
        ep = json.loads((args.episode / "episode.json").read_text())
        if ep["state_hash"] != rgb.rig.ep["state"]:
            raise RuntimeError("frame mismatch")
        for d in ep["captures"]:
            if "K" not in d["lens"]:
                continue
            rgb.rig.apply(d["tick"])
            rgb.expose(d["lens"], Path(d["file"]).stem, d["tick"])
    elif args.events:
        for event in args.events:
            cam, when = event.split("=")
            tick = rgb.rig.apply(when)
            lens = next(
                k for k in rgb.rig.ep["observations"][str(tick)]["cameras"] if k["name"] == cam
            )
            rgb.expose(lens, event, tick)
    else:
        if args.ack is None:
            raise ValueError("need --events, --episode or a live pipe")
        with os.fdopen(args.ack, "w", encoding="utf8") as ack:
            for line in sys.stdin:
                packet = json.loads(line)
                rgb.rig.tick = packet["tick"]
                rgb.rig.measure = packet["readings"]
                rgb.rig.place(np.asarray(packet["transforms"]))
                report = rgb.expose(packet["lens"], packet["id"], packet["tick"])
                ack.write(json.dumps(report) + "\n")
                ack.flush()


if __name__ == "__main__":
    main()
