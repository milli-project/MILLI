"""Offline evidence renderer. Run with Python for Blender 4.5 and an export from frames."""

from .runtime import os
from .atelier import Vector, b, point, s
from .equipment import Rig
from .laboratory import dress
from pathlib import Path
import argparse
from hashlib import sha256
import json

CAMERAS = json.loads(Path(__file__).with_name("views.json").read_text())


def render():
    a = argparse.ArgumentParser()
    a.add_argument("root", type=Path)
    a.add_argument("out", type=Path)
    a.add_argument("width", type=int)
    a.add_argument("samples", type=int)
    a.add_argument("views", nargs="+", help="camera or camera=recorded_event")
    a.add_argument("--extra", type=Path)
    a.add_argument(
        "--save",
        action="store_true",
        help="Pack the first shot as an editable, standalone Blender file",
    )
    a.add_argument("--decor", action="store_true")
    a.add_argument("--build", action="store_true")
    args = a.parse_args()
    s.render.threads = int(os.environ.get("THREADS", "6"))
    from .device import configure

    backend = configure(b, s)
    s.cycles.samples = args.samples
    s.cycles.seed = 519
    s.render.resolution_x = args.width
    s.render.resolution_y = round(args.width * 9 / 16)
    s.render.resolution_percentage = 100
    s.render.image_settings.file_format = "PNG"
    s.render.image_settings.color_mode = "RGB"
    s.render.image_settings.color_depth = "8"
    args.out.mkdir(exist_ok=True, parents=True)
    rig = Rig(args.root)
    print("geometry", rig.key, len(rig.items), flush=True)
    dress(rig)
    if args.decor:
        from .installed import decor

        decor(rig, args.out)
    c = b.data.cameras.new("Inspection lens")
    c.clip_start = 0.08
    c.clip_end = 1100
    cam = b.data.objects.new("Evidence camera", c)
    s.collection.objects.link(cam)
    s.camera = cam
    c.dof.use_dof = True
    c.dof.aperture_blades = 8
    views = dict(CAMERAS[rig.key])
    if args.extra:
        views.update(json.loads(args.extra.read_text())[rig.key])
    for sequence, view in enumerate(args.views):
        key, _, override = view.partition("=")
        event, p, t, lens, fnum = views[key]
        event = override or event
        tick = rig.apply(event)
        cam.location = p
        point(cam, t)
        c.lens = lens
        c.dof.aperture_fstop = fnum
        c.dof.focus_distance = (Vector(p) - Vector(t)).length
        base = (args.out / view).resolve()
        s.render.filepath = str(base) + ".png"
        print("shot", view, event, tick, len(b.data.objects), flush=True)
        if args.save and not sequence:
            s.unit_settings.system = "METRIC"
            s.unit_settings.scale_length = 0.01
            s.unit_settings.length_unit = "MILLIMETERS"
            s["study"] = rig.key
            s["event"] = event
            s["step_50_hz"] = tick
            for tag in ("action", "state", "physics"):
                s["sha256_" + tag] = rig.ep[tag]
            for col, obj in rig.items.items():
                obj["milli_geom"] = int(rig.ids[col])
                obj["milli_body"] = rig.catalog[str(rig.ids[col])]["body"]
            s.render.filepath = "//" + view + ".png"
            b.ops.file.pack_all()
            b.ops.wm.save_as_mainfile(filepath=str(base) + ".blend", compress=True)
            s.render.filepath = str(base) + ".png"
        if args.build:
            continue
        b.ops.render.render(write_still=True)
        record = dict(
            key=rig.key,
            view=view,
            event=event,
            tick=tick,
            time=tick / 50,
            state=rig.ep["state"],
            physics=rig.ep["physics"],
            action=rig.ep["action"],
            render="Cycles " + b.app.version_string,
            samples=args.samples,
            backend=backend,
            pixel_width=args.width,
            camera=dict(p=p, t=t, lens=lens, fnum=fnum),
            measurements=rig.measure,
            file_sha256=sha256(Path(s.render.filepath).read_bytes()).hexdigest(),
        )
        Path(str(base) + ".json").write_text(json.dumps(record, indent=2) + "\n")
        print("saved", view, flush=True)


if __name__ == "__main__":
    render()
