"""Pack one complete 50 Hz MILLI run as an editable Blender scene and cameras.

Only measured rigid motion is animated. No pose fitting, tweening of images, drivers,
Python expressions, event-time remapping or external paths are required for playback.
"""

import argparse
from pathlib import Path
from hashlib import sha256
import json
from collections import defaultdict
import numpy as np
from .photo import Rig, CAMERAS, dress, b, s, Vector, point
from .equipment import WORLD
from mathutils import Matrix
from .lcd import segments


def camera(name, mode="shot"):
    c = b.data.cameras.new(name)
    c.clip_start = 0.3 if mode == "rgb" else 0.055
    c.clip_end = 1000.0
    c.sensor_fit = "HORIZONTAL"
    c.sensor_width = 36.0
    cam = b.data.objects.new(name, c)
    s.collection.objects.link(cam)
    cam["type"] = mode
    cam.data.display_size = 1.6
    return cam


def shot(name, view):
    event, p, t, f, n = view
    cam = camera("View / " + name)
    cam.location = p
    point(cam, t)
    cam.data.lens = f
    cam.data.dof.use_dof = True
    cam.data.dof.aperture_blades = 8
    cam.data.dof.aperture_fstop = n
    cam.data.dof.focus_distance = (Vector(p) - Vector(t)).length
    cam["event"] = str(event)
    return cam


def channel(obj, property_name, values, hold=False):
    v = np.asarray(values, dtype=float)
    if v.ndim == 1:
        v = v[:, None]
    if obj.animation_data is None:
        obj.animation_data_create()
    data = obj.animation_data
    if data.action is None:
        data.action = b.data.actions.new(obj.name + " · measured")
    action = data.action
    for j, a in enumerate(v.T):
        f = action.fcurves.new(data_path=property_name, index=j)
        if hold:
            ids = np.r_[0, 1 + np.flatnonzero(np.diff(a) != 0)]
        else:
            ids = np.arange(len(a))
        f.keyframe_points.add(len(ids))
        x = np.column_stack([ids + 1, a[ids]]).astype("f").ravel()
        f.keyframe_points.foreach_set("co", x)
        mode = "CONSTANT" if hold else "LINEAR"
        for vtx in f.keyframe_points:
            vtx.interpolation = mode
        f.update()
    # The 4.5 compatibility API creates a legacy slot only at first curve.
    # Bind it explicitly, otherwise the saved Action exists but never plays.
    if len(action.slots) != 1:
        raise ValueError("unexpected action slots")
    data.action_slot = action.slots[0]


def animate(obj, xyz, Q):
    # Sign continuity preserves measured rotations through 180 degrees.
    q = np.asarray([list(Matrix(x).to_quaternion()) for x in Q])
    flipped = (q[1:] * q[:-1]).sum(-1) < 0
    q[1:] *= (1.0 - 2.0 * (np.cumsum(flipped) % 2))[:, None]
    obj.rotation_mode = "QUATERNION"
    channel(obj, "location", xyz)
    channel(obj, "rotation_quaternion", q)


def robot_cameras(rig):
    obs = rig.ep["observations"]
    for i, k in enumerate(obs["0"]["cameras"]):
        a = camera("RGB / " + k["name"], "rgb")
        a.data.lens = k["K"][0] * 36 / 640
        a["name"] = k["name"]
        a["K"] = k["K"]
        a["resolution"] = [640, 480]
        seq = [obs[str(tick)]["cameras"][i] for tick in rig.ticks]
        r = np.asarray([c["R"] for c in seq])
        xyz = np.asarray([c["xyz"] for c in seq])
        animate(a, 100.0 * xyz @ np.array(WORLD).T, np.array(WORLD) @ r)


def motion(rig):
    owners = defaultdict(list)
    for col, obj in rig.items.items():
        g = int(rig.ids[col])
        owner = rig.catalog[str(g)]["body"]
        obj["milli_geom"] = g
        obj["milli_body"] = owner
        owners[owner].append(col)
    dynamic = {}
    for owner, cols in owners.items():
        # Entire welded subassemblies move with one measured transform.
        a = rig.poses[:, cols[0]]
        W = np.asarray(WORLD)
        Q = W @ a[:, 3:].reshape(-1, 3, 3)
        x = (a[:, :3] @ W.T) * 0.1
        d = Q @ Q[0].T
        p = x - d @ x[0]
        if np.max(np.abs(d - np.eye(3))) < 1.0e-12 and np.max(abs(p)) < 1.0e-10:
            continue
        anchor = b.data.objects.new("Motion / " + owner, None)
        anchor.empty_display_size = 0.1
        anchor["body"] = owner
        s.collection.objects.link(anchor)
        # Avoid cancellation of a large world-space translation during a
        # complete spin. Express child offsets in the first sampled body frame
        # about its own pivot, with the recorded orientation left intact.
        local_origin = rig.key in ("S29", "S30")
        worst = 0
        for col in cols:
            tr = rig.poses[:, col]
            gt = tr[:, :3] @ W.T
            worst = max(worst, float(abs(gt - (d @ gt[0] + p * 10)).max()))
            rig.items[col].parent = anchor
            if local_origin:
                rig.items[col].location = Vector((gt[0] * 0.1 - x[0]).tolist())
        if worst > 0.00001:
            raise ValueError((owner, worst))
        dynamic[owner] = [len(cols), worst]
        animate(anchor, x if local_origin else p, d)
    return dynamic


def displays(rig):
    if rig.key not in ("S01", "S05", "S11", "S26"):
        from .edition import bake

        return bake(rig, channel)
    data = [rig.ep["observations"][str(t)]["data"] for t in rig.ticks]
    if rig.key == "S26":
        active = [segments(item["weigh"]) for item in data]
        for name, obj in rig.byname.items():
            if name.startswith("LCD/"):
                dark = np.array([name not in st for st in active], dtype=int)
                channel(obj, "hide_render", dark, True)
                channel(obj, "hide_viewport", dark, True)
    if rig.key == "S05":
        from .spot import spot_state

        positions, hidden = zip(*(spot_state(d) for d in data))
        for o in s.objects:
            if "aperture_spot" in o:
                channel(o, "location", positions)
                channel(o, "hide_render", hidden, True)
                channel(o, "hide_viewport", hidden, True)


def pack(root, out, samples, width):
    out.mkdir(exist_ok=True, parents=True)
    rig = Rig(root)
    if rig.ep.get("stride") != 1 or not np.array_equal(np.arange(len(rig.ticks)), rig.ticks):
        raise RuntimeError("Export all frames with --stride 1")
    dress(rig)
    # Preserve near-singular rotations. Converting a world matrix to default
    # Euler angles loses roll at the upright wrist on both robot families.
    for part in rig.items.values():
        part.rotation_mode = "QUATERNION"
    rig.apply(0)
    from .installed import decor

    decor(rig, out)
    s.unit_settings.system = "METRIC"
    s.unit_settings.scale_length = 0.01
    s.unit_settings.length_unit = "MILLIMETERS"
    s.frame_start = 1
    s.frame_end = len(rig.ticks)
    s.render.fps = rig.ep["hz"]
    s.render.fps_base = 1.0
    for k, tick in rig.ep["events"].items():
        if not k.startswith(
            ("grasp-confirmed", "angle-command", "turn-", "pre-", "axis-", "near-head")
        ):
            s.timeline_markers.new(k, frame=tick + 1)
    for key in ("state", "physics", "action"):
        s["sha256_" + key] = rig.ep[key]
    s["study"] = rig.key
    s["clock"] = "Simulation time is (frame - 1) / 50 seconds"
    s["sensor_render"] = "Select RGB camera and 640 x 480, 100% scale"
    body = motion(rig)
    robot_cameras(rig)
    displays(rig)
    for name, view in CAMERAS[rig.key].items():
        c = shot(name, view)
        if name == "hero":
            s.camera = c
    event = CAMERAS[rig.key]["hero"][0]
    s.frame_set(1 + rig.ep["events"].get(event, rig.ep["events"]["final"]))
    s.render.resolution_x = width
    s.render.resolution_y = round(width * 9.0 / 16.0)
    s.render.resolution_percentage = 100
    s.render.filepath = "//replay/" + rig.key + "-"
    s.render.image_settings.file_format = "PNG"
    s.render.image_settings.color_mode = "RGB"
    s.render.threads_mode = "AUTO"
    s.cycles.samples = samples
    s.cycles.seed = 519
    s.render.use_persistent_data = True
    s.render.use_motion_blur = False
    for screen in b.data.screens:
        for a in screen.areas:
            if a.type == "VIEW_3D":
                a.spaces.active.region_3d.view_perspective = "CAMERA"
                a.spaces.active.overlay.show_overlays = False
                a.spaces.active.shading.color_type = "MATERIAL"
                a.spaces.active.clip_end = 1100.0
    print("moving", len(body), "last", s.frame_end, flush=True)
    b.ops.file.pack_all()
    name = out / (rig.key + ".blend")
    b.ops.wm.save_as_mainfile(filepath=str(name.resolve()), compress=True)
    record = dict(
        installed={
            n: sha256((out / n).read_bytes()).hexdigest()
            for n in ("installed.json", "installed.npz")
        },
        objects=len(s.objects),
        frames=s.frame_end,
        body=body,
        state=rig.ep["state"],
        action=rig.ep["action"],
        physics=rig.ep["physics"],
        sha256=sha256(name.read_bytes()).hexdigest(),
    )
    (out / "package.json").write_text(json.dumps(record, indent=2) + "\n")
    print("archive", rig.key, record["objects"], flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--samples", type=int, default=48)
    p.add_argument("--width", type=int, default=2560)
    args = p.parse_args()
    pack(args.root, args.out, args.samples, args.width)
