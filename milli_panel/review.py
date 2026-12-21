"""Offline shots of scored trajectories. The review lens is never an observation."""
import hashlib
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image


def lens(scene, detail=False):
    """Bench-relative mount. Offsets and horizontal spans at focus are in mm."""
    centre, offset, span = {
        'dial': ((0, 0, 20), (108, -148, 242), 205),
        'index': ((0, 0, 21), (158, 139, 257), 211),
        'sleeve': ((0, 0, 18), (176, -175, 205), 212),
        'recover': ((0, 0, 24), (244, -104, 187), 204),
        'thread': ((-38, 0, 26), (181, -226, 104), 189),
        'pull': ((27, 0, 25), (185, -263, 105), 215),
        'inspect': ((-10, 0, 19), (315, -66, 264), 246),
        'conveyor': ((-8, 0, 22), (278, -127, 222), 295),
    }.get(scene.task, ((0, 0, 20), (322, -84, 382), 287))
    if detail:
        centre, offset, span = {
            'index': ((-30, 0, 22), (-88, -126, 75), 81),
            'dial': ((24, 0, 23), (120, -127, 120), 108),
            'thread': ((-5, 0, 32), (143, -99, 40), 89),
            'pull': ((6, 0, 32), (-126, -118, 49), 87),
            'sleeve': ((-31, 36, 30), (-177, -39, 76), 79),
            'recover': ((0, 43*getattr(scene, "side", 1), 30), (155, -53, 103), 111),
            'conveyor': ((25, 23, 25), (152, -53, 88), 146),
            'inspect': ((32, 0, 28), (126, -43, 152), 66),
        }.get(scene.task, ((0, 0, 27), (147, -39, 107), 139))
    distance = np.linalg.norm(offset)
    back = np.array(offset)/distance
    right = np.cross([0., 0., 1.], back)
    right /= np.linalg.norm(right)
    camera = (scene.origin+centre+np.array(offset))*.001
    f = 640.*distance/span
    return dict(name="review", xyz=camera.tolist(), K=[f, f, 319.5, 239.5],
                R=np.column_stack((right, np.cross(back, right), back)).tolist(),
                focus=distance*.001, fstop=32. if detail else 21.)


def camera(env, data, name):
    if name in ('review', 'detail'):
        return lens(env.scene, detail=name == 'detail')
    if name not in env.rig.cameras:
        raise ValueError(f'No such camera {name}')
    return env.rig.cameras[name].sample(data)


def file_digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replay(env, record, trace):
    """Recompute each transition, including powered joints and task callbacks."""
    env.reset(seed=record["seed"])
    if (env.task.name != record["task"] or env.protocol.hz != record["hz"]
            or env.task.version != record["specification"]["version"]
            or env.manifest["model_sha"] != str(trace["model_sha"])):
        raise ValueError("Model changed since recording")
    q, actions = trace["qpos"], trace["actions"]
    if len(q) != len(actions)+1 or not np.array_equal(q[0], env.d.qpos):
        raise ValueError("Invalid initial pose or frame count")
    for i, command in enumerate(actions, 1):
        env.step(command)
        if not np.array_equal(q[i], env.d.qpos):
            raise ValueError(f"Pose diverged at control tick {i}")
    actual = env.contact_trace()
    for key in ("columns", "samples", "hz"):
        if not np.array_equal(trace[key], actual[key]):
            raise ValueError(f"Contact trace differs for {key}")
    if env.report() != record["report"]:
        raise ValueError("Recomputed score differs")
    return q


def shot_index(env, label):
    if label == "final":
        return env.ticks
    if label.isdecimal():
        idx = int(label)
        if idx <= env.ticks:
            return idx
    else:
        for event in env.report().get("events", []):
            if event["event"] == label:
                # The recorded state immediately following a physics event.
                return int(np.ceil(event["time_s"]*env.protocol.hz-1.e-8))
    raise ValueError(f"No frame {label!r} among {env.ticks+1} states")


def render(source, out, shots, width, samples, threads):
    """Check the recorded model, reproduce the grade, and only then render."""
    from . import environment
    from engine.visual_profile import stamp

    source, out = Path(source).resolve(), Path(out).resolve()
    info = json.loads((source/"episode.json").read_text(encoding="utf-8"))
    trace_path = source/"trajectory.npz"
    digest = file_digest(trace_path)
    if info.get("trace_sha256") != digest:
        raise ValueError("Expected an intact trajectory from milli_panel demo")
    if not shots or len(set(shots)) != len(shots):
        raise ValueError("Specify distinct camera-frame pairs")
    with environment(info["task"], difficulty=info["difficulty"], hz=info["hz"]) as env:
        from milli_living.render import Renderer
        with np.load(trace_path, allow_pickle=False) as trace:
            q = replay(env, info, trace)
        selected = {}
        for shot in shots:
            view, label = shot.split("-", 1)
            if view not in ("review", "detail", *env.rig.keys):
                raise ValueError(f"Unknown view {view}")
            selected[shot] = (view, shot_index(env, label))
        out.mkdir(parents=True, exist_ok=False)
        d = mj.MjData(env.m)
        engine = Renderer(env.m, env.task.arm, env.scene, width, samples, threads, film=True)
        try:
            manifest = dict(task=info["task"], revision=env.task.version, seed=info["seed"],
                            difficulty=info["difficulty"], hz=info["hz"], trace_sha256=digest,
                            model_sha=env.manifest["model_sha"], visual_profile=stamp() or "legacy",
                            width=width, height=width*3//4, samples=samples,
                            intrinsics_reference_px=[640, 480], frames={})
            for shot, (view, i) in selected.items():
                d.qpos[:] = q[i]
                mj.mj_forward(env.m, d)
                mount = camera(env, d, view)
                image = engine.frame(d, mount)
                path = out/(shot.replace("/", "_").replace(":", "_")+".png")
                Image.fromarray(image).save(path)
                manifest["frames"][shot] = dict(
                    path=path.name, view=view, onboard=view in env.rig.keys, tick=i, time_s=i/info["hz"],
                    camera=mount, projection_error_640_px=engine.last["pixel_error"],
                    qpos_sha256=hashlib.sha256(q[i].tobytes()).hexdigest(), png_sha256=file_digest(path))
                print(path, flush=True)
            (out/"frames.json").write_text(json.dumps(manifest, indent=2, allow_nan=False)+"\n",
                                          encoding="utf-8")
        finally:
            engine.close()
