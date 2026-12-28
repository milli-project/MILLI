"""Offline global-shutter study at actual S28 and S29 head camera events.

MuJoCo extracts 41 measured transforms per rigid part. Blender traces the
animated 3D models. It never sees the saved RGB pixels. Commands and verdicts
remain tied to the original instantaneous captures.
"""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess

import numpy as np


def digest(array):
    return sha256(np.asarray(array).tobytes()).hexdigest()


def window(dense, states, step):
    if (type(step) is not int or not 1 <= step < len(states)
            or dense.shape != ((len(states)-1)*40 + 1, states.shape[1])
            or not np.array_equal(dense[::40], states) or not np.isfinite(dense).all()):
        raise ValueError("Missing or inconsistent 2 kHz history")
    return dense[(step-1)*40:step*40+1]


def prepare(source, out, tick):
    import mujoco as mj
    from engine.milli_scientific.workcells.skin import reopen
    from engine.milli_scientific.workcells.frames import geometry
    from engine.milli_scientific.workcells.live_optics import rows
    from engine.milli_scientific.workcells.sensor import check_exposure
    from engine.milli_scientific.workcells.verification import verify_pack

    verify_pack(source)
    b, ep = reopen(source)
    if (ep["key"] not in {"S28", "S29"} or ep["observation_backend"] != "cycles"
            or b.m.opt.timestep != .0005 or b.hz != 50):
        raise ValueError("Select an S28 or S29 Cycles recording at 50 Hz / 2 kHz")
    matches = [x for x in ep["captures"] if x["lens"]["name"] == "head" and x["tick"] == tick]
    if len(matches) != 1:
        raise ValueError("Expected one actual head-camera request at this time")
    shot = matches[0]
    b.studio_appearance = {"visual_profile": ep["visual_profile"]} if "visual_profile" in ep else {}
    saved = source/"optics"/shot["file"]
    receipt = json.loads(saved.with_suffix(".json").read_bytes())
    pixels = check_exposure(receipt, saved, tick, shot["lens"], ep["samples"], b.studio_appearance)
    if digest(pixels) != ep["capture_receipts"][ep["captures"].index(shot)]:
        raise ValueError("Renderer and controller received different pixels")
    with np.load(source/"episode.npz") as data, np.load(source/"dense.npz") as dense:
        b.states, b.ctrls = data["states"], data["ctrls"]
        b.samples, b.actions = data["velocity"], data["actions"][:tick]
        history = window(dense["q"], b.states, tick)
    packet = out/"packet"
    packet.mkdir(parents=True, exist_ok=False)
    ids = list(geometry(b, packet))
    m, d = b.m, b.d
    d.qpos[:], d.qvel[:], d.ctrl[:] = b.states[tick], b.samples[tick], b.ctrls[tick]
    d.time += tick/b.hz
    mj.mj_forward(m, d)
    signature = rows(b, ids, packet, shot["lens"])
    if signature != receipt["source"]:
        raise ValueError("Endpoint geometry differs from the archived camera")
    poses = []
    for q in history:
        d.qpos[:] = q
        mj.mj_forward(m, d)
        cam = next(c for c in b.rig.poses(d) if c["name"] == "head")
        if not all(np.allclose(cam[k], shot["lens"][k], rtol=0., atol=1e-12) for k in ("xyz", "R", "K")):
            raise ValueError("Moving camera requires its own continuous pose history")
        poses.append(np.column_stack([d.geom_xpos[ids]*1000, d.geom_xmat[ids]]))
    with np.load(packet/"poses.npz") as recorded:
        if not np.array_equal(recorded["world"][-1], poses[-1]):
            raise ValueError("End of shutter differs from the recorded geometry")
    np.save(packet/"window.npy", poses)
    info = dict(cell=ep["key"], tick=tick, camera="head", hz=2000, poses=len(poses),
                model=ep["identity"]["compiled"], reset=ep["identity"]["initial_sha256"],
                state=ep["state_hash"], geometry=signature["poses_sha256"],
                q_sha256=digest(history), window_sha256=digest(poses),
                original_sha256=receipt["sha256"], original_pixels_sha256=digest(pixels), source_spp=ep["samples"])
    (packet/"shutter.json").write_text(json.dumps(info, indent=2)+"\n")
    return info


def render(packet, mode, samples, motion_steps):
    """Blender worker. All 41 measured transforms fit in one 20 ms frame."""
    from studio.observer import Optics, b, s, WORLD
    from studio.timeline import animate

    info = json.loads((packet/"shutter.json").read_bytes())
    output = packet.parent
    sensor = Optics(packet, output, samples)
    tick, rig = info["tick"], sensor.rig
    rig.apply(tick)
    lens = next(c for c in rig.ep["observations"][str(tick)]["cameras"] if c["name"] == "head")
    poses = np.load(packet/"window.npy")
    if digest(poses) != info["window_sha256"] or not np.array_equal(poses[-1], rig.poses[-1]):
        raise ValueError("Inconsistent shutter packet")
    s.render.fps = 50
    s.render.fps_base = 1
    # The static null uses the same shutter path and sample budget, with
    # constant keyframes. Separates temporal sampling from actual movement.
    s.render.use_motion_blur = mode != "instant"
    s.render.motion_blur_position = "END"
    duration = {"instant": 0, "static": 20, "short": 5, "long": 20}[mode]
    s.render.motion_blur_shutter = duration/20 if duration else 1.
    s.cycles.rolling_shutter_type = "NONE"
    s.cycles.use_adaptive_sampling = False
    s.render.threads_mode = "FIXED"
    transform = np.asarray(WORLD)
    dynamic = {}
    for col, obj in rig.items.items():
        part = poses[:, col]
        if np.max(abs(part-part[-1])) < 1e-10:
            continue
        if obj.parent is not None:
            raise ValueError(f"Expected world transforms for {obj.name}")
        if mode in {"static", "instant"}:
            part = np.broadcast_to(part[-1], part.shape)
        positions = .1*part[:, :3] @ transform.T
        rotation = transform @ part[:, 3:].reshape(-1, 3, 3)
        # Blender skips matrix_world updates on hidden collision proxies.
        # Evaluate them for validation too. Keep hide_render untouched.
        obj.hide_viewport = False
        animate(obj, positions, rotation)
        dynamic[col] = (obj, positions, rotation)
        for curve in obj.animation_data.action.fcurves:
            for k, key in enumerate(curve.keyframe_points):
                key.co.x = 1 + k/40.
            curve.update()
    if not dynamic:
        raise ValueError("No moving geometry")
    for obj in s.objects:
        if obj.type in {"MESH", "CURVE"}:
            obj.cycles.use_motion_blur = True
            obj.cycles.motion_steps = motion_steps
            obj.cycles.use_deform_motion = False
    # Validate actual Blender transforms at every recorded instant. Monitor
    # object origins and orientations separately (mm, rotation elements).
    p_err = q_err = 0.
    for i in range(41):
        s.frame_set(1 + i//40, subframe=(i % 40)/40)
        for obj, positions, rotation in dynamic.values():
            world = np.asarray(obj.matrix_world)
            p_err = max(p_err, float(np.max(abs(world[:3, 3]-positions[i])))*10)
            q_err = max(q_err, float(np.max(abs(world[:3, :3]-rotation[i]))))
    if p_err > .0002 or q_err > 2e-6:
        raise ValueError(f"Animated geometry drifted: {p_err} mm, rotation {q_err}")
    report = sensor.expose(lens, mode, tick)
    report.update(info, mode=mode, shutter_ms=duration, position=s.render.motion_blur_position,
                  motion_steps=motion_steps, animated_geoms=len(dynamic),
                  max_translation_mm=p_err, max_rotation_element=q_err,
                  adaptive=s.cycles.use_adaptive_sampling, threads=s.render.threads,
                  denoising=s.cycles.use_denoising, render_seed=s.cycles.seed)
    (output/(mode+".json")).write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(mode, report["sha256"], p_err, q_err, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("episode", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--tick", type=int, required=True)
    p.add_argument("--samples", type=int, default=48)
    p.add_argument("--threads", type=int, default=2)
    p.add_argument("--motion-steps", type=int, default=3, choices=range(1, 6))
    p.add_argument("--modes", nargs="+", choices=("instant", "static", "short", "long"),
                   default=("instant", "static", "short", "long"))
    args = p.parse_args()
    if args.samples < 1 or not 1 <= args.threads <= 64 or len(args.modes) != len(set(args.modes)):
        p.error("Use positive samples, 1–64 threads and distinct modes")
    if args.out.exists():
        p.error("Use a new output directory")
    info = prepare(args.episode, args.out, args.tick)
    print(info, flush=True)
    from tools.scientific_survey import ROOT, LAB
    python = os.getenv("MILLI_STUDIO_PYTHON", str(ROOT/"engine/optics/cpu/bin/python"))
    env = dict(os.environ, PYTHONPATH=str(LAB), THREADS=str(args.threads),
               OMP_NUM_THREADS=str(args.threads), OPENIMAGEIO_THREADS=str(args.threads))
    if "MILLI_STUDIO_LIB" in env:
        env["LD_LIBRARY_PATH"] = env["MILLI_STUDIO_LIB"] + ":" + env.get("LD_LIBRARY_PATH", "")
    for mode in args.modes:
        with (args.out/(mode+".log")).open("xb") as f:
            subprocess.run([python, str(Path(__file__).resolve()), "--worker", str(args.out/"packet"),
                            mode, str(args.samples), str(args.motion_steps)],
                           check=True, env=env, stdout=f, stderr=subprocess.STDOUT)
        print(info["cell"], mode, "complete", flush=True)


if __name__ == "__main__":
    import sys
    if len(sys.argv) == 6 and sys.argv[1] == "--worker":
        render(Path(sys.argv[2]), sys.argv[3], int(sys.argv[4]), int(sys.argv[5]))
    else:
        main()
