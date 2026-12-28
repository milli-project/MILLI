"""Audit public commands, actual camera exposures and decoded pixels.

The extra evidence is for milli_sim.Environment runs saved with out=... .
It supplements the 50 Hz joint stream, leaving the physics packet unchanged.
"""

import json
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import mujoco as mj
import numpy as np
from PIL import Image

from engine.milli_robots import motion, signals
from .benchtest import dump
from .camera import render as render_rgb


def _require(ok, what):
    if not ok:
        raise ValueError("Scientific recording: " + what)


def _pixels(a):
    return sha256(np.ascontiguousarray(a).tobytes()).hexdigest()


def _image_file(root, tick, name):
    _require(
        Path(name).name == name and "/" not in name and "\\" not in name, "camera name"
    )
    return root / "observations" / f"{tick:06d}-{name}.png"


def save_exposure(env, tick, d, images):
    """Persist only exposures that were actually materialised, once per tick."""
    (env.path / "observations").mkdir(exist_ok=True)
    poses = {}
    for name, pixels in images.items():
        Image.fromarray(pixels).save(
            _image_file(env.path, tick, name), compress_level=1
        )
        # Intrinsics scaled to the delivered raster live in interface.calibration.
        lens = env._trial.rig.cameras[name].sample(d)
        poses[name] = dict(xyz_m=lens["xyz"], R=lens["R"])
    env._camera_poses[tick] = poses


def save_record(env, packet):
    """Bind the public ledger to episode.json, including late lazy reads."""
    path = env.path
    packet.update(
        on_demand=env.lazy,
        public_calls=env._public_calls,
        camera_poses=env._camera_poses,
        capture_receipts=[_pixels(a) for _, _, _, a in env._trial.captures],
    )
    temp = path / "engineering.json.tmp"
    dump(temp, packet)
    digest = sha256(temp.read_bytes()).hexdigest()
    temp.replace(path / "engineering.json")
    ep = json.loads((path / "episode.json").read_bytes())
    ep["recording"] = dict(version=1, engineering_sha256=digest)
    temp = path / "episode.json.tmp"
    dump(temp, ep)
    temp.replace(path / "episode.json")


def check_optics(path, ep):
    """Compare the episode with the Cycles input frozen before any exposure."""
    source = Path(path) / "optics" / "frames.json"
    if ep.get("observation_backend") != "cycles":
        _require("visual_profile" not in ep, "unexpected Cycles appearance")
        return
    if not source.exists() and "visual_profile" not in ep:
        # Legacy, unversioned trials may retain only the exposure sidecars.
        return
    _require(source.is_file(), "missing Cycles input")
    optics = json.loads(source.read_bytes())
    _require(optics["key"] == ep["key"], "Cycles workcell")
    _require(optics.get("visual_profile") == ep.get("visual_profile"), "Cycles appearance")
    if "samples" in optics:
        _require(optics["samples"] == ep["samples"], "Cycles sample budget")


def check_manifest(path, ep):
    check_optics(path, ep)
    manifest = ep.get("recording")
    f = Path(path) / "engineering.json"
    if manifest is None:
        if f.exists():
            _require(
                "public_calls" not in json.loads(f.read_bytes()),
                "missing recording manifest",
            )
        return None
    _require(
        manifest.get("version") == 1 and f.is_file(),
        "missing or unsupported public recording",
    )
    data = f.read_bytes()
    _require(
        sha256(data).hexdigest() == manifest["engineering_sha256"],
        "engineering.json digest",
    )
    packet = json.loads(data)
    report = packet["report"]
    _require(
        report["state"] == ep["state_hash"]
        and report["action_hash"] == ep["action_hash"],
        "public recording belongs to another trial",
    )
    return packet


def _commands(b, proto, calls, arrays):
    """Re-solve original Cartesian targets against the controls at their input tick."""
    mode = proto.command
    bounds = signals.bounds(b.arms, mode)
    actions, controls, auxiliary = (
        arrays["actions"],
        arrays["ctrls"],
        arrays["instrument"],
    )
    tick = 0
    exposures = [0]
    for event in calls:
        op = event["op"]
        stop = event["tick"]
        length = {"step": 1, "profile": 116, "challenge": 24}.get(op)
        _require(length and tick + length == stop <= len(actions), "command timeline")
        if op == "step":
            raw = np.asarray(event["action"], dtype=np.float64)
            cmd = motion.commands(b.arms, controls[tick], raw, bounds, mode)
            expected = np.concatenate([np.r_[q, gap] for q, gap in cmd])
            _require(
                np.array_equal(expected, actions[tick]),
                f"converted {mode} command at {tick}",
            )
        else:
            # Instrument cycles hold the previous command, or the initial arm
            # readout when the very first operation is a screen profile.
            hold = actions[tick - 1] if tick else actions[0]
            _require(np.all(actions[tick:stop] == hold), f"{op} arm hold")
            if op == "challenge":
                _require(
                    tick and b.scene.key in {"S03", "S17", "S22"}, "invalid challenge"
                )
                ramp = [0.25, 0.5, 0.75] + [1.0] * 16 + [0.75, 0.5, 0.25, 0.0, 0.0]
                expected = np.array(ramp)[:, None] * float(b.scene.proof_load)
            else:
                _require(b.scene.key == "S05", "invalid profile")
                from .core import ease

                up = ease(np.arange(1, 19) / 18)
                cycle = np.r_[up, np.ones(11), 1.0 - up, np.zeros(11)] * (-np.pi / 2)
                expected = np.zeros((116, 2))
                expected[:58, 0] = expected[58:, 1] = cycle
            _require(
                np.array_equal(auxiliary[tick:stop], expected),
                f"{op} instrument stream",
            )
        tick = stop
        if tick - exposures[-1] >= proto.stride:
            exposures.append(tick)
    _require(tick == len(actions), "incomplete command timeline")
    return set(exposures) if proto.cameras else set()


def _restore(b, d, t, arrays):
    d.qpos[:] = arrays["states"][t]
    d.qvel[:] = arrays["velocity"][t]
    d.ctrl[:] = arrays["ctrls"][t]
    d.time = t / b.hz
    mj.mj_forward(b.m, d)


def _automatic(path, b, packet, proto, arrays, allowed, render):
    hashes, poses = packet["camera_receipts"], packet["camera_poses"]
    ticks = {int(t) for t in hashes}
    _require(hashes.keys() == poses.keys() and ticks <= allowed, "exposure timeline")
    _require(packet["on_demand"] or ticks == allowed, "missing eager exposure")
    d = mj.MjData(b.m)
    w, h = proto.width, proto.width * 3 // 4
    n = 0
    for t in sorted(ticks):
        row, extrinsics = hashes[str(t)], poses[str(t)]
        _require(
            set(row) == set(proto.cameras) == set(extrinsics),
            f"camera inventory at {t}",
        )
        _restore(b, d, t, arrays)
        if render:
            active = getattr(b.scene, "active", None)
            fresh = render_rgb(
                b.m, d, proto.cameras, (w, h), lit=active(b.m, d) if active else None
            )
        for name, expected in row.items():
            lens = b.rig.cameras[name].sample(d)
            pose = extrinsics[name]
            _require(
                np.allclose(lens["xyz"], pose["xyz_m"], rtol=0, atol=1e-12)
                and np.allclose(lens["R"], pose["R"], rtol=0, atol=1e-12),
                f"extrinsics at {t}/{name}",
            )
            file = _image_file(path, t, name)
            _require(file.is_file(), f"missing exposure at {t}/{name}")
            with Image.open(file) as im:
                _require(im.size == (w, h) and im.mode == "RGB", "exposure format")
                _require(
                    _pixels(np.asarray(im)) == expected, f"pixel digest at {t}/{name}"
                )
            if render:
                _require(
                    _pixels(fresh[name]) == expected,
                    f"rendered pixels differ at {t}/{name}",
                )
            n += 1
    return n


def _snapshots(path, b, ep, receipts, arrays, render):
    """Manual RGB, measurement ports and flip screens use their own exposure clocks."""
    _require(len(receipts) == len(ep["captures"]), "manual exposure inventory")
    d = mj.MjData(b.m)
    refreshed = 0
    for cap, expected in zip(ep["captures"], receipts, strict=True):
        name, t, file = cap["lens"]["name"], cap["tick"], cap["file"]
        _require(
            Path(file).name == file and (path / file).is_file(), "manual exposure path"
        )
        with Image.open(path / file) as im:
            _require(
                _pixels(np.asarray(im)) == expected,
                f"manual pixel digest at {t}/{name}",
            )
        _restore(b, d, t, arrays)
        if name in b.rig.cameras:
            _require(
                signals.plain(b.rig.cameras[name].sample(d)) == cap["lens"],
                "manual calibration",
            )
            # Cycles is checked against its own source render by assurance.capture_checks.
            if not render or ep["observation_backend"] == "cycles":
                continue
            active = getattr(b.scene, "active", None)
            image = render_rgb(b.m, d, [name], lit=active(b.m, d) if active else None)[
                name
            ]
        elif b.scene.key == "S05":
            from .gates import GATES
            from .profiler import FIELD, SCALE

            lens = dict(name=name, scale_mm_per_pixel=SCALE, field=FIELD)
            _require(signals.plain(lens) == cap["lens"], "profiler calibration")
            image = b.scene.screen(b.m, d, GATES.index(name.removesuffix("_screen")), t)
        else:
            _require(name in b.scene.ports, "unknown measurement channel")
            image, lens = b.scene.expose(b.m, d, name)
            _require(signals.plain(lens) == cap["lens"], "instrument calibration")
        _require(_pixels(image) == expected, f"replayed exposure differs at {t}/{name}")
        refreshed += 1
    return refreshed


def verify_record(path, b, *, render=False):
    """Check evidence against a reopened or freshly integrated workcell, without stepping it."""
    path = Path(path)
    ep = json.loads((path / "episode.json").read_bytes())
    packet = check_manifest(path, ep)
    _require(ep["identity"]["compiled"] == b.identity["compiled"], "model mismatch")
    with np.load(path / "episode.npz", allow_pickle=False) as z:
        arrays = {
            k: z[k] for k in ("states", "velocity", "actions", "ctrls", "instrument")
        }
    for field, key in (("states", "state_hash"), ("actions", "action_hash")):
        _require(_pixels(arrays[field]) == ep[key], field + " digest")
    if packet is None:
        # A Session directly accepts joint commands. It does not expose the
        # Environment's additional Cartesian or asynchronous camera interface.
        receipts = ep.get("capture_receipts")
        if receipts is None and (path / "live.json").exists():
            receipts = json.loads((path / "live.json").read_bytes())["pixels_sha256"]
        if receipts is None:
            return dict(status="session_or_legacy", public_commands_verified=False)
        refreshed = _snapshots(path, b, ep, receipts, arrays, render)
        return dict(
            status="joint_session",
            mode="joint",
            public_commands_verified=True,
            calls=len(arrays["actions"]),
            manual_frames=len(receipts),
            manual_rerendered=refreshed,
        )
    proto = SimpleNamespace(**packet["spec"]["protocol"])
    proto.has_rgb = proto.observation in ("rgb", "rgb_proprio")
    _require(packet["report"]["command"] == proto.command, "command mode")
    camera_cal = signals.sensors(b.m, b.rig, proto)
    _require(
        signals.plain(camera_cal) == packet["interface"]["calibration"]["cameras"],
        "intrinsics",
    )
    if "capture_receipts" in ep:
        _require(
            ep["capture_receipts"] == packet["capture_receipts"],
            "manual receipts differ",
        )
    allowed = _commands(b, proto, packet["public_calls"], arrays)
    n = _automatic(path, b, packet, proto, arrays, allowed, render)
    manual = _snapshots(path, b, ep, packet["capture_receipts"], arrays, render)
    return dict(
        status="verified",
        public_commands_verified=True,
        mode=proto.command,
        calls=len(packet["public_calls"]),
        automatic_frames=n,
        automatic_rerendered=n if render else 0,
        manual_frames=len(packet["capture_receipts"]),
        manual_rerendered=manual,
    )
