"""Draw the M3 instrument at measured events, including between two stored poses.

Recover a requested pre-integration pose by integrating the recorded commands
from the preceding checkpoint. Verify the complete local interval, including
the next checkpoint, before exposing either of the original AC-One cameras.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np
from PIL import Image

import milli_sim
from engine.visual_profile import light_seed, profile, revision, stamp
from tools.m3_loads import GRIP_COLUMNS, fingerprint, raw, run_name

CAMERAS = ("head", "right_wrist")
GRIP_EVENTS = "m3.grip/2"
BASIC_EVENTS = "m3.basic/1"


def grip_events(dataset, meta):
    """Keep original v3 exposures readable without silently dropping new events."""
    schema = dataset.get("event_schema")
    visual = dataset["visual_profile"]
    if visual == "visual-v3-reference":
        if schema is not None or meta.get("variant") == "relieved":
            raise ValueError("Unexpected legacy M3 event set")
        return False
    if visual != revision("reference", None, cell="04"):
        raise ValueError("Unknown M3 optics")
    if schema is None and meta["mode"] != "undo":
        # Tightening and storage predate the new undo events.
        return False
    if schema not in (GRIP_EVENTS, BASIC_EVENTS):
        raise ValueError("Unknown M3 event set")
    return schema == GRIP_EVENTS and meta["mode"] == "undo"


def events(trace, mode, *, grip=True):
    """Include both endpoints, even if a peak happens at an endpoint."""
    if len(trace) < 2 or mode not in ("drive", "undo", "store"):
        raise ValueError("Unsupported M3 recording")
    selected = defaultdict(list)
    selected[0].append("initial")
    if mode != "store":
        sign = -1 if mode == "undo" else 1
        turns = sign*(trace[:, 2] - trace[0, 2])
        for value in (.25, 6.25):
            reaches = np.flatnonzero(turns >= value)
            if reaches.size:
                selected[int(reaches[0])].append("turn_" + str(value))
        selected[int(np.argmax(abs(trace[:, 8])))].append("torque")
        if trace[:, 17].max() > 0:
            selected[int(np.argmax(trace[:, 17]))].append("seat")
        if mode == "undo" and grip:
            # Match the engineering overlap check. A later regrasp can be
            # more heavily loaded than the initial breakaway.
            overlap = trace[:, GRIP_COLUMNS].max(axis=1)
            if overlap.max() > 0:
                selected[int(overlap.argmax())].append("grip_overlap")
            # First half-turn, excluding stationary insert and handoff.
            # Trigger on measured rotation, not the command stage schedule.
            starts = np.flatnonzero(turns >= .01)
            stops = np.flatnonzero(turns >= .49)
            if len(starts) and len(stops):
                begin, end = int(starts[0]), int(stops[0])+1
                force = trace[begin:end, 10:12].max(axis=1)
                if force.max() > 0:
                    selected[begin + int(force.argmax())].append("breakaway_grip")
    else:
        selected[int(np.argmax(trace[:, 22]))].append("rack")
        selected[int(np.argmax(trace[:, 21]))].append("jaw")
    selected[len(trace)-1].append("last")
    return dict(sorted(selected.items()))


def recover(m, d, archive, trace, step, substeps):
    """Replay one whole checkpoint interval and retain the state before step."""
    from fastener.sensing import Native, load, state

    if not 0 <= step < len(trace):
        raise ValueError("Out-of-range exposure")
    n = int(np.searchsorted(archive["sample_ms"]*substeps, step, side="right"))
    start_ms = int(archive["sample_ms"][n-1]) if n else 0
    end_ms = int(archive["sample_ms"][n])
    start = start_ms*substeps
    mj.mj_resetData(m, d)
    load(d, archive["states"][n-1] if n else archive["initial"])
    witness = Native(m)
    witness.reset(d)
    block = np.zeros(((end_ms-start_ms)*substeps, Native.width))
    for t in range(start_ms, end_ms):
        d.ctrl[:] = archive["commands"][t]
        lo = (t-start_ms)*substeps
        hi = lo + substeps
        if lo <= step-start < hi:
            if lo < step-start:
                witness.measure(d, block[lo:step-start])
            pose = state(d)
            lo = step-start
        witness.measure(d, block[lo:hi])
    np.testing.assert_array_equal(state(d), archive["states"][n])
    reference = trace[start:end_ms*substeps]
    # The witness sets an independent time and angle origin at reset.
    np.testing.assert_array_equal(reference[:, 1], block[:, 1])
    np.testing.assert_array_equal(reference[:, 3:], block[:, 3:])
    np.testing.assert_allclose(np.diff(reference[:, 2]), np.diff(block[:, 2]), rtol=0, atol=1e-12)
    np.testing.assert_allclose(pose[0]-archive["initial"][0], trace[step, 0], rtol=0, atol=1e-9)
    load(d, pose)
    mj.mj_forward(m, d)
    return pose


def index(meta, trace, step, names, pose):
    row = trace[step]
    return dict(labels=names, step=step, pose_sha256=fingerprint(pose),
                seconds=step*meta["solver_dt_s"], depth_mm=float(row[1]),
                clockwise_turns=float(row[2]), downward_N=float(row[9]),
                drive_mNm=float(row[8])*(1 if meta["mode"] == "undo" else -1),
                seat_z_N=float(row[17]), rack_normal_N=float(row[22]))


def finger_contacts(m, d, reading):
    """Cross-check the witness against contact patches at the exposure pose."""
    key = d.body("L_key")
    pads = (m.body("right_link17").id, m.body("right_link18").id)
    points = []
    force = np.zeros(2)
    overlap = np.zeros(2)
    wrench = np.empty(6)
    for j, contact in enumerate(d.contact):
        a, b = contact.geom
        if m.geom_bodyid[a] == key.id:
            a, b = b, a
        if m.geom_bodyid[b] != key.id or m.geom_bodyid[a] not in pads:
            continue
        side = pads.index(m.geom_bodyid[a])
        wrench.fill(0.)
        if contact.efc_address >= 0:
            mj.mj_contactForce(m, d, j, wrench)
        xyz = key.xmat.reshape(3, 3).T @ (contact.pos - key.xpos)
        depth = max(0., -contact.dist*1e6)
        overlap[side] = max(overlap[side], depth)
        force[side] += wrench[0]
        points.append(dict(finger=side+1, part=m.geom(b).name, point_key_mm=(xyz*1000.).tolist(),
                           normal_N=float(wrench[0]), overlap_um=depth))
    np.testing.assert_allclose(force, reading[10:12], rtol=0., atol=1e-8)
    np.testing.assert_allclose(overlap, reading[38:40], rtol=0., atol=1e-8)
    return points


def records(folder, meta, trace, m, d, *, grip=True):
    with np.load(folder/"intervals.npz", allow_pickle=False) as pack:
        archive = {key: pack[key] for key in ("sample_ms", "commands", "states", "initial")}
    for step, names in events(trace, meta["mode"], grip=grip).items():
        pose = recover(m, d, archive, trace, step, meta["substeps"])
        row = index(meta, trace, step, names, pose)
        if grip and meta["mode"] == "undo":
            row.update(grip_overlap_um=float(trace[step, GRIP_COLUMNS].max()),
                       finger_key_N=trace[step, 10:12].tolist(),
                       contacts=finger_contacts(m, d, trace[step]))
        yield row


def body_pose(d, name):
    body = d.body(name)
    return dict(pos_m=body.xpos.tolist(), rotation=body.xmat.reshape(3, 3).tolist())


def validate(directory, folder, meta, trace):
    """Check pose, arm calibration and pixel content independently of Cycles."""
    from fastener.capture import cams, dual, parked
    from fastener.sensing import model
    name = run_name(meta)
    dataset = json.loads((directory/"frames.json").read_bytes())
    grip = grip_events(dataset, meta)
    width = dataset["width"]
    if (directory.name != name or dataset["archive"] != name
            or dataset["raw_sha256"] != meta["raw_sha256"]
            or width < 320 or width % 4 or dataset["samples"] <= 0):
        raise ValueError(f"Mismatched picture archive {directory}")
    m, d = model(meta["trial"])
    arm = mj.MjData(dual)
    arm.qpos[:8] = parked("L")
    for row, expected in zip(dataset["frames"], records(folder, meta, trace, m, d, grip=grip), strict=True):
        expected.update(screw=body_pose(d, "screw"), tool=body_pose(d, "L_key"))
        if (expected != {k: v for k, v in row.items() if k != "cameras"}
                or set(row["cameras"]) != set(CAMERAS)):
            raise ValueError(f"Wrong event or camera at {expected['step']}")
        arm.qpos[8:] = d.qpos[:8]
        mj.mj_forward(dual, arm)
        for key, camera in row["cameras"].items():
            filename = f'{row["step"]:07d}-{key}.png'
            if (camera["file"] != filename or not 0 <= camera["arm_error"] <= 1e-8
                    or not 0 <= camera["projection"] < .004 or camera["K_640"] != cams[key]["K"]):
                raise ValueError(f"Invalid camera record {filename}")
            cam = arm.camera(key)
            np.testing.assert_array_equal(camera["camera_pos_m"], cam.xpos)
            np.testing.assert_array_equal(camera["rotation"], cam.xmat.reshape(3, 3))
            with Image.open(directory/filename) as im:
                if (im.format != "PNG" or im.size != (width, width*3//4) or im.mode != "RGB"
                        or fingerprint(np.asarray(im)) != camera["rgb_sha256"]):
                    raise ValueError(f"Missing or corrupted onboard image {filename}")
    return dataset


def expose(folder, out, width, samples, threads, poses_only, *, grip=True):
    from fastener.capture import View, cams
    from fastener.sensing import model
    meta, trace = raw(folder)
    m, d = model(meta["trial"])
    name = run_name(meta)
    root = out/name
    root.mkdir(parents=True, exist_ok=False)
    view = None
    dataset = dict(archive=name, raw_sha256=meta["raw_sha256"], visual_profile=stamp(cell="04"),
                   event_schema=GRIP_EVENTS if grip else BASIC_EVENTS, width=width, samples=samples, frames=[])
    try:
        for row in records(folder, meta, trace, m, d, grip=grip):
            row.update(screw=body_pose(d, "screw"), tool=body_pose(d, "L_key"), cameras={})
            print(row["step"], row["seconds"], row["labels"], row["pose_sha256"], flush=True)
            if not poses_only:
                if view is None:
                    view = View(m, width, samples, threads)
                for camera in CAMERAS:
                    rgb, err = view.expose(d, camera)
                    filename = f'{row["step"]:07d}-{camera}.png'
                    Image.fromarray(rgb).save(root/filename)
                    cam = view.camera(camera)
                    row["cameras"][camera] = dict(
                        rgb_sha256=fingerprint(rgb), file=filename, arm_error=err,
                        projection=view.e.last["projection"], K_640=cams[camera]["K"],
                        camera_pos_m=cam.xpos.tolist(), rotation=cam.xmat.reshape(3, 3).tolist())
                    print(filename, flush=True)
            dataset["frames"].append(row)
    finally:
        if view is not None:
            view.close()
    (root/"frames.json").write_text(json.dumps(dataset, indent=2, allow_nan=False)+"\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--samples", type=int, default=16)
    p.add_argument("--threads", type=int, default=3)
    p.add_argument("--poses-only", action="store_true")
    p.add_argument("--basic-events", action="store_true", help="Use the original event list without undo grip peaks")
    args = p.parse_args()
    if profile() != "reference" or light_seed() is not None:
        p.error("Set MILLI_VISUAL_PROFILE=reference and leave MILLI_VISUAL_SEED unset")
    if args.width < 320 or args.width % 4 or min(args.samples, args.threads) < 1:
        p.error("Invalid capture settings")
    folder, out = args.archive.resolve(), args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out, prefix=".capture-") as tmp:
        with milli_sim.session():
            expose(folder, Path(tmp), args.width, args.samples, args.threads, args.poses_only,
                   grip=not args.basic_events)
        result, = Path(tmp).iterdir()
        if (out/result.name).exists():
            raise FileExistsError(result.name)
        result.rename(out/result.name)


if __name__ == "__main__":
    main()
