"""Extract a renderer-independent copy of the installed visual meshes and observed events.
Only an offline replay MjData is written. Units are mm, poses are copied from physical trials.
"""

from pathlib import Path
import argparse
import json
from hashlib import sha256
import numpy as np
import mujoco as mj
from PIL import Image
from .skin import visible, label, reopen, rig_mask
from .benchtest import dump
from .camera import render
from .recording import check_optics


def geometry(b, out):
    m = b.m
    rig = rig_mask(m, b.scene)
    assets = {}
    inventory = {}
    for g in range(m.ngeom):
        if not visible(m, g):
            continue
        mat = m.geom_matid[g]
        h = m.geom_dataid[g]
        material = m.mat(mat).name if mat >= 0 else ""
        rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
        part = dict(
            name=label(m, g),
            material=material,
            color=rgba,
            body=m.body(m.geom_bodyid[g]).name,
            size=m.geom_size[g] * 1000,
            type=int(m.geom_type[g]),
            robot=bool(rig[g]),
            group=int(m.geom_group[g]),
        )
        if h >= 0 and m.geom_type[g] == int(mj.mjtGeom.mjGEOM_MESH):
            k = str(h)
            part.update(shape=k, mesh=m.mesh(h).name)
            if "v" + k not in assets:
                v0 = m.mesh_vertadr[h]
                f0 = m.mesh_faceadr[h]
                assets["v" + k] = m.mesh_vert[v0 : v0 + m.mesh_vertnum[h]].astype(float) * 1000.0
                assets["f" + k] = m.mesh_face[f0 : f0 + m.mesh_facenum[h]].copy()
                if m.mesh_texcoordadr[h] >= 0 and hasattr(m, "mesh_facetexcoord"):
                    tc = m.mesh_facetexcoord[f0 : f0 + m.mesh_facenum[h]]
                    assets["uv" + k] = m.mesh_texcoord[m.mesh_texcoordadr[h] + tc]
        inventory[g] = part
    dump(out / "geometry.json", inventory)
    np.savez_compressed(out / "meshes.npz", **assets)
    return inventory


def frame_names(record):
    counter = {}
    frames = {}
    for event in record["events"]:
        label = event["event"].replace("/", "-")
        k = counter.get(label, 0)
        frames[label + "-" + str(k)] = event["tick"]
        counter[label] = k + 1
    frames["final"] = int(round(record["physics_s"] * record["identity"]["hz"]))
    return frames


def export(path, out, onboard=(), stride=4):
    if stride < 1 or stride > 50:
        raise ValueError("invalid control tick stride")
    b, ep = reopen(path)
    check_optics(path, ep)
    out.mkdir(parents=True, exist_ok=True)
    inventory = geometry(b, out)
    # A public controller records its own annotations, outside scoring.
    # Accept them only for the same state digest and keep the physical flip frames.
    for file in ("live.json", "controller.json"):
        note = path / file
        if not note.exists():
            continue
        metadata = json.loads(note.read_text())
        n = round(ep["physics_s"] * ep["identity"]["hz"])
        if metadata["state"] != ep["state_hash"] or metadata["controller"]["ticks"] != n:
            raise ValueError("annotation stream belongs to a different episode")
        tags = metadata["controller"]["events"]
        if any(not 0 <= tag["tick"] <= n for tag in tags):
            raise ValueError("invalid event time")
        ep["events"] = sorted([*ep["events"], *tags], key=lambda row: row["tick"])
        break
    frames = frame_names(ep)
    m, d = b.m, b.d
    with np.load(path / "episode.npz") as saved:
        states = saved["states"]
        u = saved["ctrls"]
        vel = saved["velocity"]
    if sha256(states.tobytes()).hexdigest() != ep["state_hash"]:
        raise RuntimeError("state digest mismatch")
    entries = []
    events = {}
    # S15's displayed zero depends on the full button history. For other
    # devices keep sampled poses plus every event and actual camera exposure.
    if ep["key"] == "S15":
        stride = 1
    captures = {c["tick"] for c in ep["captures"] if "K" in c["lens"]}
    ids = sorted(set(range(0, len(states), stride)) | set(frames.values()) | captures)
    if ids[0] < 0 or ids[-1] >= len(states):
        raise ValueError("event or exposure outside the episode")
    active = {}
    for key, tick in frames.items():
        if any(key.startswith(prefix) for prefix in onboard):
            active.setdefault(tick, []).append(key)
    visual = list(inventory)
    start = d.time
    for tick in ids:
        d.qpos[:] = states[tick]
        d.qvel[:] = vel[tick]
        d.ctrl[:] = u[tick]
        d.time = start + tick / b.hz
        mj.mj_forward(m, d)
        poses = np.concatenate([d.geom_xpos[visual] * 1000, d.geom_xmat[visual]], axis=1)
        entries.append(poses)
        # studio.edition builds material and display channels over every
        # retained pose, not just named events.
        events[tick] = dict(
            cameras=b.rig.poses(d), data=b.scene.read(m, d),
            tcp=[p.pose(d)[0] * 1000.0 for p in b.arms],
        )
        if tick in active:
            images = render(m, d, b.rig.keys)
            b.rig.validate(images, 640)
            for name in active[tick]:
                for camera, rgb in images.items():
                    Image.fromarray(rgb).save(out / f"{name}_{camera}.png")
    np.savez_compressed(out / "poses.npz", tick=ids, geom=visual, world=entries)
    dump(
        out / "frames.json",
        dict(
            key=ep["key"],
            physics=ep["identity"]["compiled"],
            robot=ep["identity"]["robot"],
            robot_sha256=ep["identity"]["robot_sha256"],
            layout=ep["identity"]["layout"],
            action=ep["action_hash"],
            state=ep["state_hash"],
            events=frames,
            stride=stride,
            hz=ep["identity"]["hz"],
            observations=events,
            **({"visual_profile": ep["visual_profile"]} if "visual_profile" in ep else {}),
        ),
    )
    print(out, len(inventory), len(ids), len(active), flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("path", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--onboard", type=str, default="")
    p.add_argument("--stride", type=int, default=4, help="Use 1 to export every controller frame")
    opt = p.parse_args()
    export(opt.path, opt.out, [name for name in opt.onboard.split(",") if name], opt.stride)
