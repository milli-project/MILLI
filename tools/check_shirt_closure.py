"""Replay unmodified shirt examples and compare two visual assets on the same poses.

The open-loop example knows the true initial state. No inspection frame or
auxiliary force guides its motion. The geometry probe runs after the session.
"""

import argparse
import json
import os
import subprocess
from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

import milli_sim
from tools.check_workpiece_views import measure, rays
from tools.realism_state import reset_identity

KEY = "life/shirt-button"
PROFILES = ("reference-r1", "reference")
RESETS = [*range(16), 41]
MOTIONS = [1, 3, 4, 5, 8, 10, 12, 14, 15, 41]


def loaded_contacts(env):
    """Loaded disc points in material coordinates, plus thread overlap in mm."""
    from milli_living.shirt import RIB

    m, d = env.m, env.d
    result = {"lip-1": [], "lip1": []}
    shank = m.geom("button/thread").id
    fastener = {shank, env.scene.disc}
    penetration = 0.0
    force = np.empty(6)
    for i, contact in enumerate(d.contact):
        if contact.efc_address < 0:
            continue
        a, b = contact.geom
        if a not in fastener and b not in fastener:
            continue
        other = m.geom_bodyid[b if a in fastener else a]
        if other not in env.scene.lips:
            continue
        mj.mj_contactForce(m, d, i, force)
        if force[0] <= 1e-6:
            continue
        if shank in (a, b):
            penetration = max(penetration, -1000.0 * contact.dist)
            continue
        name = m.body(other).name
        xyz = 1000 * ((contact.pos - d.xpos[other]) @ d.xmat[other].reshape(3, 3))
        xyz[0] += RIB if name == "lip1" else -RIB
        result[name].append([*xyz, force[0]])
    return result, penetration


def snapshot(env):
    """Only moving link poses and the actual lip collision boxes leave MuJoCo."""
    poses = {}
    for name in ("button", "facing", "lip-1", "lip1"):
        body = env.d.body(name)
        poses[name] = [body.xpos.tolist(), body.xquat.tolist()]
    lips = {}
    for name in ("lip-1", "lip1"):
        g = env.m.geom(name + "/cloth")
        box = env.d.geom(g.id)
        lips[name] = [box.xpos.tolist(), box.xmat.reshape(3, 3).tolist(), g.size.tolist()]
    return {"poses": poses, "lips": lips}


def proof_frame(env, folder, name, *, mounted=False):
    """Save an unmodified observation or a separate inspection close-up."""
    from milli_living.render import Renderer
    from milli_living.replay import review_pose
    from PIL import Image

    if mounted:
        camera = env.rig.cameras["head"].sample(env.d)
    else:
        face = env.d.body("facing")
        frame = face.xmat.reshape(3, 3)
        center = face.xpos + frame @ [0.0, 0.0, 0.001]
        camera = review_pose(center + frame @ [0.008, -0.042, 0.053], center, 72.0)
        camera["fstop"] = 69.0
    width = 640 if mounted else 480
    with closing(Renderer(env.m, env.task.arm, env.scene, width, 8, 2, film=not mounted)) as renderer:
        rgb = renderer.frame(env.d, camera)
    Image.fromarray(rgb).save(folder / f"shirt-{name}.png")


def reset(env, seed, proof=None):
    env.reset(seed=seed)
    m, d = env.m, env.d
    identity = reset_identity(m, d)
    camera = env.rig.cameras["head"].sample(d)
    widths = (320, 640)
    mechanical = {}
    for width in widths:
        view = measure(m, d, "button", camera, width, 0.006)
        mechanical[width] = {k: view[k] for k in ("silhouette_px", "visible_px", "blockers")}
    # The complete conservative box of candidate pixels, including holes
    # that have no counterpart in MuJoCo's solid button cylinder.
    ids = np.flatnonzero(m.geom_bodyid == m.body("button").id)
    frame = snapshot(env)
    frame["rays"] = {
        width: [
            [start.tolist(), direction.tolist()]
            for _, _, start, direction, _, _ in rays(m, d, ids, camera, width, 0.006)
        ]
        for width in widths
    }
    if proof and seed == 4:
        proof_frame(env, proof, "ac-head", mounted=True)
    if reset_identity(m, d) != identity:
        raise RuntimeError("Ray queries changed the physical reset")
    return {
        "arm": env.task.arm,
        "seed": seed,
        "draped": env.scene.draped,
        "physical_reset_sha256": identity,
        "head": mechanical,
        "frames": [frame],
    }


def motion(env, seed, fault, proof=None):
    from milli_living.reference import example

    from engine.milli_robots.motion import ReachError

    env.prepare(seed)
    row = {"arm": env.task.arm, "seed": seed, "fault": fault, "draped": env.scene.draped}
    try:
        plan = example(env, fault)
    except ReachError as error:
        return dict(row, unreachable=str(error), frames=[])
    env.reset(seed=seed)
    row["physical_reset_sha256"] = reset_identity(env.m, env.d)
    if proof and seed == 41 and not fault:
        proof_frame(env, proof, "start")
    frames = [snapshot(env)]
    thread_depths = [loaded_contacts(env)[1]]
    disc_lip = 0
    held = 0
    retained = []
    peak_angle = 0.0
    for cmd in plan.commands:
        _, _, done, cut, _ = env.step(cmd)
        state = env._metrics
        frames.append(snapshot(env))
        frames[-1]["loads"], penetration = loaded_contacts(env)
        thread_depths.append(penetration)
        scene = env.scene
        disc_lip += any(
            (i == scene.disc and env.m.geom_bodyid[j] in scene.lips)
            or (j == scene.disc and env.m.geom_bodyid[i] in scene.lips)
            for i, j in env.d.contact.geom
        )
        peak_angle = max(peak_angle, *state["fold_deg"])
        held += not state["released"]
        if state["released"] and state["retained"]:
            retained.append(env.ticks)
        if done or cut:
            break
    verdict = env.report()
    if proof and seed == 41:
        if not fault:
            proof_frame(env, proof, "piper-head", mounted=True)
        proof_frame(env, proof, fault or "example")
    if env.d.warning.number.any() or not np.isfinite(env.d.qpos).all():
        raise RuntimeError(f"Invalid trajectory at seed {seed}")
    contacts = [p for f in frames[1:] for side in f["loads"].values() for p in side]
    if contacts:
        _, y, _, force = np.asarray(contacts).T
        # Use the original working interval for both profiles. This includes
        # samples near the bar tacks even if a new asset widens the interval.
        end = np.abs(y) > 5.875
        row.update(
            loaded_points=len(force),
            end_points=int(end.sum()),
            max_abs_y_mm=float(np.abs(y).max()),
            end_load_fraction=float(force[end].sum() / force.sum()),
            peak_point_force_N=float(force.max()),
        )
    for key in (
        "success",
        "damaged",
        "entered",
        "through",
        "released",
        "retained",
        "stable_s",
        "penetration_mm",
        "peak_spread_mm",
        "spread_mm",
        "disc_low_mm",
        "fold_deg",
        "offset_mm",
    ):
        row[key] = verdict[key]
    return dict(
        row,
        geometry_valid=verdict["geometry"]["valid"],
        steps=env.ticks,
        disc_lip_steps=disc_lip,
        hand_steps=held,
        peak_fold_deg=peak_angle,
        loaded_shank_depth_mm=thread_depths,
        released_retained_steps=retained,
        frames=frames,
    )


def compare_thread(row, metrics):
    """Separate visible thread clipping from the solver's soft contacts."""
    depths = np.asarray(metrics.pop("thread_depth_mm"))
    if "steps" not in row:
        return
    physical = np.asarray(row["loaded_shank_depth_mm"])
    if depths.shape != physical.shape:
        raise ValueError("Thread meshes and physical contacts must use the same frames")
    overlap = depths > 1e-6
    metrics["peak_thread_in_lip_mm"] = float(depths.max())
    metrics["end_thread_in_lip_mm"] = float(depths[-1])
    metrics["thread_overlap_frames"] = int(overlap.sum())
    metrics["thread_overlap_with_shank_contact"] = int((overlap & (physical > 0)).sum())
    metrics["thread_without_shank_contact_mm"] = float(depths[physical <= 0].max(initial=0))
    if "mesh_scan" in metrics:
        scan = metrics["mesh_scan"]
        if scan["thread_checks"] != metrics["thread_overlap_frames"]:
            raise ValueError("Did not inspect every contact between thread vertices and a lip box")
        scan["thread_contacts"] = [
            {
                "step": i,
                "vertex_in_lip_mm": float(depths[i]),
                "loaded_shank_depth_mm": float(physical[i]),
            }
            for i in scan.pop("thread_hit_steps")
        ]
    # Only the analyst groups frames by retention. The graphics process has
    # no access to the success predicate or the measured thread penetration.
    steps = row["released_retained_steps"]
    if steps:
        metrics["retained_thread_in_lip_mm"] = float(depths[steps].max())


def inspect(rows, profiles=PROFILES, *, scan_reference=False):
    """Measure actual Cycles inputs, including converted curve vertices."""
    worker = Path(__file__).resolve().with_name("check_shirt_mesh.py")
    with TemporaryDirectory() as folder:
        snapshots = Path(folder) / "poses.json"
        snapshots.write_text(json.dumps([row.pop("frames") for row in rows], allow_nan=False))
        for profile in profiles:
            target = Path(folder) / f"{profile}.json"
            command = [str(milli_sim.RGB_PYTHON), str(worker), str(snapshots), str(target)]
            if scan_reference and profile == "reference":
                command.append("--scan")
            subprocess.run(
                command,
                check=True,
                env=dict(
                    os.environ,
                    OMP_NUM_THREADS="1",
                    OPENBLAS_NUM_THREADS="1",
                    PYTHONNOUSERSITE="1",
                    MILLI_VISUAL_PROFILE=profile,
                ),
            )
            for row, metrics in zip(rows, json.loads(target.read_text()), strict=True):
                if not metrics:
                    continue
                compare_thread(row, metrics)
                row[profile] = metrics
    for row in rows:
        if "released_retained_steps" in row:
            row["released_retained_steps"] = len(row["released_retained_steps"])
            row["peak_loaded_shank_depth_mm"] = max(row.pop("loaded_shank_depth_mm"))


def collect(seeds, motions, proof=None, *, scan_reference=False):
    rows = []
    with milli_sim.session():
        from milli_living import task

        with closing(task(KEY, "ac").open("proprio", hz=20, horizon=1)) as env:
            for seed in seeds:
                rows.append(reset(env, seed, proof))
        with closing(task(KEY, "piper").open("proprio", hz=50)) as env:
            for seed in motions:
                for fault in ("", "press"):
                    rows.append(motion(env, seed, fault, proof))
                    print("Piper", seed, fault or "example", rows[-1].get("success"), flush=True)
    inspect(rows, scan_reference=scan_reference)
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seeds", nargs="+", type=int, default=RESETS)
    p.add_argument("--motions", nargs="*", type=int, default=MOTIONS)
    p.add_argument(
        "--proof", type=Path, help="New folder for AC 4 and Piper 41 onboard and inspection PNGs"
    )
    p.add_argument(
        "--scan-reference",
        action="store_true",
        help="Also test reference triangle overlaps at every command endpoint (slow)",
    )
    args = p.parse_args()
    if not milli_sim.RGB_PYTHON.is_file():
        p.error("Install MILLI RGB support for the Blender geometry check")
    if args.out.exists():
        p.error("Choose a new output file")
    if args.proof:
        os.environ["MILLI_VISUAL_PROFILE"] = "reference"
        args.proof = args.proof.resolve()
        args.proof.mkdir(exist_ok=False, parents=True)
    rows = collect(args.seeds, args.motions, args.proof, scan_reference=args.scan_reference)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x", encoding="utf-8") as stream:
        for row in rows:
            print(json.dumps(row, allow_nan=False), file=stream)


if __name__ == "__main__":
    main()
