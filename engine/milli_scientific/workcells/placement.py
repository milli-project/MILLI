"""Relative table placement in the instrument frame used by Scientific sensors.

The entire robot rig, including the head, is transformed by the inverse SE(2).
Apertures, auxiliary instruments, loads, free joints and score coordinates thus
stay in one metrology frame. No change to joint encoders or camera intrinsics.
"""

from functools import lru_cache
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from engine.milli_robots import resolve, rig, motion
from .registry import ROBOTS


@lru_cache(1)
def installations():
    return json.loads(Path(__file__).with_name("installations.json").read_text())


def check_pair(key, robot, paired):
    needs_pair = ROBOTS[key] == "dual_piper" and not resolve(robot).dual
    if type(paired) is not bool or needs_pair != paired:
        raise ValueError(
            "two independent single-arm units require paired=True on a two-hand task"
        )
    if key + "/" + robot not in installations():
        raise ValueError(f"no installation for {key}/{robot}")


def apply_mount(root, transform):
    """Transform all base links, including a separate camera mast, as one rig."""
    # The L5 overview camera has a separate table stand. Shift the whole
    # mount and lens as a unit on cells with a wide elbow sweep.
    if "mast_shift_mm" in transform:
        delta = np.asarray(transform["mast_shift_mm"]) * 0.001
        for item in root.findall(".//body/geom") + root.findall(".//body/camera"):
            if item.get("name", "").startswith("head_") or item.get("name") == "head":
                p = np.fromstring(item.get("pos", "0 0 0"), sep=" ")
                item.set("pos", rig.fmt(p + delta))
    angle = transform["yaw_rad"]
    offset = np.asarray(transform["translation_mm"]) * 0.001
    if angle == 0.0 and not offset.any():
        return
    rot = rig.yaw(angle)
    for body in root.findall("worldbody/body"):
        p = np.fromstring(body.get("pos", "0 0 0"), sep=" ")
        body.set("pos", rig.fmt(rot @ p + offset))
        if angle:
            q = np.fromstring(body.get("quat", "1 0 0 0"), sep=" ")
            body.set(
                "quat", rig.quat(rot @ Rotation.from_quat(np.roll(q, -1)).as_matrix())
            )


def _pair_mounts(key, robot, spec):
    from .paired import placement

    return placement(key, robot, **spec["mount"])


@lru_cache(24)
def bare(key, robot, paired):
    if paired:
        from .paired import compile_pair

        return compile_pair(
            robot, None, _pair_mounts(key, robot, installations()[key + "/" + robot])[0]
        )
    return rig.compile_model(robot)


def _target(arm, q):
    p, rot = arm.at(q)
    return p * 1000.0, rot


def _sample(key, robot, paired, seed, spec, attempt, envelope=1.0):
    """Draw once per attempt. Reject unreachable samples without changing task seed."""
    m, chains, optical = bare(key if paired else "", robot, paired)
    arms = tuple(motion.Arm(m, c) for c in chains)
    probes = []
    for entry in spec["reach"]:
        arm = arms[entry["arm"]]
        for q in entry["configs"]:
            probes.append((arm, q, *_target(arm, q)))
    center = np.mean([p for _, _, p, _ in probes], axis=0)
    rng = np.random.default_rng([0x534349, int(key[1:]), seed, attempt])
    scale = (1.0, 0.7, 0.45, 0.24, 0.12)[min(attempt // 4, 4)]
    dx, dy, deg = (
        rng.uniform([-42.0, -110.0, -13.0], [42.0, 110.0, 13.0]) * scale * envelope
    )
    shift = np.array([dx, dy, 0.0])
    rotation = rig.yaw(np.radians(deg))
    if attempt >= 24:
        # For a single working hand on a joint stop, rotate the work about
        # its shoulder, retaining reach at the boundary of its radial travel.
        rotation = rig.yaw(np.radians(deg * 4))
        deg *= 4
        center = probes[0][0].base * 1000
        shift = np.zeros(3)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    cam = optical.cameras["head"]
    eye = cam.camera_id
    fx, fy, cx, cy = cam.K640
    pixels = []
    errors = []
    for arm, q, p, rot in probes:
        goal = (center + shift + rotation @ (p - center)) * 0.001
        R = rotation @ rot
        try:
            solution = arm.solve(goal, R, np.asarray(q), tolerance=2e-5)
        except motion.ReachError:
            return None
        errors.append(float(np.linalg.norm(arm.at(solution)[0] - goal) * 1000))
        camera = d.cam_xpos[eye]
        if robot == "l5" and not paired and key in {"S05", "S07", "S18"}:
            camera = camera + [-0.085, 0.045, 0.0]
        v = (goal - camera) @ d.cam_xmat[eye].reshape(3, 3)
        if v[2] >= 0:
            return None
        pixels.append([cx - fx * v[0] / v[2], cy + fy * v[1] / v[2]])
    points = np.array(pixels)
    in_image = np.all((points >= [8, 8]) & (points < [632, 472]), axis=1)
    base = np.asarray(spec["mount"].get("offset_mm", [0.0, 0.0, 0.0]))
    inverse = center + base - rotation.T @ (center + shift)
    if attempt >= 24:
        # Express the equivalent transform about the same operating centre
        # as a free proposal so downstream consumers can compare offsets.
        center = np.mean([p for _, _, p, _ in probes], axis=0)
        shift = rotation @ (center + base - inverse) - center
    return dict(
        translation_mm=inverse.tolist(),
        yaw_rad=float(-np.radians(deg)),
        xy_mm=shift[:2].tolist(),
        yaw_deg=float(deg),
        attempt=attempt,
        reach_error_mm=max(errors),
        head_probes=int(in_image.sum()),
        probes=len(probes),
        pivot_mm=(center + base).tolist(),
    )


def _fixed(spec):
    off = spec["mount"].get("offset_mm", [0.0, 0.0, 0.0])
    return dict(
        translation_mm=off, yaw_rad=0.0, xy_mm=[0.0, 0.0], yaw_deg=0.0, attempt=0
    )


def _attach(scene, robot, paired, spec, transform, random):
    scene.robot = robot
    if robot == "l5" and not paired and scene.key in {"S05", "S07", "S18"}:
        transform["mast_shift_mm"] = [-85.0, 45.0, 0.0]
    if paired:
        rows, standby = _pair_mounts(scene.key, robot, spec)
        rows = rows.copy()
        yaw = transform["yaw_rad"]
        rows[:, :2] = (
            rows[:, :2] @ rig.yaw(yaw)[:2, :2].T + transform["translation_mm"][:2]
        )
        rows[:, 2] += yaw
        scene.pair_installation = (rows, standby)
    else:
        original = scene.assemble

        def assemble(root):
            apply_mount(root, transform)
            original(root)
            world = root.find("worldbody")
            # Clear the register and rubber mat around the wider bases.
            # The fixture and the shelf supports keep their original poses.
            if (robot == "ac" and scene.key in {"S06", "S19"}) or (
                robot == "dual_piper"
                and scene.key in {"S02", "S04", "S06", "S18", "S28"}
            ):
                world.find("geom[@name='fixture/register']").set(
                    "pos", ".69 -.36 .0118"
                )
            if (scene.key, robot) == ("S18", "dual_piper"):
                mat = world.find("geom[@name='rubber/mat']")
                mat.set("pos", ".4385 0 .004")
                mat.set("size", ".1555 .22 .004")
            if (scene.key, robot) == ("S19", "dual_piper"):
                pos = [478.0, 197.0, 69.0]
                world.find("body[@name='galvanometer']").set(
                    "pos", rig.fmt(np.array(pos) * 0.001)
                )
                scene.layout["public"]["dial"] = pos

        scene.assemble = assemble
    if robot == "tianji":
        # The mast cut-out is part of the mounting hardware. Its four slabs
        # must follow the column, not the instrument's optical axis.
        def align_support(root):
            for plane in root.findall("worldbody/geom"):
                name = plane.get("name", "")
                if name == "desk" or name.startswith("desk/panel"):
                    angle = transform["yaw_rad"]
                    xyz = np.fromstring(plane.get("pos"), sep=" ")
                    offset = np.asarray(transform["translation_mm"]) * 0.001
                    plane.set("pos", rig.fmt(rig.yaw(angle) @ xyz + offset))
                    plane.set("quat", rig.quat(rig.yaw(angle)))

        scene.align_support = align_support
    main = spec["main"]
    reverse = main and ROBOTS[scene.key] != "dual_piper"
    if reverse or random:
        original_bind = scene.bind

        def bind(m, d, arms):
            original_bind(m, d, arms[::-1] if reverse else arms)
            # Both standby paths have run mj_forward. Reject the installation
            # before settling can launch a link clear of a deep intersection.
            if random and d.ncon and np.any(scene.hands[d.contact.geom]):
                raise motion.ReachError("Arm intersects the sampled installation at standby")

        scene.bind = bind
    # Leave the original default mount's identity byte compatible.
    if paired or random or robot != ROBOTS[scene.key]:
        scene.layout["installation"] = dict(
            robot=robot,
            paired=paired,
            main=main,
            spatial=random,
            transform=transform,
            frame="instrument",
            revision=1,
        )
        if paired:
            scene.layout["installation"]["mounts_mm_rad"] = rows.tolist()


def build(
    key,
    seed,
    variant,
    *,
    full=True,
    debug=False,
    robot=None,
    spatial=None,
    paired=False,
):
    from .benchtest import setup
    from .core import Trial

    robot = ROBOTS[key] if robot is None else robot
    check_pair(key, robot, paired)
    if spatial is None:
        spatial = seed != 0
    if type(spatial) is not bool and spatial != "fine":
        raise TypeError("spatial must be a boolean, fine, or None")
    spec = installations()[key + "/" + robot]

    def candidates():
        if not spatial:
            yield _fixed(spec)
            return
        ranked = []
        for attempt in range(32):
            sample = _sample(
                key,
                robot,
                paired,
                seed,
                spec,
                attempt,
                0.10 if spatial == "fine" else 1.0,
            )
            if sample is None:
                continue
            if sample["head_probes"] == sample["probes"]:
                yield sample
            else:
                ranked.append(sample)
        yield from sorted(ranked, key=lambda x: -x["head_probes"])

    for transform in candidates():
        module, scene = setup(key, seed, variant)
        _attach(scene, robot, paired, spec, transform, spatial)
        try:
            trial = Trial(scene, full=full, debug=debug)
        except motion.ReachError:
            if not spatial:
                raise
            continue
        if spatial:
            from engine.milli_living.mesh_audit import audit_meshes
            from .skin import skin
            from .sweep_check import clear

            if not clear(trial):
                continue
            if trial.audit.violation:
                continue
            if any(scene.hands[a] or scene.hands[b] for a, b in trial.d.contact.geom):
                continue
            if paired:
                # Paired bases choose a new standby IK after mounting. Check
                # settling under the actual drives on a disposable state.
                from copy import copy

                standby = copy(trial.d)

                def touches_robot():
                    return any(
                        scene.hands[a] or scene.hands[b]
                        for a, b in standby.contact.geom
                    )

                for _ in range(trial.steps):
                    mj.mj_step(trial.m, standby)
                    if touches_robot():
                        break
                if touches_robot():
                    continue
            if not audit_meshes(trial.m, scene, trial.arms, trial.states, 50, 0.1)[
                "valid"
            ]:
                continue
            if not audit_meshes(
                trial.m, skin(trial.m, scene), trial.arms, trial.states, 50, 0.1
            )["valid"]:
                continue
        trial.setup_options = dict(robot=robot, spatial=spatial, paired=paired)
        return module, trial
    raise RuntimeError(
        f"{key}/{robot}: no collision-free reachable installation for seed {seed}"
    )
