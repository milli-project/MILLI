"""Off-score AA insertion rig. Move a free cell using a bounded compliant wrench.

The opposite bay is occupied. The handset remains free on its original desk.
No point on either battery or the spring is repositioned after initialization.
"""

import argparse
import csv
import json
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from dataclasses import asdict, dataclass, replace
from math import cos, radians, sin
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim

FORCE_FLOOR = 0.005  # N. Diagnostic only, does not imply electrical continuity.
HALF_MM = 25.2
SPRING_MM = 21.255
FINAL_MS = 200
RELAX_MS = 120


@dataclass(frozen=True)
class Plan:
    pitch_deg: float = 20.0
    stroke_mm: float = 2.5
    offset_mm: float = 0.0
    yaw_deg: float = 0.0
    release_ms: int = 750
    reversed: bool = False


CASES = {
    "guided": Plan(),
    "nominal_gap": Plan(stroke_mm=1.44),
    "marginal": Plan(stroke_mm=1.18),
    "short": Plan(stroke_mm=0.6),
    "toward_cell": Plan(offset_mm=0.6),
    "toward_wall": Plan(offset_mm=-0.6),
    "shallow": Plan(pitch_deg=10.0),
    "level": Plan(pitch_deg=0.0),
    "early": Plan(release_ms=550),
    "reversed": Plan(reversed=True),
}


def setting(name, seed):
    """Use common, signed positioning errors in all paired controls."""
    p = CASES[name]
    stroke, offset, pitch, yaw = np.random.default_rng([seed, 0xAA]).uniform(-1.0, 1.0, 4)
    return replace(
        p,
        stroke_mm=p.stroke_mm + 0.12 * stroke,
        offset_mm=p.offset_mm + 0.04 * offset,
        yaw_deg=0.06 * yaw,
        pitch_deg=p.pitch_deg + (0.6 * pitch if p.pitch_deg else 0.0),
    )


def ease(t, start, end):
    u = min(1.0, max(0.0, (t - start) / (end - start)))
    return u * u * (3.0 - 2.0 * u)


def target(t, plan):
    """Requested centre (mm) and positive axis in the bay's initial frame. t in ms."""
    pitch = radians(plan.pitch_deg) * (1.0 - ease(t, 420, 680))
    yaw = radians(plan.yaw_deg)
    axis = np.array([cos(pitch) * cos(yaw), cos(pitch) * sin(yaw), sin(pitch)])
    x = -17.0 - (SPRING_MM - 17.0 + plan.stroke_mm) * ease(t, 220, 405)
    z = 7.55 + 20.0 * (1.0 - ease(t, 0, 210))
    centre = np.array([x, -7.25 + plan.offset_mm, z]) + HALF_MM * axis
    return centre, -axis if plan.reversed else axis


def initial_pose(model, data, name, centre, rotation):
    j = model.joint(name + "/free")
    if j.type[0] != mj.mjtJoint.mjJNT_FREE:
        raise ValueError(f"{name} is no longer a free body")
    i = int(j.qposadr[0])
    data.qpos[i : i + 3] = centre
    mj.mju_mat2Quat(data.qpos[i + 3 : i + 7], rotation.ravel())


def setup(seed, plan, slot, step_us):
    from milli_living.domestic import assemble
    from milli_living.remote import SEATED_X, Remote

    from engine.catalog import part

    if step_us not in (500, 250, 125) or slot not in (-1, 1):
        raise ValueError("Invalid slot or integration step")
    scene = Remote(seed)
    root = part("everyday", "remote_aa1")
    root.find("worldbody").clear()
    root.find("option").set("timestep", str(step_us * 1e-6))
    assemble(scene, root)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    if m.nu or m.neq or (m.jnt_type == mj.mjtJoint.mjJNT_FREE).sum() != 3:
        raise ValueError("Unexpected actuator, equality or body topology")
    scene.bind(m, d, [])
    mj.mj_forward(m, d)
    frame = np.diag([slot, slot, 1.0])
    O = d.xpos[scene.pack].copy()
    R = d.xmat[scene.pack].reshape(3, 3) @ frame
    p, axis = target(0.0, plan)
    lateral = np.cross([0.0, 0.0, 1.0], axis)
    lateral /= np.linalg.norm(lateral)
    rotation = np.column_stack([axis, lateral, np.cross(axis, lateral)])
    initial_pose(m, d, "aa1", O + 0.001 * R @ p, R @ rotation)
    initial_pose(m, d, "aa2", O + 0.001 * R @ [-SEATED_X, 7.25, 7.38], R @ np.diag([-1.0, -1.0, 1.0]))
    # Only the adjacent cell is preloaded. Keep aa1 clear of the opening
    # under a gravity-balancing force as the keys and neighboring cell settle.
    active = int(slot > 0)
    d.qpos[scene.springs[1 - active]] = 0.00154
    b = scene.cells[0]
    d.xfrc_applied[b, :3] = -m.body_mass[b] * m.opt.gravity
    mj.mj_step(m, d, 100000 // step_us)
    mj.mj_forward(m, d)
    start = scene.measure(m, d, 0.0)
    travel = start["compression_mm"][active]
    if (
        start["seated_cells"][1 - active] != 2
        or abs(travel) > 0.01
        or not start["on_desk"]
        or any(b in m.geom_bodyid[c.geom] for c in d.contact)
    ):
        raise RuntimeError(f"Invalid insertion start, seed {seed}")
    return scene, m, d, d.xpos[scene.pack].copy(), d.xmat[scene.pack].reshape(3, 3) @ frame


def apply_load(m, d, b, origin, frame, t_ms, plan):
    """Finite translational and angular stiffness. The rig never actuates the handset."""
    wrench = d.xfrc_applied[b]
    wrench[:] = 0.0
    if t_ms >= plan.release_ms:
        return
    centre, axis = target(t_ms, plan)
    goal = origin + frame @ (0.001 * centre + m.body_ipos[b, 0] * axis)
    current = d.xmat[b].reshape(3, 3)[:, 0]
    velocity = np.empty(6)
    mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, b, velocity, 0)
    force = 1300 * (goal - d.xipos[b]) - 10 * velocity[3:] - m.body_mass[b] * m.opt.gravity
    torque = 0.18 * np.cross(current, frame @ axis) - 0.0018 * velocity[:3]
    scale = 1.0 - ease(t_ms, plan.release_ms - 45, plan.release_ms)
    wrench[:3] = scale * force / max(1.0, np.linalg.norm(force) / 1.25)
    wrench[3:] = scale * torque / max(1.0, np.linalg.norm(torque) / 0.018)


def force_channels(scene, slot):
    pairs = [
        ("aa1/minus", f"contact{slot}"),
        ("aa1/plus", f"pad{slot}"),
        ("aa2/minus", f"contact{-slot}"),
        ("aa2/plus", f"pad{-slot}"),
        ("aa1/plus", f"contact{slot}"),
        ("aa1/minus", f"pad{slot}"),
    ]
    return {tuple(sorted((scene.ids[x], scene.ids[y]))): i for i, (x, y) in enumerate(pairs)}


def rim_height(m, scene, slot, pos, rotation):
    """Lowest point on the forward end face, relative to the top of the pad in mm.

    This vertical coordinate alone cannot establish a contact in three dimensions.
    """
    tip = scene.ids["aa1/plus"]
    pad = scene.ids[f"pad{slot}"]
    nz = rotation[2, 0]
    centre = (m.geom_pos[tip, 0] + m.geom_size[tip, 1]) * nz
    delta = m.geom_size[tip, 0] * np.sqrt(max(0.0, 1.0 - nz * nz))
    top = m.geom_pos[pad, 2] + m.geom_size[pad, 2]
    return float(pos[2] + 1000.0 * (centre - delta - top))


def failures(first, both, seated, stable, count):
    """Separate polarity, contact order, sustained pressure, seat and motion."""
    checks = {
        "reversed_pair": first[4] is not None and first[5] is not None,
        "spring_first": first[0] is None or first[1] is None or first[0] >= first[1],
        "pressure": both != count,
        "seat": seated != count,
        "rest": stable != count,
    }
    return [key for key, failed in checks.items() if failed]


TRACE_COLUMNS = (
    "seed",
    "case",
    "slot",
    "step_us",
    "time_ms",
    "x_mm",
    "y_mm",
    "z_mm",
    "compression_mm",
    "applied_N",
    "minus_spring_N",
    "plus_pad_N",
    "neighbor_minus_spring_N",
    "neighbor_plus_pad_N",
    "plus_spring_N",
    "minus_pad_N",
)


def probe(seed, name, step_us=500, slot=None, trace=None, command_us=None):
    """Evaluate one mechanical path. The scene's outcome bit is recorded separately."""
    from milli_living.parts import relative

    if slot is None:
        slot = 1 if seed % 2 == 0 else -1
    if command_us is None:
        command_us = step_us
    if command_us not in (500, 250, 125) or command_us < step_us:
        raise ValueError("Command interval must be a multiple of the integration step")
    plan = setting(name, seed)
    scene, m, d, origin, frame = setup(seed, plan, slot, step_us)
    b = scene.cells[0]
    active = int(slot > 0)
    channels = force_channels(scene, slot)
    dt_ms = step_us / 1000.0
    final_start = plan.release_ms + RELAX_MS
    duration = final_start + FINAL_MS
    first = [None] * 6
    peak = np.zeros(6)
    minimum = np.full(6, np.inf)
    peak_applied = peak_moment = peak_travel = depth = shift = 0.0
    both_steps = seated_steps = stable_steps = 0
    wrench = np.empty(6)
    contacts = set()
    first_side_ms = None
    names = [m.geom(i).name for i in range(m.ngeom)]
    slots = [2, 1] if slot == 1 else [1, 2]
    for i in range(duration * 1000 // step_us):
        t = i * dt_ms
        mj.mj_step1(m, d)
        if i % (command_us // step_us) == 0:
            apply_load(m, d, b, origin, frame, t, plan)
        applied = np.linalg.norm(d.xfrc_applied[b, :3])
        compression = d.qpos[scene.springs[active]] * 1000.0
        peak_applied = max(peak_applied, applied)
        peak_moment = max(peak_moment, np.linalg.norm(d.xfrc_applied[b, 3:]))
        peak_travel = max(peak_travel, compression)
        shift = max(shift, 1000.0 * np.linalg.norm((d.xpos[scene.pack] - origin)[:2]))
        # Before integration, contacts, kinematics and joint positions refer
        # to this tick. Contact forces are computed in step2 for that manifold.
        if t >= final_start:
            if np.any(d.xfrc_applied):
                raise RuntimeError("Residual external load")
            report = scene.measure(m, d, m.opt.timestep)
            seated_steps += report["seated_cells"] == slots
            stable_steps += report["on_desk"] and all(
                np.linalg.norm(d.cvel[k, 3:]) < 0.004 and np.linalg.norm(d.cvel[k, :3]) < 0.2
                for k in scene.members
            )
        if trace is not None:
            pos, _ = relative(d, "pack", "aa1")
        mj.mj_step2(m, d)
        loads = np.zeros(6)
        # Restrict Python-level work to contacts involving either cell.
        pairs = m.geom_bodyid[d.contact.geom]
        for j in np.flatnonzero(((pairs == b) | (pairs == scene.cells[1])).any(axis=1)):
            c = d.contact[j]
            if c.efc_address < 0:
                continue
            x, y = c.geom
            if m.geom_bodyid[y] == b:
                x, y = y, x
            channel = channels.get((min(x, y), max(x, y)))
            if channel is None and m.geom_bodyid[x] != b:
                continue
            mj.mj_contactForce(m, d, j, wrench)
            if m.geom_bodyid[x] == b:
                depth = max(depth, -1000.0 * c.dist)
                if channel is None and wrench[0] > FORCE_FLOOR:
                    contacts.add(names[y])
                    if first_side_ms is None and names[y] != "pack/base":
                        first_side_ms = t
            if channel is not None:
                loads[channel] += wrench[0]
        if trace is not None:
            trace((seed, name, slot, step_us, t, *pos, compression, applied, *loads))
        peak = np.maximum(peak, loads)
        for j, f in enumerate(loads):
            if first[j] is None and f > FORCE_FLOOR:
                first[j] = t
        if t >= final_start:
            minimum = np.minimum(minimum, loads)
            both_steps += int(np.min(loads[:4]) > FORCE_FLOOR)

    mj.mj_forward(m, d)
    report = scene.measure(m, d, 0.0)
    pos, rot = relative(d, "pack", "aa1")
    if (
        d.warning.number.any()
        or not np.isfinite(d.qpos).all()
        or not np.isfinite(d.qvel).all()
        or not np.isfinite(peak).all()
        or not np.isfinite(minimum).all()
        or report["lifted"]
    ):
        raise RuntimeError(f"Invalid rig state at {seed}/{name}")
    count = FINAL_MS * 1000 // step_us
    rejected = failures(first, both_steps, seated_steps, stable_steps, count)
    return {
        "seed": seed,
        "slot": slot,
        "case": name,
        "plan": asdict(plan),
        "step_us": step_us,
        "command_us": command_us,
        "first_ms": first,
        "peak_N": peak.tolist(),
        "final_min_N": minimum.tolist(),
        "loaded_ms": both_steps * dt_ms,
        "seated_ms": seated_steps * dt_ms,
        "stable_ms": stable_steps * dt_ms,
        "accepted": not rejected,
        "failed": rejected,
        "peak_applied_N": float(peak_applied),
        "peak_moment_Nm": float(peak_moment),
        "pack_shift_mm": float(shift),
        "peak_depth_mm": float(depth),
        "peak_travel_mm": float(peak_travel),
        "travel_mm": report["compression_mm"][active],
        "center_mm": pos.tolist(),
        "polarity": float(slot * rot[0, 0]),
        "rim_mm": None if plan.reversed else rim_height(m, scene, slot, pos, rot),
        "first_side_ms": first_side_ms,
        "contacted": sorted(contacts),
        "raw_completed": report["success"],
        "lifted": report["lifted"],
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--cases", nargs="+", choices=CASES, default=list(CASES))
    p.add_argument("--seeds", nargs="+", type=int, default=[4, 13, 0, 1, 2, 3, 8, 9])
    p.add_argument("--steps", nargs="+", type=int, choices=(500, 250, 125), default=[500])
    p.add_argument(
        "--command-us",
        type=int,
        choices=(500, 250, 125),
        help="Hold the commanded wrench between updates. Default updates every step.",
    )
    p.add_argument("--trace", type=Path, help="Optional CSV with every integration interval")
    group = p.add_mutually_exclusive_group()
    group.add_argument(
        "--slot", type=int, choices=(-1, 1), help="Default alternates slots by seed parity"
    )
    group.add_argument("--mirror", action="store_true", help="Use the other bay for each seed")
    args = p.parse_args()
    if any(len(set(v)) != len(v) for v in (args.cases, args.seeds, args.steps)):
        p.error("Duplicate case, seed or integration step")
    if min(args.seeds) < 0:
        p.error("Seeds must be nonnegative")
    if args.command_us and max(args.steps) > args.command_us:
        p.error("Command interval cannot be shorter than the integration step")
    if args.trace and args.trace.resolve() == args.out.resolve():
        p.error("Use different paths for the trace and the summary")
    with ExitStack() as stack:
        trace = None
        if args.trace:
            args.trace.parent.mkdir(parents=True, exist_ok=True)
            trace = csv.writer(
                stack.enter_context(args.trace.open("x", newline="", encoding="utf-8"))
            ).writerow
            trace(TRACE_COLUMNS)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        out = stack.enter_context(args.out.open("x", encoding="utf-8"))
        stack.enter_context(milli_sim.session())
        for step in args.steps:
            for seed in args.seeds:
                for name in args.cases:
                    slot = (-1 if seed % 2 == 0 else 1) if args.mirror else args.slot
                    row = probe(seed, name, step, slot, trace, args.command_us)
                    print(json.dumps(row, allow_nan=False, separators=(",", ":")), file=out, flush=True)
                    print(
                        step,
                        seed,
                        name,
                        row["accepted"],
                        row["loaded_ms"],
                        row["stable_ms"],
                        flush=True,
                    )


if __name__ == "__main__":
    main()
