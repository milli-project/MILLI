"""S07–S10 remote handwheels. Separate solid inertia, reflected inertia and friction."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.expanded import (
    centering,
    kohler,
    reticle,
    turret,
)
from engine.milli_scientific.workcells.expanded.platform import materials
from engine.milli_scientific.workcells.grading import load
from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.verification import verify_pack
from tools.check_scientific_campaign import require
from tools.probe_scientific_supports import axes
from tools.scientific_inertial_replay import inertia_l1, integrate, matching_setup

CELLS = {"S07": turret, "S08": reticle, "S09": centering, "S10": kohler}


def bench(cell):
    """Retain every actual handwheel, with drag and bearings, uncoupled from the stage."""
    root = ET.Element("mujoco")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", timestep=".0005", integrator="implicitfast", cone="elliptic")
    materials(root)
    world = ET.SubElement(root, "worldbody")
    module = CELLS[cell]
    module.Instrument().build(world, root)
    for node in list(world):
        if node.tag != "body" or node.get("name") not in module.KEYS:
            world.remove(node)
    for node in list(root):
        if node.tag not in {"compiler", "option", "asset", "worldbody"}:
            root.remove(node)
    asset = root.find("asset")
    for node in list(asset):
        if node.tag != "material":
            asset.remove(node)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    require(m.nv == len(module.KEYS), "unexpected extra components")
    return m


def solid(m, key):
    """Compute geometric limits and a uniform reference from compiled primitive dimensions."""
    wheel = m.body(key)
    joint = m.joint(key)
    require(
        wheel.parentid[0] == 0
        and wheel.jntnum[0] == 1
        and not np.any(m.body_parentid == wheel.id)
        and joint.bodyid[0] == wheel.id
        and joint.type[0] == mj.mjtJoint.mjJNT_HINGE
        and np.array_equal(joint.axis, [0, 0, 1])
        and np.allclose(joint.pos, 0)
        and np.linalg.norm(wheel.ipos[:2]) < 1e-12,
        "expected a centred single-axis handwheel",
    )
    names = ("dial", "stem", "grip", "worm")
    pieces = [m.geom(f"{key}/{name}") for name in names]
    require(
        wheel.geomnum[0] == len(pieces)
        and all(g.bodyid[0] == wheel.id and np.allclose(axes(g.quat), np.eye(3)) for g in pieces)
        and not pieces[-1].contype[0]
        and all(g.contype[0] and np.linalg.norm(g.pos[:2]) < 1e-12 for g in pieces[:-1]),
        "expected three concentric contact solids and a decal",
    )
    bounds, volume, polar = [], [], []
    for i, g in enumerate(pieces):
        x, y, z = g.size
        if i < 2:
            require(g.type[0] == mj.mjtGeom.mjGEOM_CYLINDER, "round flange and stem")
            bounds.append([g.pos[2] - y, g.pos[2] + y])
            volume.append(np.pi * x**2 * (2 * y))
            polar.append(x**2 / 2)
        else:
            require(g.type[0] == mj.mjtGeom.mjGEOM_BOX, "square grip and printed witness")
            bounds.append([g.pos[2] - z, g.pos[2] + z])
            if i == 2:
                volume.append(8 * x * y * z)
                polar.append((x**2 + y**2) / 3)
    lo, hi = np.array(bounds).T
    require(np.max(abs(lo[1:] - hi[:-1])) < 1e-12, "overlap or gap at interfaces")
    mass = wheel.mass[0]
    com = wheel.ipos[2]
    q = axes(wheel.iquat)
    tensor = (q * wheel.inertia) @ q.T
    require(np.max(abs(tensor - np.diag(tensor.diagonal()))) < 1e-14, "principal wheel axes")
    # For any distribution on [lo, hi], E[(z - lo)(hi - z)] >= 0.
    variance = (tensor[0, 0] + tensor[1, 1] - tensor[2, 2]) / (2 * mass)
    return {
        "mass_g": mass * 1000,
        "volume_mm3": sum(volume) * 1e9,
        "z_bounds_mm": [lo[0] * 1000, hi[-1] * 1000],
        "z_com_mm": com * 1000,
        "z_variance_mm2": variance * 1e6,
        "variance_bound_mm2": (com - lo[0]) * (hi[-1] - com) * 1e6,
        "axial_kg_m2": tensor[2, 2],
        "armature_kg_m2": m.dof_armature[joint.dofadr[0]],
        "uniform_part_limits_kg_m2": [mass * min(polar), mass * max(polar)],
        "uniform_kg_m2": mass * np.average(polar, weights=volume),
        "uniform_z_mm": np.average(0.5 * (lo + hi)[:3], weights=volume) * 1000,
    }


def couple(m, key, speed):
    """Apply a tangential couple to the two opposite flats at nonzero angular velocity."""
    axis = int(m.joint(key).dofadr[0])
    grip = m.geom(key + "/grip")
    lever = grip.size[0]
    force = 0.125
    torque = 2 * lever * force
    acceleration = []
    for direction in (-1, 1):
        d = mj.MjData(m)
        d.qvel[axis] = speed
        mj.mj_forward(m, d)
        for side in (-1, 1):
            point = d.geom_xpos[grip.id] + [lever * side, 0, 0]
            tangential = np.array([0.0, force * direction * side, 0.0])
            mj.mj_applyFT(m, d, tangential, np.zeros(3), point, grip.bodyid[0], d.qfrc_applied)
        mj.mj_step(m, d)
        require(
            d.ncon == 0
            and abs(d.qfrc_applied[axis] - direction * torque) < 1e-12
            and d.qvel[axis] * speed > 0,
            "load test requires no contact and no reversal",
        )
        acceleration.append(d.qacc[axis])
    # The velocity and direction of friction are identical in the paired runs.
    return {
        "initial_rad_s": speed,
        "force_per_flat_N": force,
        "couple_Nm": torque,
        "negative_positive_acc_rad_s2": acceleration,
        "inferred_kg_m2": 2 * torque / (acceleration[1] - acceleration[0]),
    }


def survey(cell):
    m = bench(cell)
    return {
        key: {
            "solid": solid(m, key),
            "couple": [couple(m, key, speed) for speed in (-0.5, 0.5)],
        }
        for key in CELLS[cell].KEYS
    }


def response(samples, held):
    torque, acc, angle, speed = np.asarray(samples).T
    require(len(torque) == len(held) and np.isfinite(samples).all(), "bad drive history")
    row = {
        "touch_steps": int(held.sum()),
        "span_deg": np.degrees(np.ptp(angle)),
        "peak_rad_s": float(np.max(abs(speed))),
        "effective_torque_peak_Nm": float(np.max(abs(torque))),
        "fit": None,
    }
    if not held.any() or max(abs(acc[held])) < 1:
        return row
    fit = inertia_l1(torque[held], acc[held])
    row["fit"] = {
        "effective_kg_m2": fit,
        "max_residual_Nm": float(np.max(abs(torque[held] - fit * acc[held]))),
    }
    return row


def replay(cell, path, keep, wheels):
    names = CELLS[cell].KEYS

    def bind(m):
        for key in names:
            require(wheels[key]["solid"] == solid(m, key), "installed handwheel changed")
        v = [m.joint(k).dofadr[0] for k in names]
        q = [m.joint(k).qposadr[0] for k in names]

        def read(d):
            effective = d.qfrc_smooth[v] + d.qfrc_constraint[v]
            return np.stack([effective, d.qacc[v], d.qpos[q], d.qvel[v]], axis=1)

        return read

    report, trace, samples = integrate(cell, path, bind, keep)
    report["wheels"] = {
        key: response(samples[:, i], trace.samples[:, trace.index[f"held/{key}/grip"]] > 0)
        for i, key in enumerate(names)
    }
    if keep:
        np.savez_compressed(keep / "drive.npz", names=names, torque_acc_angle_speed=samples)
    return report


def preload(trace):
    """Include deflection of the compliant stops, even outside the nominal limits."""
    result = {}
    for axis, name in (("x", "longitudinal"), ("y", "lateral")):
        key = "lost_" + axis
        require(trace.units[key] == "um", "lost-motion unit")
        j = trace.index[key]
        values = np.r_[trace.samples[:, j], trace.endpoint[j]]
        held = trace.samples[:, trace.index[f"held/{name}/grip"]] > 0
        require(held.any(), "drive never touched")
        result[name] = {
            "initial_um": values[0],
            "final_um": values[-1],
            "held_range_um": [values[:-1][held].min(), values[:-1][held].max()],
            "span_um": np.ptp(values),
            "min_step": int(values.argmin()),
            "max_step": int(values.argmax()),
        }
    return result


def round_trip(trial, substeps, direction):
    """S08 X drive, 80 ms raised cosine, 120 ms dwell, reversed pulse and dwell."""
    m, d = trial.m, mj.MjData(trial.m)
    mj.mj_copyData(d, m, trial.d)
    v = int(m.joint("longitudinal").dofadr[0])
    wheel, screw, lost = [int(m.joint(k).qposadr[0]) for k in ("longitudinal", "screw/x", "lost/x")]
    stage = m.body("stage").id
    gauge = mj.MjData(m)
    n = 160 * substeps
    t = np.linspace(0, 1, n + 1)
    pulse = direction * 0.00225 * n * np.diff(t / 2 - np.sin(2 * np.pi * t) / (4 * np.pi))
    dwell = np.zeros(240 * substeps)
    samples = []
    for step, torque in enumerate(np.r_[pulse, dwell, -pulse, dwell], 1):
        d.qfrc_applied[v] = torque
        mj.mj_step(m, d)
        if step % substeps:
            continue
        gauge.qpos[:] = d.qpos
        mj.mj_kinematics(m, gauge)
        samples.append(
            [
                np.degrees(d.qpos[wheel]),
                d.qpos[screw] * 1e6,
                d.qpos[lost] * 1e6,
                gauge.xpos[stage, 0] * 1e6,
            ]
        )
    require(not d.warning.number.any() and np.isfinite(samples).all(), "unstable return")
    return np.asarray(samples)


def return_test(path):
    """Separate equal-input travel from play recorded during normal arm transfer."""
    ep = verify_pack(path)
    _, trial = build("S08", 0, None, full=False, robot="panda", spatial=False, paired=False)
    require(matching_setup(ep["identity"], trial.identity), "wrong S08 drawing")
    measured = preload(load(path / "measure.npz"))
    require(
        max(x["span_um"] for x in measured.values()) == ep["evaluation"]["play_um"],
        "preload history does not match the report",
    )
    rows = []
    for substeps in (1, 2, 4, 8):
        trial.m.opt.timestep = 0.0005 / substeps
        rest = round_trip(trial, substeps, 0)
        for sign in (-1, 1):
            angle, feed, lost, travel = (sign * (round_trip(trial, substeps, sign) - rest)).T
            require(np.max(abs(feed + lost - travel)) < 1e-8, "stage displacement decomposition")
            require(angle.max() > 0 and abs(angle[-1]) < angle.max() / 2, "incomplete return")
            halfway = angle.max() / 2
            i, j = np.flatnonzero(angle >= halfway)[[0, -1]]
            require(0 < i < j < len(travel) - 1, "invalid half-travel crossings")
            outward = np.interp(halfway, angle[i - 1 : i + 1], travel[i - 1 : i + 1])
            back = np.interp(halfway, angle[j : j + 2][::-1], travel[j : j + 2][::-1])
            rows.append(
                {
                    "initial_sign": sign,
                    "step_us": trial.m.opt.timestep * 1e6,
                    "peak_deg": angle.max(),
                    "peak_um": travel.max(),
                    "return_um": travel[-1],
                    "max_transfer_error_um": np.max(abs(travel - reticle.PITCH * angle)),
                    "difference_at_half_angle_um": back - outward,
                    "nut_range_um": np.ptp(lost),
                }
            )
    return {"model": trial.identity["compiled"], "preload": measured, "reversals": rows}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cells", choices=tuple(CELLS), nargs="+", default=tuple(CELLS))
    parser.add_argument("--native", type=Path, help="Native controller root with Sxx/Sxx-*/")
    parser.add_argument("--keep", type=Path, help="New directory for step-only replays")
    parser.add_argument("--return-test", type=Path, help="S08 replay for a reversal test")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.keep and not args.native:
        parser.error("--keep requires --native")
    if args.return_test and "S08" not in args.cells:
        parser.error("--return-test requires S08")
    if args.out and args.out.exists():
        raise FileExistsError(args.out)
    if args.keep:
        args.keep.mkdir(parents=True)
    rows = {}
    for cell in args.cells:
        wheels = survey(cell)
        rows[cell] = {"wheels": wheels}
        if args.native:
            (path,) = (args.native / cell).glob(f"{cell}-*")
            keep = args.keep.resolve() / cell if args.keep else None
            rows[cell]["replay"] = replay(cell, path.resolve(), keep, wheels)
    if args.return_test:
        rows["S08"]["return"] = return_test(args.return_test)
    report = json.dumps(rows, indent=2, allow_nan=False)
    if args.out:
        with args.out.open("x") as f:
            print(report, file=f)
    else:
        print(report)


if __name__ == "__main__":
    main()
