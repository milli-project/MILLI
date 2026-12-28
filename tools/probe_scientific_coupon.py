"""S22 stock inertia and axial forces transmitted in a recorded 1 N proof cycle."""

import argparse
import json
import math
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import trimesh

from engine.milli_scientific.workcells.expanded import tensile
from engine.milli_scientific.workcells.placement import build
from tools.check_scientific_campaign import require
from tools.probe_scientific_supports import axes
from tools.probe_scientific_supports import reactions as contact_wrench
from tools.scientific_force_replay import replay as force_replay

MASS = 0.0047
STL_SHA = "de24aa36f22954d777601e2c7b35aa69faa631c15297399a916e5c03bfabfb27"


def reference():
    """Triangle-surface volume integrals, independent of any shoulder decomposition."""
    src = Path(tensile.__file__).with_name("OpenPull-1BA.stl")
    require(sha256(src.read_bytes()).hexdigest() == STL_SHA, "unexpected source geometry")
    mesh = trimesh.load(src)
    require(mesh.is_volume, "expected closed, outward oriented stock")
    require(np.linalg.norm(mesh.center_mass - [0, 0, 2]) < 1e-9, "stock datum")
    # File axes are length, width, thickness. The fixture rotates them to z, x, y.
    order = [1, 2, 0]
    inertia = mesh.moment_inertia[np.ix_(order, order)] * 1e-6 * MASS / mesh.volume
    return mesh.volume, mesh.extents[order], inertia


def isolated():
    """The original solid alone in zero gravity, without rack or jaws."""
    root = ET.Element("mujoco")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", timestep=".0005", gravity="0 0 0", integrator="implicitfast")
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "material", name="lab-ivory")
    world = ET.SubElement(root, "worldbody")
    tensile.coupon(world, root)
    for item in world.findall("geom"):
        world.remove(item)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def impulse():
    volume, size, expected = reference()
    m = isolated()
    strip = m.body("strip")
    require(
        m.nv == 6 and abs(strip.mass[0] - MASS) < 1e-12 and np.linalg.norm(strip.ipos) < 1e-12,
        "centred free strip",
    )
    rotation = axes(strip.iquat)
    model = (rotation * strip.inertia) @ rotation.T
    # Apply only a pure torque to this isolated specimen. No such load is
    # injected into the arm replay. Each axis starts from rest.
    torque = 1e-5
    steps = 40
    duration = m.opt.timestep * steps
    speed = []
    for j in range(3):
        d = mj.MjData(m)
        d.xfrc_applied[strip.id, j + 3] = torque
        mj.mj_step(m, d, steps)
        require(not d.ncon and np.linalg.norm(d.qvel[:3]) < 1e-12, "spurious translation")
        speed.append(d.qvel[3:].copy())
    expected_speed = np.linalg.inv(expected) * (duration * torque)
    return {
        "source_sha256": STL_SHA,
        "mass_g": MASS * 1000,
        "volume_mm3": float(volume),
        "size_mm": size.tolist(),
        "source_kg_m2": expected.diagonal().tolist(),
        "compiled_kg_m2": model.diagonal().tolist(),
        "inertia_relative_error": (model.diagonal() / expected.diagonal() - 1).tolist(),
        "torque_Nm": torque,
        "duration_s": duration,
        "reference_rad_s": expected_speed.diagonal().tolist(),
        "speed_rad_s": np.diag(speed).tolist(),
        "speed_relative_error": (np.diag(speed) / expected_speed.diagonal() - 1).tolist(),
        "max_cross_axis_rad_s": float(np.max(abs(np.array(speed) - np.diag(np.diag(speed))))),
    }


def tray_test():
    """Off-centre first contact on the actual tray. Only initial conditions change."""
    _, trial = build("S22", 0, None, full=False, robot="dual_piper", spatial=False, paired=False)
    m = trial.m
    _, _, tensor = reference()
    strip = m.body("strip").id
    i = m.jnt_qposadr[m.joint("strip/free").id]
    w = m.body_dofadr[strip] + 4
    dt = m.opt.timestep
    results = []
    for angle in (-1.0, -0.5, -0.25, 0.25, 0.5, 1.0):
        d = mj.MjData(m)
        d.ctrl[:] = trial.d.ctrl
        d.qpos[:] = trial.d.qpos
        d.qpos[i : i + 3] = m.qpos0[i : i + 3] + [0, 0, 0.0005]
        d.qpos[i + 3 : i + 7] = [
            math.cos(math.radians(angle) / 2),
            0,
            math.sin(math.radians(angle) / 2),
            0,
        ]
        mj.mj_forward(m, d)
        require(not any(strip in m.geom_bodyid[c.geom] for c in d.contact), "strip not released")
        hit = None
        peak = 0.0
        for step in range(round(0.2 / dt)):
            previous = d.qvel[w]
            mj.mj_step(m, d)
            peak = max(peak, abs(d.qvel[w]))
            if hit is not None:
                continue
            forces, moment = contact_wrench(m, d, [strip])
            if not forces:
                continue
            require(set(forces) == {"tray -> lower/sample"}, "unintended contact")
            speed = d.qvel[w] - previous
            require(abs(previous) < 1e-12 and abs(speed) > 1e-6, "invalid first impulse")
            measured = moment[1] * dt / speed
            hit = {
                "tilt_deg": angle,
                "first_contact_ms": step * dt * 1000,
                "first_load_N": float(forces["tray -> lower/sample"][2]),
                "first_torque_Nm": float(moment[1]),
                "first_speed_rad_s": float(speed),
                "inferred_kg_m2": float(measured),
                "inertia_relative_error": float(measured / tensor[1, 1] - 1),
            }
        require(hit is not None, "missing tray support")
        hit["peak_200ms_rad_s"] = float(peak)
        results.append(hit)
    return results


def reactions(m, d):
    """Vertical force at the strip, with contact normal and both friction directions."""
    strip = m.body("strip").id
    require(abs(m.body_mass[strip] - MASS) < 1e-12, "changed stock mass")
    z = m.body_dofadr[strip] + 2
    wrench = np.empty(6)
    forces = {"upper": 0.0, "lower": 0.0}
    for j, c in enumerate(d.contact):
        a, b = c.geom
        if strip not in m.geom_bodyid[[a, b]]:
            continue
        mj.mj_contactForce(m, d, j, wrench)
        if not wrench.any():
            continue
        sign = 1 if m.geom_bodyid[b] == strip else -1
        face = m.geom(a if sign == 1 else b).name
        require(
            face in ("upper/fixed", "upper/moving", "lower/fixed", "lower/moving"),
            f"external support {face}",
        )
        forces[face.split("/")[0]] += sign * (c.frame.reshape(3, 3).T @ wrench[:3])[2]
    return [d.actuator("witness").force[0], forces["upper"], forces["lower"], d.qacc[z]]


def proof(data):
    """Keep command, upper traction, lower reaction and weight separate."""
    load, upper, lower, acc = np.asarray(data).T
    expected = np.repeat([0.25, 0.5, 0.75] + [1.0] * 16 + [0.75, 0.50, 0.25, 0.0, 0.0], 40)
    require(np.array_equal(load, expected), "wrong proof schedule")
    full = load == 1
    steady = slice(np.flatnonzero(full)[-1] - 199, np.flatnonzero(full)[-1] + 1)
    imbalance = upper + lower - MASS * (acc + 9.81)
    return {
        "plateau_steps": int(full.sum()),
        "load_N": float(load.max()),
        "weight_N": MASS * 9.81,
        "upper_range_N": [float(upper[full].min()), float(upper[full].max())],
        "lower_range_N": [float(lower[full].min()), float(lower[full].max())],
        "upper_last100ms_mean_N": float(upper[steady].mean()),
        "lower_last100ms_mean_N": float(lower[steady].mean()),
        "max_imbalance_N": float(abs(imbalance).max()),
    }


def replay(native, cycles, keep):
    report, trace, ticks, data = force_replay("S22", native, cycles, keep, reactions, "challenge")
    require(
        trace.units["pull"] == "N"
        and np.array_equal(trace.samples[ticks, trace.index["pull"]], data[:, 0]),
        "load mismatch",
    )
    report["proof"] = proof(data)
    if keep:
        np.savez_compressed(keep / "proof.npz", load_upper_lower_acc=data)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, help="Native reference episode, S22 seed 0")
    parser.add_argument("--cycles", type=Path, help="Matching Cycles episode, reference 12 spp")
    parser.add_argument("--keep", type=Path, help="New directory for replay and proof samples")
    parser.add_argument(
        "--tray",
        action="store_true",
        help="Run six 0.5 mm release conditions in the production rig",
    )
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if bool(args.native) != bool(args.cycles) or (args.keep and not args.native):
        parser.error("use --native and --cycles together for replay")
    if args.out and args.out.exists():
        raise FileExistsError(args.out)
    row = {"impulse": impulse()}
    if args.tray:
        row["tray"] = tray_test()
    if args.native:
        if args.keep:
            args.keep.mkdir(parents=True)
        row["replay"] = replay(
            args.native.resolve(), args.cycles.resolve(), args.keep.resolve() if args.keep else None
        )
    report = json.dumps(row, indent=2, allow_nan=False)
    if args.out:
        with args.out.open("x") as f:
            print(report, file=f)
    else:
        print(report)


if __name__ == "__main__":
    main()
