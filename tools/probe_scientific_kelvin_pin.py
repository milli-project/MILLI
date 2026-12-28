"""S18 cross-pin inertia from the contact solid and in the coupled four-wire clamps."""

import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.expanded import kelvin
from engine.milli_scientific.workcells.expanded.platform import materials
from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.verification import verify_pack
from tools.check_scientific_campaign import require
from tools.check_scientific_reference import LOADS
from tools.probe_scientific_supports import axes
from tools.scientific_inertial_replay import integrate, matching_setup

MASS = 0.006
HEADS = ("high", "low")


def isolated(key):
    """Keep the actual pin and caps but remove the two separately hinged jaws and wire."""
    root = ET.Element("mujoco")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", timestep=".0005", gravity="0 0 0", integrator="implicitfast")
    materials(root)
    world = ET.SubElement(root, "worldbody")
    kelvin.Instrument().build(world, root)
    pin = world.find(f"body[@name='{key}']")
    for child in list(pin):
        if child.tag in {"body", "site"}:
            pin.remove(child)
    world.clear()
    world.append(pin)
    for node in root.findall("equality") + root.findall("tendon"):
        root.remove(node)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def reference(m, key):
    """Integrate circular cross sections about x in SI. No assigned moments enter this."""
    body = m.body(key)
    require(
        abs(body.mass[0] - MASS) < 1e-12 and np.linalg.norm(body.ipos) < 1e-12,
        "centred 6 g pin",
    )
    pieces = []
    for g in np.flatnonzero(m.geom_bodyid == body.id):
        x, y, z = m.geom_pos[g]
        radius, half = m.geom_size[g, :2]
        require(
            m.geom_type[g] == mj.mjtGeom.mjGEOM_CYLINDER
            and m.geom_contype[g]
            and abs(axes(m.geom_quat[g])[0, 2]) > 1 - 1e-12
            and math.hypot(y, z) < 1e-12,
            "expected coaxial collision cylinders",
        )
        pieces.append((x - half, x + half, radius))
    require(len(pieces) == 3, "pin and two caps")
    pieces.sort()
    lo, hi, r = np.asarray(pieces).T
    require(
        max(abs(lo[1:] - hi[:-1])) < 1e-12
        and max(abs(lo + hi[::-1])) < 1e-12
        and abs(r[0] - r[-1]) < 1e-12,
        "asymmetric, overlapping or disjoint cross sections",
    )
    volume = np.pi * r**2 * (hi - lo)
    axial = 0.5 * np.average(r**2, weights=volume)
    transverse = np.average(r**2 / 4 + (lo**2 + lo * hi + hi**2) / 3, weights=volume)
    return np.array(pieces), volume.sum(), MASS * np.array([axial, transverse, transverse])


def impulse(key):
    m = isolated(key)
    pin = m.body(key)
    pieces, volume, ref = reference(m, key)
    rotation = axes(pin.iquat)
    tensor = (rotation * pin.inertia) @ rotation.T
    require(m.nv == 6 and not np.any(m.dof_armature), "free pin")
    # Even if all the mass were concentrated on the outer circumference.
    bound = MASS * max(pieces[:, 2]) ** 2
    torque = 1e-5
    steps = 40
    duration = m.opt.timestep * steps
    velocities = []
    for axis in range(3):
        d = mj.MjData(m)
        d.xfrc_applied[pin.id, axis + 3] = torque
        mj.mj_step(m, d, steps)
        require(not d.ncon and np.linalg.norm(d.qvel[:3]) < 1e-12, "unexpected external load")
        velocities.append(d.qvel[3:].copy())
    speed = np.array(velocities)
    return {
        "mass_g": MASS * 1e3,
        "x0_x1_radius_mm": (pieces * 1e3).tolist(),
        "volume_mm3": volume * 1e9,
        "equivalent_density_kg_m3": MASS / volume,
        "uniform_kg_m2": ref.tolist(),
        "compiled_kg_m2": tensor.diagonal().tolist(),
        "axial_bound_kg_m2": bound,
        "axial_bound_ratio": tensor[0, 0] / bound,
        "torque_Nm": torque,
        "duration_s": duration,
        "reference_rad_s": (torque * duration / ref).tolist(),
        "speed_rad_s": speed.diagonal().tolist(),
        "max_cross_axis_rad_s": float(np.max(abs(speed - np.diag(speed.diagonal())))),
    }


def observer(m):
    """Project the articulated equations onto pin-only rotation about local x."""
    indices = []
    for key in HEADS:
        reference(m, key)
        body = m.body(key)
        pin = m.joint(key + "/free")
        require(
            pin.type[0] == mj.mjtJoint.mjJNT_FREE and pin.bodyid[0] == body.id,
            "unconstrained carrier",
        )
        a = int(pin.dofadr[0]) + 3
        dofs = [a]
        poses = []
        for suffix, sign in (("source", -1), ("sense", 1)):
            jaw = m.body(f"{key}/{suffix}")
            hinge = m.joint(f"{key}/{suffix}/pivot")
            require(
                hinge.bodyid[0] == jaw.id
                and hinge.type[0] == mj.mjtJoint.mjJNT_HINGE
                and jaw.parentid[0] == body.id
                and np.linalg.norm(jaw.pos) < 1e-12
                and np.linalg.norm(hinge.pos) < 1e-12
                and np.linalg.norm(axes(jaw.quat) @ hinge.axis - [sign, 0, 0]) < 1e-12,
                "opposed pivots on the pin axis",
            )
            dofs.append(int(hinge.dofadr[0]))
            poses.append(int(hinge.qposadr[0]))
        require(not np.any(m.dof_armature[dofs]), "unexpected reflected inertia")
        indices.append((*dofs, *poses))

    def observe(d):
        # (1, +1, -1) keeps both jaw frames fixed for a virtual rotation of
        # the pin. Include spring, constraint, contact and bias contributions.
        q = d.qfrc_smooth + d.qfrc_constraint
        return [
            (
                q[a] + q[s] - q[t],
                d.qacc[a],
                d.qvel[a],
                0.5 * (d.qpos[qs] - d.qpos[qt]),
            )
            for a, s, t, qs, qt in indices
        ]

    return observe


def fit(samples):
    """Least squares through the origin. Use accelerations from the solver, not Δv/dt."""
    torque, acc, speed, lag = np.asarray(samples).T
    require(np.isfinite(samples).all() and max(abs(acc)) > 1, "missing excitation")
    estimate = (acc @ torque) / (acc @ acc)
    return {
        "steps": len(acc),
        "fitted_kg_m2": estimate,
        "max_residual_Nm": float(max(abs(torque - estimate * acc))),
        "peak_effective_torque_Nm": float(max(abs(torque))),
        "peak_acc_rad_s2": float(max(abs(acc))),
        "peak_speed_rad_s": float(max(abs(speed))),
        "peak_jaw_bisector_lag_deg": float(np.degrees(max(abs(lag)))),
    }


def landing():
    """Lateral return to the original support. Change only the initial conditions and clock."""
    _, trial = build("S18", 0, None, full=False, robot="panda", spatial=False, paired=False)
    m = trial.m
    read = observer(m)
    pin = m.joint("high/free")
    pos, vel = int(pin.qposadr[0]), int(pin.dofadr[0])
    members = {m.body(key).id for key in ("high", "high/source", "high/sense")}
    results = []
    for dt in (0.0005, 0.00025, 0.000125, 0.0000625):
        m.opt.timestep = dt
        for speed in (-0.04, 0.04):
            d = mj.MjData(m)
            d.qpos[:] = trial.d.qpos
            d.ctrl[:] = trial.d.ctrl
            d.qpos[pos : pos + 7] = m.qpos0[pos : pos + 7]
            d.qpos[pos + 2] += 0.0005
            for jaw in ("source", "sense"):
                d.joint(f"high/{jaw}/pivot").qpos[:] = np.radians(0.35)
            d.qvel[vel + 1] = speed
            hit = None
            samples = []
            for step in range(round(0.1 / dt)):
                mj.mj_step(m, d)
                samples.append(read(d)[0])
                if hit is None:
                    touching = {
                        tuple(sorted(m.geom(g).name for g in pair))
                        for pair in d.contact.geom
                        if members.intersection(m.geom_bodyid[pair])
                    }
                    if touching:
                        require(step > 0, "initial penetration")
                        hit = {"first_ms": step * dt * 1e3, "first_pairs": sorted(touching)}
            require(hit is not None, "missed support")
            results.append(
                dict(
                    step_us=dt * 1e6,
                    lateral_mm_s=speed * 1e3,
                    release_mm=0.5,
                    duration_ms=100.0,
                    **hit,
                    **fit(samples),
                )
            )
    return results


def replay(native, keep):
    report, trace, samples = integrate("S18", native, observer, keep)
    report["pins"] = {}
    for i, key in enumerate(HEADS):
        mask = np.zeros(len(samples), dtype=bool)
        for jaw in ("source", "sense"):
            column = f"held/{key}/{jaw}/grip"
            mask |= trace.samples[:, trace.index[column]] > 0
        report["pins"][key] = {"all": fit(samples[:, i]), "held": fit(samples[mask, i])}
    if keep:
        np.savez_compressed(keep / "pins.npz", torque_acc_speed_lag=samples)
    return report


def pulse_response(trial, joint, load, substeps):
    """The same 10 ms half-cosine as the reference screen, plus two observable modes."""
    m = trial.m
    v = int(m.joint(joint).dofadr[0])
    a, b = [int(m.joint(f"high/{jaw}/pivot").qposadr[0]) for jaw in ("source", "sense")]
    rise = 20 * substeps
    t = np.linspace(0, 1, rise + 1)
    pulse = np.diff(0.5 * t - np.sin(2 * np.pi * t) / (4 * np.pi)) * rise
    result = np.zeros((3, 61, 3))
    gauge = mj.MjData(m)
    for i, sign in enumerate((0, -1, 1)):
        d = mj.MjData(m)
        mj.mj_copyData(d, m, trial.d)
        require(not d.qfrc_applied.any(), "existing drive")
        for frame in range(60):
            for k in range(frame * substeps, (frame + 1) * substeps):
                d.qfrc_applied[v] = sign * load * pulse[k] if k < rise else 0.0
                mj.mj_step(m, d)
            # Recompute poses at the sample boundary without perturbing solver state.
            gauge.qpos[:] = d.qpos
            mj.mj_fwdPosition(m, gauge)
            gap = trial.scene.measure(m, gauge, {})["high/gap"]
            result[i, frame + 1] = (d.qpos[a], d.qpos[a] + d.qpos[b], gap)
        require(not d.warning.number.any(), "unstable response")
    # Signed changes in source angle (mrad), total jaw angle (mrad) and free gap (µm).
    return 1000 * (result[1:] - result[0])


def compliance(path):
    """Repeat the existing S18 impulse screen at rest and at the loaded terminal."""
    ep = verify_pack(path)
    _, trial = build("S18", 0, None, full=False, robot="panda", spatial=False, paired=False)
    m, d = trial.m, trial.d
    require(matching_setup(ep["identity"], trial.identity), "wrong pin drawing")
    joint, load = LOADS["S18"]
    dt = m.opt.timestep
    result = {"model": ep["identity"]["compiled"], "joint": joint, "peak_Nm": load}
    for name in ("parked", "mounted"):
        m.opt.timestep = dt
        if name == "mounted":
            with np.load(path / "episode.npz", allow_pickle=False) as state:
                d.qpos[:] = state["states"][-1]
                d.qvel[:] = state["velocity"][-1]
                d.ctrl[:] = state["ctrls"][-1]
            d.qacc_warmstart[:] = 0
            mj.mj_forward(m, d)
        measurement = trial.scene.read(m, d)
        loads = [measurement[key] for key in ("high/rest", "high/source", "high/sense")]
        if name == "parked":
            require(loads[0] > 0 and not any(loads[1:]), "missing support")
        else:
            require(loads[0] == 0 and min(loads[1:]) > 0.028, "missing terminal contact")
        case = {
            "angle_deg": float(np.degrees(d.joint(joint).qpos[0])),
            "initial_gap_mm": measurement["high/gap"],
            "rest_source_sense_N": loads,
            "series": [],
        }
        previous = None
        for substeps in (1, 2, 4, 8, 16, 32, 64, 128):
            m.opt.timestep = dt / substeps
            value = pulse_response(trial, joint, load, substeps)
            peak, angle, gap = abs(value).max(axis=(0, 1))
            point = {
                "step_us": m.opt.timestep * 1e6,
                "peak_mrad": peak,
                "opening_peak_mrad": angle,
                "gap_peak_um": gap,
            }
            if previous is not None:
                diff = abs(value - previous)
                point["delta_mrad"] = float(diff[:, :, 0].max())
                point["relative"] = point["delta_mrad"] / point["peak_mrad"]
                point["loaded_delta_mrad"] = float(diff[:, :21, 0].max())
                point["opening_delta_mrad"] = float(diff[:, :, 1].max())
                point["gap_delta_um"] = float(diff[:, :, 2].max())
            case["series"].append(point)
            previous = value
        result[name] = case
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, help="S18 native seed 0 episode to reintegrate")
    parser.add_argument("--keep", type=Path, help="New replay directory including pin diagnostics")
    parser.add_argument("--landing", action="store_true", help="Lateral return at four timesteps")
    parser.add_argument(
        "--compliance", type=Path, help="Compare parked and final grips of a replay"
    )
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.keep and not args.native:
        parser.error("--keep requires --native")
    if args.out and args.out.exists():
        raise FileExistsError(args.out)
    row = {"pins": {key: impulse(key) for key in HEADS}}
    if args.landing:
        row["landing"] = landing()
    if args.native:
        row["replay"] = replay(args.native.resolve(), args.keep.resolve() if args.keep else None)
    if args.compliance:
        row["compliance"] = compliance(args.compliance)
    report = json.dumps(row, indent=2, allow_nan=False)
    if args.out:
        with args.out.open("x") as f:
            print(report, file=f)
    else:
        print(report)


if __name__ == "__main__":
    main()
