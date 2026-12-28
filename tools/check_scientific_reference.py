"""Offline Scientific geometry and small-load tests, separate from policy evaluation.

Use bash milli python -m tools.check_scientific_reference OUTPUT.json.
External forces only act on fresh, in-memory engineering trial copies.
"""

import json
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.skin import label, rig_mask, visible
from engine.milli_scientific.workcells.studio.component_shape import TOOLS, machine
from engine.milli_scientific.workcells.studio.component_specs import PARTS

# Joint name, peak load in N (slides) or Nm (hinges). These are screening
# loads for the simulator, never instructions for physical instruments.
LOADS = {
    "S01": ("s01_push", 0.16),
    "S02": ("sample/leaf-1-1", 0.024),
    "S03": ("shoe/y", 0.12),
    "S04": ("roller/0/travel", 0.09),
    "S05": ("A/turn_yaw", 0.0007),
    "S06": ("bearing", 0.33),
    "S07": ("plunger", 0.06),
    "S08": ("lost/x", 0.32),
    "S09": ("runout/u", 0.25),
    "S10": ("field-stop", 0.001),
    "S11": ("s11_travel", 0.044),
    "S12": ("cell", 0.62),
    "S13": ("reading", 0.07),
    "S14": ("compliance", 0.084),
    "S15": ("feel", 0.23),
    "S16": ("positive/travel", 0.13),
    "S17": ("retract", 0.12),
    "S18": ("high/source/pivot", 0.004),
    "S19": ("travel", 0.08),
    "S20": ("angle", 0.00005),
    "S21": ("near/spring", 0.45),
    "S22": ("upper/squeeze", 0.78),
    "S23": ("transmit/flex", 0.11),
    "S24": ("pad", 0.40),
    "S25": ("compression", 0.17),
    "S27": ("angle", 0.003),
    "S28": ("swing", 0.012),
    "S29": ("north/preload", 0.40),
    "S30": ("left/clearance", 0.113),
}


def verify_mesh(typ, size, r, part):
    points, faces, material = machine(typ, size, r, part)
    points = np.asarray(points)
    # Independently check analytic MuJoCo primitive extents, winding and
    # two-sided edge incidence. Do not rely on a rendered silhouette.
    signed = Counter((a, b) for row in faces for a, b in zip(row, row[1:] + row[:1]))
    if (
        len(faces) != len(material)
        or set(material) != {0, 1}
        or not all(c == signed[b, a] == 1 for (a, b), c in signed.items())
        or len(points) + len(faces) - len(signed) // 2 != 2
    ):
        raise ValueError("Open or non-manifold finish")
    if typ == mj.mjtGeom.mjGEOM_CYLINDER:
        half = np.asarray([size[0], size[0], size[1]])
        if np.linalg.norm(points[:, :2], axis=1).max() > half[0] + 1e-6:
            raise ValueError("Outside cylinder")
    else:
        half = np.asarray(size)
    np.testing.assert_allclose(points.max(axis=0), half, atol=1.0e-6, rtol=0)
    np.testing.assert_allclose(points.min(axis=0), -half, atol=1.0e-6, rtol=0)


def projected_widths(b, index, spec, camera):
    """Screen-space scale estimate, independent of solid occlusion or materials.

    Project the nominal axial tool width at the part axis for each groove.
    Clipping a cut near a fillet can reduce the true width. Neither the
    contour nor its visibility is inferred from this centre-line estimate.
    """
    half = b.m.geom_size[index, 1 if b.m.geom_type[index] == 5 else 2]
    axis = b.d.geom_xmat[index].reshape(3, 3)[:, 2]
    origin = b.d.geom_xpos[index] - np.asarray(camera["xyz"])
    dz = TOOLS[spec.operation][0] * 0.001
    offsets = half * np.asarray(spec.locations)[:, None] + np.array([-dz, dz])
    local = (origin + offsets[..., None] * axis) @ np.asarray(camera["R"])
    if (local[..., 2] >= 0).any():
        raise ValueError("Behind Scientific camera")
    px = np.asarray(camera["K"][:2]) * local[..., :2] / -local[..., 2:]
    return np.linalg.norm(px[:, 1] - px[:, 0], axis=1).tolist()


def inventory(b, key):
    m = b.m
    mask = rig_mask(m, b.scene)
    geoms = {label(m, g): g for g in range(m.ngeom) if visible(m, g) and not mask[g]}
    names = []
    cuts = []
    contacts = []
    projected = []
    camera = next(c for c in b.rig.poses(b.d) if c["name"] == "head")
    for spec in PARTS[key]:
        for name in spec.names.split():
            i = geoms[name]
            names.append(name)
            if not spec.operation:
                continue
            typ = m.geom_type[i]
            verify_mesh(typ, m.geom_size[i] * 1000, 0.2, spec)
            cuts.append(name)
            projected.extend(projected_widths(b, i, spec, camera))
            if m.geom_contype[i] or m.geom_conaffinity[i]:
                contacts.append(name)
    if len(names) != len(set(names)) or not cuts:
        raise ValueError(key)
    return {
        "surfaces": len(names),
        "profiles": len(cuts),
        "collision_enabled": len(contacts),
        "nominal_width_px": {
            "count": len(projected),
            "below_one_px": sum(w < 1 for w in projected),
            "median": float(np.median(projected)),
            "max": max(projected),
        },
    }


def pulse(m, initial, joint, magnitude, substeps):
    d = mj.MjData(m)
    mj.mj_copyData(d, m, initial)
    j = m.joint(joint)
    q = j.qposadr[0]
    v = j.dofadr[0]
    base = float(d.qfrc_applied[v])
    trace = [d.qpos[q]]
    # Use the mean of the continuous half-cosine pulse on each integration
    # interval, matching time-integrated force at all step sizes.
    rise = 20 * substeps
    t = np.linspace(0.0, 1.0, rise + 1)
    load = np.diff(0.5 * t - np.sin(2 * np.pi * t) / (4 * np.pi)) * rise
    for frame in range(60):
        for n in range(frame * substeps, (frame + 1) * substeps):
            d.qfrc_applied[v] = base + (magnitude * load[n] if n < rise else 0.0)
            mj.mj_step(m, d)
        trace.append(d.qpos[q])
    if d.warning.number.any() or not np.isfinite(trace).all():
        raise ValueError(f"Invalid dynamics for {joint}")
    return np.asarray(trace)


def signed_traces(b, joint, peak, substeps):
    rest = pulse(b.m, b.d, joint, 0, substeps)
    traces = []
    for sign in (-1, 1):
        q = pulse(b.m, b.d, joint, sign * peak, substeps)
        traces.append((q - rest) * 1000)
    return np.asarray(traces)


def investigate(key, seed):
    """Isolate timestep and constraint stopping tolerance in sensitive cases."""
    _, b = build(key, seed, None)
    m = b.m
    joint, peak = LOADS[key]
    dt, original = m.opt.timestep, m.opt.tolerance
    if not np.isclose(dt, 0.0005):
        raise ValueError(f"Unexpected clock for {key}")
    trials = []
    try:
        for tol in (original, original * 0.001):
            m.opt.tolerance = tol
            prev = None
            for substeps in (8, 16, 32):
                m.opt.timestep = dt / substeps
                now = signed_traces(b, joint, peak, substeps)
                if prev is not None:
                    delta = np.abs(now - prev)
                    direction, tick = np.unravel_index(delta.argmax(), delta.shape)
                    trials.append(
                        {
                            "tolerance": tol,
                            "fine_dt_us": m.opt.timestep * 1.0e6,
                            "fine_peak": float(np.abs(now).max()),
                            "delta_during_10ms_load": float(delta[:, :21].max()),
                            "delta_max": float(delta.max()),
                            "argmax_sign": (-1, 1)[direction],
                            "argmax_time_ms": float(tick) * 0.5,
                        }
                    )
                prev = now
    finally:
        m.opt.timestep = dt
        m.opt.tolerance = original
    return {"joint": joint, "iterations": m.opt.iterations, "trials": trials}


def response(b, key):
    m = b.m
    joint, peak = LOADS[key]
    angular = m.joint(joint).type[0] == mj.mjtJoint.mjJNT_HINGE
    dt = m.opt.timestep
    if not np.isclose(dt, 0.0005):
        raise ValueError(f"Unexpected clock for {key}")
    runs = {}
    try:
        for substeps in (1, 2, 4, 8, 16):
            # Trigger the more expensive fine pair on the same 250/125 us
            # relative discrepancy used in the accompanying screening report.
            if (
                substeps == 8
                and np.abs(runs[2] - runs[4]).max() <= 0.1 * np.abs(runs[4]).max()
            ):
                break
            m.opt.timestep = dt / substeps
            runs[substeps] = signed_traces(b, joint, peak, substeps)
    finally:
        m.opt.timestep = dt
    return {
        "joint": joint,
        "load": peak,
        "load_unit": "Nm" if angular else "N",
        "unit": "mrad" if angular else "mm",
        "peak_500us": np.abs(runs[1]).max(axis=1).tolist(),
        "peak_250us": np.abs(runs[2]).max(axis=1).tolist(),
        "peak_125us": np.abs(runs[4]).max(axis=1).tolist(),
        "max_trace_delta_250_125": float(np.abs(runs[2] - runs[4]).max()),
        **(
            {
                "peak_62.5us": np.abs(runs[8]).max(axis=1).tolist(),
                "peak_31.25us": np.abs(runs[16]).max(axis=1).tolist(),
                "max_trace_delta_125_62.5": float(np.abs(runs[4] - runs[8]).max()),
                "max_trace_delta_62.5_31.25": float(np.abs(runs[8] - runs[16]).max()),
            }
            if 8 in runs
            else {}
        ),
        "residual_500us": runs[1][:, -1].tolist(),
        "max_trace_delta_500_250": float(np.abs(runs[1] - runs[2]).max()),
    }


def audit(key, seed):
    _, b = build(key, seed, None)
    return {**inventory(b, key), **response(b, key)}


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seeds", nargs="+", type=int, default=[0, 7])
    parser.add_argument(
        "--cells", nargs="+", choices=tuple(PARTS), default=tuple(PARTS)
    )
    parser.add_argument(
        "--investigate",
        action="store_true",
        help="run fine-step tolerance diagnostics in place of the normal screen",
    )
    args = parser.parse_args()
    run = investigate if args.investigate else audit
    rows = {}
    for key in args.cells:
        rows[key] = {seed: run(key, seed) for seed in args.seeds}
        print(key, "ok", flush=True)
    with args.out.open("x") as f:
        json.dump(
            {"mujoco": mj.__version__, "rows": rows}, f, indent=2, allow_nan=False
        )
        f.write("\n")
