"""Gravity release above the real M3 guide. Independent of controllers and scores."""

import argparse
import json
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim

SEED = 36700
DURATION_MS = 32
GATE_MM = 3.0
HEIGHT_MM = 0.2
TAIL_MS = 4
LOAD_N = 0.001
SUPPORT_FRACTION = 0.9
STOP_MM = 0.02
STEPS_US = (125.0, 62.5, 31.25, 15.625)
# Tip offset along +X, tilt of the head about +Y, then spin defined in screw coordinates.
CASES = (
    *((x, 0, 0) for x in (0, 40, 60, 80, 120, 160, 380, 550, 5000)),
    (0, 1, 0),
    (0, 2, 0),
    *((80, tilt, 0) for tilt in (-2, -1, 1, 2)),
    (80, 0, 180),
)
# Held out from the +X comparison. Rotate the entire release about the bore
# (including its lateral error), not just the screw spin. The first group
# puts the centreline on a panel junction. The others miss the seam, have
# reversed tilt or sample different portions of the entry flank.
OFF_AXIS = (
    (80, -2, 0, 2.8125), (80, -2, 0, 39.375), (80, -2, 0, 146.7),
    (80, -2, 180, 2.8125), (0, 2, 90, 73.125), (55, -1.5, 30, 205.2),
    (80, 1, 90, 222.1875), (125, 1.5, 60, 263.4), (160, -1, 0, 310.5),
    (550, 0, 0, 2.8125), (550, 0, 45, 95.625), (550, 0, 270, 193.7),
)
SKEW_SEED = 492361


def skew_cases():
    """Stratify all five coordinates independently, keeping each release fixed across bores."""
    rng = np.random.Generator(np.random.PCG64(SKEW_SEED))
    n = 24
    # One sample per stratum of radius, tilt, tooth phase and both bearings.
    # Uniform radius deliberately covers the near-axis regime as well as the rim.
    spans = (180.0, 3.0, 360.0, 360.0, 360.0)
    columns = [((rng.permutation(n) + rng.random(n)) * (span / n)).round(6).tolist()
               for span in spans]
    return tuple(zip(*columns))


@dataclass(frozen=True)
class Gauge:
    vertices: np.ndarray
    edges: np.ndarray
    axes: np.ndarray
    radii: np.ndarray
    top_mm: float
    land_mm: float
    span_mm: float


def gauge(m):
    """Read the compiled convex solids in their own body frames, in millimetres."""
    from fastener.capture import geom_mesh
    from precision.cell import HEAD, LENGTH

    span = (HEAD + LENGTH) * 1000
    vertices, edges, axes, radii, tops = [], [], [], [], []
    start = 0
    for i in range(m.ngeom):
        name = m.geom(i).name
        if name == "shank" or name.startswith("helix"):
            v, f = geom_mesh(m, i)
            v[:, 2] += span
            vertices.append(v)
            edges.append(np.concatenate((f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]])) + start)
            start += len(v)
        if name.startswith("wall"):
            v, _ = geom_mesh(m, i)
            axis = v[:, :2].mean(axis=0)
            axis /= np.linalg.norm(axis)
            axes.append(axis)
            radii.append((v[:, :2] @ axis).min())
            tops.append(v[:, 2].max())
    vertices = np.vstack(vertices)
    np.testing.assert_allclose(vertices[:, 2].min(), 0, atol=2e-6)
    np.testing.assert_allclose(np.linalg.norm(vertices[:, :2], axis=1).max(), 1.5, atol=2e-6, rtol=0)
    np.testing.assert_allclose(tops, [-0.05] * 64, atol=2e-6)
    # The positive X land starts beyond the largest edge case. The 5 mm miss
    # rests entirely on this raised surface.
    block = m.geom("land1_0")
    np.testing.assert_allclose(block.pos[2] + block.size[2], 0, atol=1e-9)
    land = (block.pos[0] - block.size[0]) * 1e3
    unique = np.unique(np.sort(np.vstack(edges), axis=1), axis=0)
    return Gauge(vertices, unique, np.array(axes), np.array(radii), float(max(tops)), land, span)


def clipped_min_z(vertices, edges, axes, radii):
    """Lowest point outside a convex opening, including new corners cut on mesh edges."""
    gap = vertices[:, :2] @ axes.T - radii
    outside = gap >= 0
    z = vertices[:, 2]
    depth = z[outside.any(axis=1)].min(initial=np.inf)
    if not np.isfinite(depth):
        return None
    left, right = edges.T
    edge, plane = np.nonzero(outside[left] != outside[right])
    if len(edge):
        a, b = left[edge], right[edge]
        t = gap[a, plane] / (gap[a, plane] - gap[b, plane])
        depth = min(depth, np.min(z[a] + t * (z[b] - z[a])))
    return float(depth)


def release(g, case, azimuth_deg=0, tilt_azimuth_deg=None):
    """Return pose relative to the plate and a purely geometric first-touch depth."""
    x_um, tilt, phase = case
    spin = Rotation.from_euler("YZ", (tilt, phase), degrees=True)
    axis = spin.as_matrix()[:, 2]
    tip = np.array([x_um / 1000, 0, HEIGHT_MM])
    if azimuth_deg:
        tip = Rotation.from_euler("Z", azimuth_deg, degrees=True).apply(tip)
    bearing = azimuth_deg if tilt_azimuth_deg is None else tilt_azimuth_deg
    if bearing:
        spin = Rotation.from_euler("Z", bearing, degrees=True) * spin
        axis = spin.as_matrix()[:, 2]
    pose = np.r_[(tip + axis * g.span_mm) / 1000, np.roll(spin.as_quat(), 1)]
    points = spin.apply(g.vertices)
    points[:, :2] += tip[:2]
    if x_um == 5000:
        if points[:, 0].min() < g.land_mm:
            raise ValueError("Miss must be supported by the land")
        return pose, float(points[:, 2].min())
    # Points higher than the free fall can reach cannot touch in this window.
    if np.max(np.abs(points[points[:, 2] <= 6, :2])) >= g.land_mm:
        raise ValueError("Edge test overlaps the land")
    lo = clipped_min_z(points, g.edges, g.axes, g.radii)
    return pose, None if lo is None or lo - g.top_mm >= 6 else lo - g.top_mm


def trial(m, d, initial, pose, step_us, surface):
    """No force on the released screw. Any contact outside the selected support aborts."""
    from fastener.sensing import load

    dt = step_us * 1e-6
    m.opt.timestep = dt
    mj.mj_resetData(m, d)
    load(d, initial)
    screw = m.body("screw").id
    plate = m.body("fixture")
    q = d.qpos[8:15]
    q[:] = pose
    q[:3] += plate.pos
    if d.qvel.any() or d.qfrc_applied.any() or d.xfrc_applied.any():
        raise ValueError("Release must be from rest")
    n = round(1000 * DURATION_MS / step_us)
    poses = np.empty((n + 1, 7))
    velocities = np.empty((n + 1, 6))
    # Count, sum of normals (N), peak overlap (m), world force (N), moment at COM (Nm).
    # The last field isolates normals nearly tangent to the bore, before friction.
    forces = np.zeros((n, 10))
    f = np.zeros(6)
    poses[0] = q
    velocities[0] = d.qvel[8:14]
    for i in range(n):
        mj.mj_step(m, d)
        poses[i + 1] = q
        velocities[i + 1] = d.qvel[8:14]
        # mj_step leaves contacts and forces at poses[i], before integration.
        row = forces[i]
        for j, c in enumerate(d.contact):
            a, b = c.geom
            if m.geom_bodyid[a] == screw:
                other, sign = b, -1
            elif m.geom_bodyid[b] == screw:
                other, sign = a, 1
            else:
                continue
            if m.geom_bodyid[other] != plate.id or not m.geom(other).name.startswith(surface):
                raise ValueError(f"Unexpected screw contact at {i}: {m.geom(other).name}")
            row[0] += 1
            row[2] = max(row[2], -c.dist)
            if c.efc_address >= 0:
                mj.mj_contactForce(m, d, j, f)
                row[1] += f[0]
                frame = c.frame.reshape(3, 3)
                force = sign * (f[:3] @ frame)
                row[3:6] += force
                row[6:9] += np.cross(c.pos - d.xipos[screw], force) + sign * (f[3:] @ frame)
                if surface == "wall":
                    x, y = c.pos[:2] - plate.pos[:2]
                    tangential = abs(x * frame[0, 1] - y * frame[0, 0]) / np.hypot(x, y)
                    if tangential > 0.5:
                        row[9] += f[0]
    if d.warning.number.any() or not np.isclose(d.time, DURATION_MS / 1000, atol=1e-12, rtol=0):
        raise ArithmeticError("Invalid solver state or incomplete trace")
    poses[:, :3] -= plate.pos
    return poses, forces, velocities


def outcome(depth, normal, ticks_ms):
    """Separate a bounded, supported stop from unfinished or transient motion."""
    crossed = np.flatnonzero(depth >= GATE_MM)
    if len(crossed):
        label = "entered" if depth[-1] >= GATE_MM else "returned"
        return label, float(crossed[0] / ticks_ms)
    # Four milliseconds with the tip moving at most 20 µm axially and
    # a normal load on at least 90 percent of the tail samples.
    tail = TAIL_MS * ticks_ms
    supported = np.mean(normal[-tail:] > LOAD_N) >= SUPPORT_FRACTION
    stopped = np.ptp(depth[-tail - 1 :]) <= STOP_MM
    return ("supported" if supported and stopped else "unresolved"), None


def metrics(poses, forces, velocities, *, step_us, predicted, span_mm, mass_kg, ipos_m, inertia):
    """Test the signed contact wrench against linear and angular momentum at the COM."""
    ticks_ms = round(1000 / step_us)
    dt = step_us * 1e-6
    n = DURATION_MS * ticks_ms
    if poses.shape != (n + 1, 7) or forces.shape != (n, 10) or velocities.shape != (n + 1, 6):
        raise ValueError("Incomplete trace")
    if not all(np.isfinite(x).all() for x in (poses, forces, velocities)):
        raise ValueError("Non-finite trace")
    if velocities[0].any():
        raise ValueError("Expected zero initial velocity")
    rot = Rotation.from_quat(np.roll(poses[:, 3:], -1, axis=1))
    axis = rot.as_matrix()[:, :, 2]
    tip = poses[:, :3] * 1e3 - axis * span_mm
    depth = -tip[:, 2]
    if depth.max() >= 5.5:
        raise ValueError("Insufficient separation from the female helix")
    # Verify the entire ballistic portion, including the pre-integrated first touch.
    count, normal, overlap = forces[:, :3].T
    if np.any(count < 0) or np.any(forces[count == 0, 1:]) or np.any(normal < -1e-10):
        raise ValueError("Invalid contact witness")
    touched = np.flatnonzero(count)
    first = int(touched[0]) if len(touched) else None
    k = np.arange(n + 1)
    free = -HEIGHT_MM + 0.5 * 9810 * dt**2 * k * (k + 1)
    end = n if first is None else first
    np.testing.assert_allclose(depth[: end + 1], free[: end + 1], rtol=0, atol=1e-8)
    np.testing.assert_allclose(tip[: end + 1, :2] - tip[0, :2], 0, atol=1e-8)
    np.testing.assert_allclose(axis[: end + 1] - axis[0], 0, atol=1e-10)
    if first is None:
        if predicted is not None and predicted < free[-2] - 1e-5:
            raise ValueError("Geometric touch missing from solver")
    elif not first or predicted is None or not free[first - 1] - 1e-5 <= predicted <= free[first] + 1e-5:
        raise ValueError(f"First touch disagrees with clipped mesh at step {first}, {predicted=}")
    # Neither a stationary plate nor gravity can supply energy beyond the fall
    # in COM potential. Report any surplus even when net momentum balances.
    omega = velocities[:, 3:]
    velocity = velocities[:, :3] + rot.apply(np.cross(omega, ipos_m))
    height = poses[:, 2] + rot.apply(ipos_m)[:, 2]
    kinetic = 0.5 * (mass_kg * np.sum(velocity**2, axis=1) + np.sum((omega @ inertia) * omega, axis=1))
    energy = kinetic + mass_kg * 9.81 * (height - height[0])
    impulse = dt * forces[:, 3:6].sum(axis=0)
    residual = np.linalg.norm(mass_kg * (velocity[-1] + [0, 0, 9.81 * n * dt]) - impulse)
    rotation = rot[-1].apply(np.asarray(inertia) @ omega[-1])
    angular_error = np.linalg.norm(rotation - dt * forces[:, 6:9].sum(axis=0))
    weight_impulse = mass_kg * 9.81 * n * dt
    if residual > 0.01 * weight_impulse or angular_error > 0.01 * weight_impulse * 0.0015:
        raise ArithmeticError("Contact wrench fails the screw momentum check")
    mean = np.convolve(normal, np.ones(ticks_ms) / ticks_ms, "valid")
    status, gate = outcome(depth, normal, ticks_ms)
    tail = TAIL_MS * ticks_ms
    swing = np.degrees(np.arccos(np.clip(axis[-1] @ axis[-tail - 1], -1, 1)))
    return {
        "status": status,
        "gate_ms": gate,
        "touch_ms": None if first is None else first / ticks_ms,
        "touch_mm": None if first is None else round(float(depth[first]), 7),
        "end_mm": round(float(depth[-1]), 6),
        "end_radial_um": round(float(np.linalg.norm(tip[-1, :2]) * 1000), 4),
        "end_tilt_deg": round(float(np.degrees(np.arccos(np.clip(axis[-1, 2], -1, 1)))), 6),
        "loaded_ms": float(np.count_nonzero(normal > LOAD_N) / ticks_ms),
        "tail_axial_um": round(float(np.ptp(depth[-tail - 1 :]) * 1000), 5),
        "tail_swing_deg": round(float(swing), 5),
        "tail_loaded_ms": float(np.count_nonzero(normal[-tail:] > LOAD_N) / ticks_ms),
        "normal_peak_N": round(float(normal.max()), 7),
        "normal_1ms_N": round(float(mean.max()), 7),
        "net_at_normal_peak_N": round(float(np.linalg.norm(forces[normal.argmax(), 3:6])), 7),
        "tangential_normal_peak_N": round(float(forces[:, 9].max()), 7),
        "energy_excess_uJ": round(float(energy.max() * 1e6), 8),
        "impulse_z_uNs": round(float(impulse[2] * 1e6), 6),
        "momentum_error_uNs": round(float(residual * 1e6), 8),
        "angular_error_nNms": round(float(angular_error * 1e9), 8),
        "overlap_um": round(float(overlap.max() * 1e6), 5),
    }


def specimen(key, *, original=False):
    from fastener.guide import ALLOW, certify, compile_bore, standard
    from fastener.pocket import construct, design
    from fastener.sensing import state

    m, d = compile_bore(key, original=original)
    ref = compile_bore("nominal", original=True)[0] if original else standard()
    proof = certify(m, ref, ALLOW[key])
    for field in dir(m.opt):
        if not field.startswith("_"):
            np.testing.assert_array_equal(getattr(m.opt, field), getattr(ref.opt, field), err_msg=field)
    if m.opt.integrator != mj.mjtIntegrator.mjINT_IMPLICITFAST:
        raise ValueError("The ballistic check assumes implicitfast")
    np.testing.assert_equal(m.opt.gravity, [0.0, 0.0, -9.81])
    np.testing.assert_equal(m.actuator_trnid[:, 0], np.arange(8))
    np.testing.assert_equal(m.jnt_qposadr[8:10], [8, 15])
    if m.body("screw").jntadr.item() != 8 or m.body_gravcomp[m.body("screw").id]:
        raise ValueError("Unexpected screw joint or gravity compensation")
    construct(design(SEED, "fixture"), (m, d))
    np.testing.assert_equal(m.body("fixture").quat, [1, 0, 0, 0])
    return m, d, state(d), gauge(m), proof


def properties(m, g):
    body = m.body("screw")
    axes = Rotation.from_quat(np.roll(body.iquat, -1)).as_matrix()
    return {
        "span_mm": g.span_mm,
        "mass_kg": body.mass.item(),
        "ipos_m": body.ipos.tolist(),
        "inertia": (axes @ np.diag(body.inertia) @ axes.T).tolist(),
    }


def study(out, verify, *, original=False, off_axis=False, skew=False):
    from fastener.guide import ALLOW, EXTENSION

    if off_axis and skew:
        raise ValueError("Use one orientation study per output")
    if not verify:
        out.mkdir(parents=True, exist_ok=False)
    index = out / "guide-entry.json"
    historical = verify and json.loads(index.read_text())["schema"] == "m3-guide-entry/1"
    if historical:
        if off_axis or skew:
            raise ValueError("Original traces contain no azimuth sweep")
        original = True
    planar = OFF_AXIS if off_axis else [(*case, 0) for case in CASES]
    cases = skew_cases() if skew else [(*case, None) for case in planar]
    rows = []
    reference = None
    digests = {}
    for key in ALLOW:
        m, d, initial, g, proof = specimen(key, original=original)
        props = properties(m, g)
        identity = {
            "initial_sha256": sha256(initial.tobytes()).hexdigest(),
            "major_mm": float(2 * np.linalg.norm(g.vertices[:, :2], axis=1).max()),
            "solver": {
                name: getattr(m.opt, name)
                for name in (
                    "integrator",
                    "solver",
                    "iterations",
                    "tolerance",
                    "ccd_iterations",
                    "ccd_tolerance",
                )
            },
            "contacts": {
                geom: {
                    name: getattr(m.geom(geom), name).tolist()
                    for name in ("friction", "solref", "solimp")
                }
                for geom in ("shank", "helix0", "wall0", "land1_0")
            },
            **props,
        }
        if reference is None:
            reference = identity
        if identity != reference:
            raise ValueError("Comparisons require identical setup and screw")
        file = out / f"{key}.npz"
        traces = {}
        digest = sha256()
        if verify:
            with np.load(file, allow_pickle=False) as archive:
                traces = {k: archive[k] for k in archive.files}
        for i, (*case, azimuth, bearing) in enumerate(cases):
            pose, predicted = release(g, case, azimuth, bearing)
            surface = "land" if case[0] == 5000 else "wall"
            for j, step_us in enumerate(STEPS_US):
                names = [f"{i}_{j}_{part}" for part in ("poses", "forces", "velocity")]
                if verify:
                    trace = tuple(traces.pop(k) for k in names)
                else:
                    trace = trial(m, d, initial, pose, step_us, surface)
                    traces.update(zip(names, trace))
                for array in trace:
                    digest.update(np.asarray(array, dtype="<f8").tobytes())
                np.testing.assert_allclose(trace[0][0], pose, rtol=0, atol=1e-12)
                readings = metrics(*trace, step_us=step_us, predicted=predicted, **props)
                rows.append(
                    {
                        "variant": key,
                        "radial_um": proof["radial_um"],
                        "diameter_mm": proof["diameter_mm"],
                        "offset_um": case[0],
                        "tilt_deg": case[1],
                        "phase_deg": case[2],
                        **({"azimuth_deg": azimuth} if off_axis or skew else {}),
                        **({"tilt_azimuth_deg": bearing} if skew else {}),
                        "step_us": step_us,
                        "surface": surface,
                        "prediction_mm": None if predicted is None else round(predicted, 7),
                        **readings,
                    }
                )
        digests[key] = digest.hexdigest()
        if verify:
            if traces:
                raise ValueError("Unexpected extra traces")
        else:
            np.savez_compressed(file, **traces)
        print(key, len(cases) * len(STEPS_US), "traces", flush=True)

    report = {
        "schema": "m3-guide-entry/1",
        "mujoco": mj.__version__,
        "fixture_seed": SEED,
        "duration_ms": DURATION_MS,
        "gate_mm": GATE_MM,
        "height_mm": HEIGHT_MM,
        "tail_ms": TAIL_MS,
        "load_N": LOAD_N,
        "support_fraction": SUPPORT_FRACTION,
        "stop_mm": STOP_MM,
        **reference,
        "trace_sha256": digests,
        "rows": rows,
    }
    if not historical:
        report.update(schema="m3-guide-entry/2", extension_um=0 if original else EXTENSION*1e6,
                      orientation="azimuth" if off_axis else "positive-x")
    if skew:
        report.update(orientation="skew", sampling_seed=SKEW_SEED)
    if verify:
        if json.loads(index.read_text()) != report:
            raise ValueError("Report disagrees with measured traces")
    else:
        index.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--verify", action="store_true", help="Recompute readings from saved traces")
    parser.add_argument("--original", action="store_true", help="Reproduce the original radial cuts and impedance")
    sweep = parser.add_mutually_exclusive_group()
    sweep.add_argument("--off-axis", action="store_true", help="Rotate both offset and tilt together")
    sweep.add_argument("--skew", action="store_true", help="Vary offset and tilt bearings independently")
    args = parser.parse_args()
    out = args.out.resolve()
    with milli_sim.session():
        study(out, args.verify, original=args.original, off_axis=args.off_axis, skew=args.skew)


if __name__ == "__main__":
    main()
