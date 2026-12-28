"""Re-solve measured M3 poses with original and extended guide walls. No integration or scoring."""

import argparse
import json
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

import milli_sim

# full-02/bore_030.npz, case 11 (+80 µm, −2°, 0°), step 3 (15.625 µs).
# The digest covers all positions, all force records and all velocities in that order.
SOURCE = "1c1f8af131390f5d47ea11c36b0d359a284ef4d38a87c8ad5e1818f80710b8fc"
DT = 15.625e-6
START = [-0.0004155728531755054, 0, 0.014391349743671157, 0.9998476951563913, 0, -0.01745240643728351, 0]
# Step, plate-relative position and wxyz, linear and local angular velocity,
# then measured count, normal sum, tangential-normal sum, net world force xyz (N).
# fmt: off
FRAMES = (
    (1942,
     [-0.0009870783277547424, 3.0908977904919865e-8, 0.012792836980801282,
      0.9993417790597455, 0.00043080267826733096, -0.03626869918126364, -0.0006359987833398613],
     [-0.030532089862638112, -0.0004285268102546055, -0.13189375632472658,
      -0.2794999157705168, -2.9789417039577155, -0.08234234802401932],
     [15, 1.5262007189433318, 0.5093892896603043,
      0.035530799546930364, -0.04488936873955984, 0.7925989903972689]),
    (1961,
     [-0.0009935449015450737, 8.070446823327249e-8, 0.012772575397617988,
      0.9993302794270786, 0.00033932102248223077, -0.036582418680349664, -0.0007772547436446355],
     [-0.005333820032604456, 0.01809291862358302, -0.027843319863473544,
      -2.590692563442852, -0.6420613585274397, -5.062394495514539],
     [50, 84.30564565127531, 48.99235618591807,
      0.23412093105614706, 0.3003347165432819, 0.2798729880834576]),
    (1992,
     [-0.0009755944185941834, 0.000038538906735594014, 0.012772366211161325,
      0.9993442950133654, -0.0012849363402583946, -0.03618448645816252, 0.00010909904161952679],
     [0.07809503223837444, 0.14372693389612468, 0.012172959557559277,
      -10.886660862357502, 4.356715251536838, 11.145536597510592],
     [47, 101.0983735845493, 25.10833058359022,
      0.1983123813540682, 0.22565197083419963, 0.03315742110299702]),
    (1997,
     [-0.000968774437486053, 0.00005054833731475694, 0.012773371594057267,
      0.9993507873538306, -0.0017565814240747915, -0.03598146142988455, 0.0005026632567006671],
     [0.09309443086267066, 0.1599619359267958, 0.013240889786132342,
      -12.208399774328095, 5.7157353147372385, 10.100251110131198],
     [47, 100.8542052401114, 21.659695240930997,
      0.30012316184612997, 0.1499841052542651, 0.009044999281685673]),
    (2023,
     [-0.0009143625315838899, 0.00012420474751104194, 0.012778461172010355,
      0.9994073084693017, -0.004665707067008835, -0.0340661135712246, 0.0016621858692849594],
     [0.15049238313890753, 0.1896749634124564, 0.011065335623569227,
      -14.829151929077758, 11.080193770733112, 4.075989711960167],
     [35, 62.90757889260207, 10.568018064829822,
      -0.011509599375044824, -0.008552139958564464, 0.0016359961576665194]),
)
# fmt: on


def records(source=None, full=False):
    if source is None:
        if full:
            raise ValueError("The full contact interval requires the original bore_030.npz")
        return FRAMES
    with np.load(source, allow_pickle=False) as archive:
        q, force, v = (archive[f"11_3_{field}"] for field in ("poses", "forces", "velocity"))
    digest = sha256()
    for values in (q, force, v):
        digest.update(np.asarray(values, dtype="<f8").tobytes())
    if digest.hexdigest() != SOURCE or (q.shape, force.shape, v.shape) != (
        (2049, 7),
        (2048, 10),
        (2049, 6),
    ):
        raise ValueError("Expected the archived original M3 trajectory")
    np.testing.assert_array_equal(q[0], START)
    for k, pose, velocity, readings in FRAMES:
        np.testing.assert_array_equal(q[k], pose)
        np.testing.assert_array_equal(v[k], velocity)
        np.testing.assert_array_equal(force[k, [0, 1, 9, 3, 4, 5]], readings)
    steps = np.flatnonzero(force[:, 9] > 0.001) if full else [r[0] for r in FRAMES]
    return [(int(k), q[k], v[k], force[k, [0, 1, 9, 3, 4, 5]]) for k in steps]


def shared_face(m, first, second):
    """Fit a finite quadrilateral to the shared vertices of the two original convex hulls."""
    from fastener.capture import geom_mesh

    a, b = (geom_mesh(m, m.geom(name).id)[0] * 1e-3 for name in (first, second))
    i, j = np.nonzero(np.linalg.norm(a[:, None] - b, axis=2) < 1e-9)
    if len(np.unique(i)) != 4 or len(np.unique(j)) != 4 or len(i) != 4:
        raise ValueError("Expected four coincident vertex pairs")
    points = (a[i] + b[j]) / 2
    center = points.mean(axis=0)
    _, _, basis = np.linalg.svd(points - center, full_matrices=False)
    normal = basis[2]
    if normal @ (b.mean(axis=0) - a.mean(axis=0)) < 0:
        normal = -normal
    outline = ConvexHull((points - center) @ basis[:2].T).equations

    def measure(point, direction):
        # Signed distance to the plane, largest half-plane violation of the
        # projected point in the quadrilateral, and signed normal alignment.
        offset = point - center
        margins = outline[:, :2] @ (basis[:2] @ offset) + outline[:, 2]
        return float(offset @ normal * 1e6), float(margins.max() * 1e6), float(direction @ normal)

    return measure


def energy_uJ(m, pose, velocity):
    """Mechanical energy of the archived screw relative to the stationary release."""
    screw = m.body("screw")
    start = Rotation.from_quat(np.roll(START[3:], -1))
    rot = Rotation.from_quat(np.roll(pose[3:], -1))
    principal = Rotation.from_quat(np.roll(screw.iquat, -1))
    omega = principal.inv().apply(velocity[3:])
    linear = velocity[:3] + rot.apply(np.cross(velocity[3:], screw.ipos))
    height = pose[2] - START[2] + (rot.apply(screw.ipos) - start.apply(screw.ipos))[2]
    kinetic = 0.5 * (screw.mass.item() * (linear @ linear) + screw.inertia @ (omega**2))
    return float((kinetic + screw.mass.item() * 9.81 * height) * 1e6)


def solve(m, d, initial, record, faces, *, reference):
    from fastener.sensing import load

    k, pose, velocity, measured = record
    mj.mj_resetData(m, d)
    load(d, initial)
    fixture = m.body("fixture")
    d.qpos[8:15] = pose
    d.qpos[8:11] += fixture.pos
    d.qvel[8:14] = velocity
    d.qacc_warmstart[:] = 0
    mj.mj_forward(m, d)
    if d.warning.number.any() or d.time != 0:
        raise ArithmeticError("Expected one valid instantaneous solve")
    screw = d.body("screw")
    rotation = screw.xmat.reshape(3, 3)
    omega = rotation @ np.asarray(velocity[3:])
    total = tangent = power = 0.0
    net = np.zeros(3)
    count = 0
    contact_d0 = set()
    matches = []
    for j, contact in enumerate(d.contact):
        a, b = contact.geom
        if m.geom_bodyid[a] == screw.id:
            wall, tooth, sign = b, a, -1
        elif m.geom_bodyid[b] == screw.id:
            wall, tooth, sign = a, b, 1
        else:
            continue
        wall, tooth = m.geom(wall).name, m.geom(tooth).name
        if not wall.startswith("wall"):
            raise ValueError(f"Unrelated screw contact at {k} with {wall}")
        count += 1
        if contact.efc_address < 0:
            continue
        contact_d0.add(float(contact.solimp[0]))
        wrench = np.zeros(6)
        mj.mj_contactForce(m, d, j, wrench)
        frame = sign * contact.frame.reshape(3, 3)
        normal = frame[0]
        force = wrench[:3] @ frame
        net += force
        total += wrench[0]
        point_v = velocity[:3] + np.cross(omega, contact.pos - screw.xpos)
        power += force @ point_v + (wrench[3:] @ frame) @ omega
        x, y = contact.pos[:2] - fixture.pos[:2]
        if abs(x * normal[1] - y * normal[0]) <= 0.5 * np.hypot(x, y):
            continue
        tangent += wrench[0]
        if wall not in ("wall25", "wall26") or tooth not in ("helix114", "helix115"):
            continue
        # Contact position is the midpoint of the two surface witnesses.
        delta = 0.5 * contact.dist * normal
        wall_p = contact.pos - delta - fixture.pos
        tooth_p = rotation.T @ (contact.pos + delta - screw.xpos)
        matches.append(
            {
                "wall": wall,
                "tooth": tooth,
                "normal_N": float(wrench[0]),
                "normal_R": float(d.efc_R[contact.efc_address]),
                "overlap_um": float(-contact.dist * 1e6),
                "wall_face": faces[0](wall_p, normal),
                "tooth_face": faces[1](tooth_p, rotation.T @ normal),
            }
        )
    # Virtual power from all reconstructed contact forces and torques should
    # agree with the independent free-joint generalized constraint force.
    np.testing.assert_allclose(power, d.qfrc_constraint[8:14] @ velocity, atol=1e-9)
    if reference:
        np.testing.assert_allclose([count, total, tangent, *net], measured, rtol=1e-5, atol=1e-5)
    return {
        "contacts": count,
        "mixed_d0": sorted(contact_d0),
        "normal_N": float(total),
        "tangential_normal_N": float(tangent),
        "resultant_N": float(np.linalg.norm(net)),
        "contact_power_W": float(power),
        "cut_witnesses": matches,
    }


def check_changes(old, current, ids):
    """Only the upper guide hulls and their shallow impedance may differ."""
    from fastener.capture import geom_mesh

    np.testing.assert_array_equal(old.opt.gravity, [0.0, 0.0, -9.81])
    for attr in (
        "body_mass",
        "body_ipos",
        "body_inertia",
        "body_iquat",
        "geom_friction",
        "geom_solref",
        "geom_condim",
        "geom_dataid",
        "geom_priority",
        "geom_solmix",
        "geom_margin",
    ):
        np.testing.assert_array_equal(getattr(old, attr), getattr(current, attr))
    for field in (
        "integrator",
        "gravity",
        "iterations",
        "solver",
        "tolerance",
        "ccd_tolerance",
        "ccd_iterations",
        "impratio",
        "disableflags",
    ):
        np.testing.assert_array_equal(getattr(old.opt, field), getattr(current.opt, field))
    keep = np.ones(old.ngeom, dtype=bool)
    keep[ids] = False
    for field in ("geom_pos", "geom_quat", "geom_size"):
        np.testing.assert_array_equal(getattr(old, field)[keep], getattr(current, field)[keep])
    wedge = old.geom_dataid[ids[0]]
    vertices = np.ones(old.nmeshvert, dtype=bool)
    start = old.mesh_vertadr[wedge]
    vertices[start : start + old.mesh_vertnum[wedge]] = False
    np.testing.assert_array_equal(old.mesh_vert[vertices], current.mesh_vert[vertices])
    expected = old.geom_solimp.copy()
    expected[ids, 0] = current.geom_solimp[ids[0], 0]
    np.testing.assert_array_equal(current.geom_solimp, expected)

    def half_width(model):
        widths = []
        for k, wall in enumerate(ids):
            points, _ = geom_mesh(model, wall)
            theta = 2 * np.pi * k / len(ids)
            c, s = np.cos(theta), np.sin(theta)
            inside = np.isclose(points[:, :2] @ [c, s], 1.53, rtol=0, atol=2e-6)
            if inside.sum() != 4:
                raise ValueError(f"Missing M3 opening at wall {k}")
            widths.extend(np.abs(points[inside, :2] @ [-s, c]) * 1000)
        np.testing.assert_allclose(widths, widths[0], atol=0.001, rtol=0)
        return float(np.mean(widths))

    return float(half_width(current) - half_width(old))


def compare(source=None, full=False):
    from fastener.guide import compile_bore
    from fastener.pocket import construct, design
    from fastener.sensing import state

    selected = records(source, full)
    old, a = compile_bore("bore_030", original=True)
    current, b = compile_bore("bore_030")
    faces = shared_face(old, "wall25", "wall26"), shared_face(old, "helix114", "helix115")
    ids = [old.geom(f"wall{i}").id for i in range(64)]
    extension = check_changes(old, current, ids)
    low, high = current.geom_solimp[ids[0], 0], old.geom_solimp[ids[0], 0]
    report = [
        {"step": record[0], "archived_energy_uJ": energy_uJ(old, record[1], record[2])}
        for record in selected
    ]
    summary = {}
    for original, model, data in ((True, old, a), (False, current, b)):
        construct(design(36700, "fixture"), (model, data))
        model.opt.timestep = DT
        initial = state(data)
        for use_old, impedance in ((True, high), (False, low)):
            label = {
                (True, True): "original",
                (False, True): "geometry_only",
                (True, False): "impedance_only",
                (False, False): "current",
            }[original, use_old]
            model.geom_solimp[ids, 0] = impedance
            for row, record in zip(report, selected):
                row[label] = solve(model, data, initial, record, faces, reference=original and use_old)
            summary[label] = {
                "normal_peak_N": max(row[label]["normal_N"] for row in report),
                "tangential_normal_peak_N": max(row[label]["tangential_normal_N"] for row in report),
                "above_1mN": sum(row[label]["tangential_normal_N"] > 0.001 for row in report),
            }
    return {
        "source_trajectory_sha256": SOURCE,
        "mujoco": mj.__version__,
        "edge_extension_um": extension,
        "step_us": DT * 1e6,
        "old_d0": float(high),
        "current_d0": float(low),
        "frames": len(report),
        "summary": summary,
        "rows": report,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="Original full-02/bore_030.npz")
    parser.add_argument(
        "--full", action="store_true", help="All historical frames above 1 mN near-tangential"
    )
    args = parser.parse_args()
    if args.full and not args.archive:
        parser.error("--full requires --archive")
    path = args.archive.resolve() if args.archive else None
    with milli_sim.session():
        report = compare(path, args.full)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
