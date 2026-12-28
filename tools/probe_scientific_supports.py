"""Survey moving Scientific solids and the loads supporting them after reset.

This is a mechanical inventory, not a pass/fail score. A painted shell, a clipped
collision proxy or a guide exposing only its tip need not be a uniform solid.
"""

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.registry import ROBOTS

G, J = mj.mjtGeom, mj.mjtJoint


def axes(quat):
    mat = np.empty(9)
    mj.mju_quat2Mat(mat, quat)
    return mat.reshape(3, 3)


def envelope(m, i, offset, orientation):
    """Exact coordinate bounds of a primitive or its vertices in the body frame, in m."""
    kind = m.geom_type[i]
    size = m.geom_size[i]
    p = offset + orientation @ m.geom_pos[i]
    r = orientation @ axes(m.geom_quat[i])
    if kind == G.mjGEOM_MESH:
        mesh = m.geom_dataid[i]
        start = m.mesh_vertadr[mesh]
        vs = m.mesh_vert[start : start + m.mesh_vertnum[mesh]] @ r.T + p
        return vs.min(axis=0), vs.max(axis=0)
    if kind == G.mjGEOM_BOX:
        reach = abs(r) @ size
    elif kind == G.mjGEOM_CYLINDER:
        reach = size[0] * np.linalg.norm(r[:, :2], axis=1) + abs(r[:, 2]) * size[1]
    elif kind == G.mjGEOM_CAPSULE:
        reach = size[0] + abs(r[:, 2]) * size[1]
    elif kind == G.mjGEOM_SPHERE:
        reach = np.repeat(size[0], 3)
    elif kind == G.mjGEOM_ELLIPSOID:
        reach = np.linalg.norm(r * size, axis=1)
    else:
        raise ValueError(f"unsupported moving primitive {G(kind)}")
    return p - reach, p + reach


def primitive(kind, size):
    """Principal moments per unit mass. MuJoCo stores box and cylinder half lengths."""
    kind = G(kind)
    s = np.asarray(size)
    if kind in (G.mjGEOM_BOX, G.mjGEOM_ELLIPSOID):
        return (s @ s - s**2) / (3 if kind == G.mjGEOM_BOX else 5)
    r, h = s[:2]
    if kind == G.mjGEOM_SPHERE:
        return np.repeat(0.4 * r * r, 3)
    if kind not in (G.mjGEOM_CAPSULE, G.mjGEOM_CYLINDER):
        raise ValueError(f"no primitive reference for {kind}")
    transverse = r * r / 4 + h * h / 3
    cylinder = np.array([transverse, transverse, r * r / 2])
    if kind == G.mjGEOM_CYLINDER:
        return cylinder
    fraction = h / (h + 2 * r / 3)
    # Hemisphere centroid measured from its flat face is 3r/8.
    ends = 0.4 * r * r + np.array([h * h + 0.75 * h * r, h * h + 0.75 * h * r, 0])
    return fraction * cylinder + (1 - fraction) * ends


def extent_test(lo, hi, com, inertia, mass, tol=2e-8):
    """A necessary, not sufficient, condition for nonnegative density within the bounds."""
    variance = (np.trace(inertia) * 0.5 - np.diag(inertia)) / mass
    if np.any((lo - com > tol) | (com - hi > tol)):
        return "centre_outside"
    # Since (X-lo)(X-hi) <= 0, Var(X) <= (E[X]-lo)(hi-E[X]).
    if np.any(variance > (hi - com + tol) * (com - lo + tol)):
        return "spread_outside"
    return "within_bounds"


def axial_moment(tensor, mass, center, axis, pivot):
    return float(axis @ tensor @ axis + mass * np.linalg.norm(np.cross(axis, center - pivot)) ** 2)


def body_row(m, i, attached):
    p = m.body_ipos[i]
    mass = float(m.body_mass[i])
    q = axes(m.body_iquat[i])
    inertia = (q * m.body_inertia[i]) @ q.T
    principal = m.body_inertia[i]
    joints = []
    for j in np.flatnonzero(m.jnt_bodyid == i):
        a = m.jnt_dofadr[j]
        joint = {
            "name": m.joint(j).name,
            "type": J(m.jnt_type[j]).name.removeprefix("mjJNT_").lower(),
            "stiffness": float(m.jnt_stiffness[j]),
            "damping": float(m.dof_damping[a]),
            "frictionloss": float(m.dof_frictionloss[a]),
            "armature": float(m.dof_armature[a]),
        }
        joints.append(joint)
    geoms = np.flatnonzero(np.isin(m.geom_bodyid, [i, *attached]))
    row = {
        "name": m.body(i).name,
        "parent": m.body(m.body_parentid[i]).name,
        "mass_g": mass * 1000,
        "gravity_compensation": float(m.body_gravcomp[i]),
        "com_mm": (p * 1000).tolist(),
        "inertia_kg_m2": inertia.tolist(),
        "admissible_tensor": bool(
            mass > 0 and np.all(principal > 0) and 2 * max(principal) <= sum(principal) + 1e-18
        ),
        "joints": joints,
        "geoms": len(geoms),
        "massless_attachments": [m.body(j).name for j in attached],
        "contact_geoms": int(np.count_nonzero(m.geom_contype[geoms] | m.geom_conaffinity[geoms])),
        "extent": "no_geometry",
        "reference": "no_geometry",
    }
    if not len(geoms) or not mass:
        return row
    transforms = {i: (np.zeros(3), np.eye(3))}
    for child in attached:
        position, r = transforms[m.body_parentid[child]]
        transforms[child] = (position + r @ m.body_pos[child], r @ axes(m.body_quat[child]))
    limits = np.array([envelope(m, g, *transforms[m.geom_bodyid[g]]) for g in geoms])
    lo, hi = limits[:, 0].min(axis=0), limits[:, 1].max(axis=0)
    row["bounds_mm"] = (np.stack([lo, hi]) * 1000).tolist()
    row["extent"] = extent_test(lo, hi, p, inertia, mass)
    g = geoms[0]
    if attached or len(geoms) > 1 or m.geom_type[g] == G.mjGEOM_MESH:
        row["reference"] = "composite_or_mesh"
        return row
    r = axes(m.geom_quat[g])
    expected = mass * (r * primitive(m.geom_type[g], m.geom_size[g])) @ r.T
    centre = float(np.linalg.norm(p - m.geom_pos[g]))
    error = float(np.linalg.norm(inertia - expected) / np.linalg.norm(expected))
    row.update(
        {
            "primitive": G(m.geom_type[g]).name.removeprefix("mjGEOM_").lower(),
            "geom": m.geom(g).name,
            "offset_mm": centre * 1000,
            "relative_tensor_error": error,
            "reference": "uniform_match" if centre < 2e-8 and error < 1e-6 else "uniform_differs",
        }
    )
    for entry in joints:
        if entry["type"] == "hinge":
            j = m.joint(entry["name"]).id
            axis = m.jnt_axis[j]
            pivot = m.jnt_pos[j]

            entry["body_kg_m2"] = axial_moment(inertia, mass, p, axis, pivot)
            entry["uniform_kg_m2"] = axial_moment(expected, mass, m.geom_pos[g], axis, pivot)
    return row


def reactions(m, d, members):
    """Net wrench from external contacts, retaining tangential as well as normal forces."""
    forces = defaultdict(lambda: np.zeros(3))
    torques = np.zeros(3)
    origin = d.subtree_com[members[0]]
    inside = set(members)
    vec = np.empty(6)
    for j, c in enumerate(d.contact):
        a, b = c.geom
        if (m.geom_bodyid[a] in inside) == (m.geom_bodyid[b] in inside):
            continue
        mj.mj_contactForce(m, d, j, vec)
        if not vec.any():
            continue
        sign = 1 if m.geom_bodyid[b] in inside else -1
        sender = a if sign == 1 else b
        frame = sign * c.frame.reshape(3, 3).T
        force = frame @ vec[:3]
        receiver = b if sign == 1 else a
        src = m.geom(sender).name or f"geom-{sender}"
        dst = m.geom(receiver).name or f"geom-{receiver}"
        forces[f"{src} -> {dst}"] += force
        torques += frame @ vec[3:] + np.cross(c.pos - origin, force)
    return forces, torques


def tethers(m, d, members):
    """External spring-damper force for the straight, two-site leads on S14/S16/S18."""
    forces = {}
    torque = np.zeros(3)
    origin = d.subtree_com[members[0]]
    jac = np.empty((3, m.nv))
    for i in range(m.ntendon):
        k = m.tendon_adr[i]
        if m.tendon_num[i] != 2 or not np.all(m.wrap_type[k : k + 2] == mj.mjtWrap.mjWRAP_SITE):
            continue
        a, b = m.wrap_objid[k : k + 2]
        if (m.site_bodyid[a] in members) == (m.site_bodyid[b] in members):
            continue
        if m.site_bodyid[a] not in members:
            a, b = b, a
        line = d.site_xpos[b] - d.site_xpos[a]
        length = np.linalg.norm(line)
        direction = line / length
        mj.mj_jacSite(m, d, jac, None, a)
        velocity = -jac @ d.qvel
        mj.mj_jacSite(m, d, jac, None, b)
        velocity += jac @ d.qvel
        extension = length - np.clip(length, *m.tendon_lengthspring[i])
        force = direction * (
            m.tendon_stiffness[i] * extension + m.tendon_damping[i] * (direction @ velocity)
        )
        forces[m.tendon(i).name] = force
        torque += np.cross(d.site_xpos[a] - origin, force)
    return forces, torque


def support(m, d, members):
    """Infer all noncontact support at one reset state by Newton-Euler balance."""
    root = members[0]
    free = any(m.jnt_type[j] == J.mjJNT_FREE for j in np.flatnonzero(m.jnt_bodyid == root))
    forces, torques = reactions(m, d, members)
    cables, tether_moment = tethers(m, d, members)
    required = np.zeros(3)
    moments = np.zeros(3)
    origin = d.subtree_com[root]
    jp, jr, dp, dr = np.empty((4, 3, m.nv))
    for i in members:
        p = d.xipos[i]
        mj.mj_jac(m, d, jp, jr, p, i)
        mj.mj_jacDot(m, d, dp, dr, p, i)
        acc = jp @ d.qacc + dp @ d.qvel
        omega = jr @ d.qvel
        alpha = jr @ d.qacc + dr @ d.qvel
        gravity = m.opt.gravity * (1 - m.body_gravcomp[i])
        linear = m.body_mass[i] * (acc - gravity) - d.xfrc_applied[i, :3]
        r = d.ximat[i].reshape(3, 3)
        inertia = (r * m.body_inertia[i]) @ r.T
        required += linear
        moments += (
            np.cross(p - origin, linear)
            + inertia @ alpha
            + np.cross(omega, inertia @ omega)
            - d.xfrc_applied[i, 3:]
        )
    total = sum(forces.values(), np.zeros(3))
    return {
        "root": m.body(root).name,
        "mount": "free" if free else "guided",
        "mass_g": float(m.body_subtreemass[root] * 1000),
        "weight_N": float(-m.opt.gravity[2] * m.body_subtreemass[root]),
        "compensated_N": float(
            -m.opt.gravity[2] * (m.body_gravcomp[members] @ m.body_mass[members])
        ),
        "contact_N": total.tolist(),
        "from_N": {k: v.tolist() for k, v in forces.items()},
        "tethers_N": {k: v.tolist() for k, v in cables.items()},
        "other_N": (required - total - sum(cables.values(), np.zeros(3))).tolist(),
        "other_Nm": (moments - torques - tether_moment).tolist(),
    }


def survey(cell, seed):
    _, b = build(cell, seed, None, full=False, robot=ROBOTS[cell], spatial=False, paired=False)
    m, d = b.m, b.d
    robots = {m.body_rootid[a.link] for a in b.arms}
    roots = {}
    assemblies = defaultdict(list)
    solids = []
    attached = defaultdict(list)
    for i in range(1, m.nbody):
        if m.body_rootid[i] in robots or m.body_weldid[i] == 0:
            continue
        root = roots.get(m.body_parentid[i], i)
        roots[i] = root
        assemblies[root].append(i)
        if not m.body_mass[i] and not m.body_jntnum[i]:
            attached[m.body_weldid[i]].append(i)
    for i, root in roots.items():
        if m.body_mass[i] or m.body_jntnum[i]:
            solids.append(dict(assembly=m.body(root).name, **body_row(m, i, attached[i])))
    return {
        "cell": cell,
        "seed": seed,
        "model": b.identity["compiled"],
        "settled_s": float(d.time),
        "bodies": solids,
        "supports": [support(m, d, g) for g in assemblies.values()],
    }


def summary(rows):
    bodies = [b for row in rows for b in row["bodies"]]
    supports = [s for row in rows for s in row["supports"]]
    free = [s for s in supports if s["mount"] == "free"]
    return {
        "cells": len(rows),
        "bodies": len(bodies),
        "admissible": sum(b["admissible_tensor"] for b in bodies),
        "reference": dict(Counter(b["reference"] for b in bodies)),
        "extent": dict(Counter(b["extent"] for b in bodies)),
        "assemblies": len(supports),
        "free": len(free),
        "free_peak_unaccounted_N": float(
            max((np.linalg.norm(s["other_N"]) for s in free), default=0)
        ),
        "free_peak_unaccounted_Nm": float(
            max((np.linalg.norm(s["other_Nm"]) for s in free), default=0)
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--cells", choices=sorted(ROBOTS), nargs="+")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.out and args.out.exists():
        raise FileExistsError(args.out)
    rows = [survey(cell, args.seed) for cell in (args.cells or sorted(ROBOTS))]
    report = {"summary": summary(rows), "cells": rows}
    if args.out:
        args.out.parent.mkdir(exist_ok=True, parents=True)
        with args.out.open("x") as file:
            print(json.dumps(report, indent=2, allow_nan=False), file=file)
        print(json.dumps(report["summary"], indent=2))
    else:
        print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
