"""Check active collision primitives in each welded assembly, ignoring render-only skins.

Compare the physical shapes in world coordinates, so a 180 degree axis flip, swapped
box axes or a different fixed parent cannot hide a duplicate. Check full containment
inside box guards analytically. Adjacent convex pieces may share faces and edges.
"""

from collections import defaultdict, Counter
import argparse
from pathlib import Path
from itertools import product
import numpy as np
import mujoco as mj
from .skin import label, reopen, rig_mask
from .benchtest import dump

G = mj.mjtGeom
CORNERS = np.array(list(product([-1, 1], repeat=3)))


def canonical(v):
    return tuple(map(tuple, np.unique(v.round(6), axis=0)))


def proxy(m, d, g):
    kind = G(int(m.geom_type[g]))
    axes = d.geom_xmat[g].reshape(3, 3)
    ctr = d.geom_xpos[g] * 1000
    size = m.geom_size[g] * 1000
    if kind == G.mjGEOM_BOX:
        shape = canonical(ctr + (CORNERS * size) @ axes.T)
    elif kind == G.mjGEOM_MESH:
        i = m.geom_dataid[g]
        start = m.mesh_vertadr[i]
        vertices = m.mesh_vert[start : start + m.mesh_vertnum[i]].astype(float) * 1000
        shape = canonical(ctr + vertices @ axes.T)
    elif kind in {G.mjGEOM_CAPSULE, G.mjGEOM_CYLINDER}:
        shape = (round(size[0], 6), canonical(ctr + np.outer([-size[1], size[1]], axes[:, 2])))
    elif kind == G.mjGEOM_SPHERE:
        shape = tuple(np.r_[ctr, size[0]].round(6))
    elif kind == G.mjGEOM_ELLIPSOID:
        shape = tuple(np.r_[ctr, ((axes * size**2) @ axes.T).ravel()].round(6))
    else:
        raise ValueError(f"Unsupported active primitive {kind}")
    return kind.name[7:], shape


def inside_boxes(m, d, parts):
    """Only return physical station parts completely covered by a guard on the same weld."""
    contained = []
    dim = m.geom_size[parts] * 1000
    xyz = d.geom_xpos[parts] * 1000
    R = d.geom_xmat[parts].reshape(-1, 3, 3)
    kind = m.geom_type[parts]
    rad = m.geom_rbound[parts] * 1000
    for j in np.flatnonzero(kind == int(G.mjGEOM_BOX)):
        c = np.abs((xyz - xyz[j]) @ R[j])
        for i in np.flatnonzero((c <= dim[j] + 1.0e-6).all(axis=1) & (rad <= rad[j] + 1.0e-6)):
            if i == j:
                continue
            align = np.abs(R[j].T @ R[i])
            if kind[i] == int(G.mjGEOM_BOX):
                h = align @ dim[i]
            elif kind[i] == int(G.mjGEOM_SPHERE):
                h = dim[i, 0]
            elif kind[i] == int(G.mjGEOM_CAPSULE):
                h = dim[i, 0] + align[:, 2] * dim[i, 1]
            elif kind[i] == int(G.mjGEOM_CYLINDER):
                h = np.linalg.norm(align[:, :2], axis=1) * dim[i, 0] + align[:, 2] * dim[i, 1]
            elif kind[i] == int(G.mjGEOM_ELLIPSOID):
                h = np.linalg.norm(align * dim[i], axis=1)
            else:
                continue
            if np.all(c[i] + h <= dim[j] + 1.0e-6):
                a, b = parts[i], parts[j]
                covered = all((x[a] & x[b]) == x[a] for x in (m.geom_contype, m.geom_conaffinity))
                contained.append(dict(part=label(m, a), box=label(m, b), mask_subset=bool(covered)))
    return contained


def analyze(m, d, scene):
    mj.mj_forward(m, d)
    active = np.flatnonzero((m.geom_contype | m.geom_conaffinity) != 0)
    robots = rig_mask(m, scene)
    welded = defaultdict(list)
    shapes = defaultdict(list)
    counts = Counter()
    for i in active:
        body = m.body_weldid[m.geom_bodyid[i]]
        key = proxy(m, d, i)
        shapes[body, key].append(label(m, i))
        if not robots[i]:
            welded[body].append(i)
        counts[("rig" if robots[i] else "station") + "/" + key[0]] += 1
    duplicate = [g for g in shapes.values() if len(g) > 1]
    enclosed = [x for p in welded.values() for x in inside_boxes(m, d, p)]
    return dict(
        active=int(len(active)),
        inactive=int(m.ngeom - len(active)),
        counts=counts,
        identical=duplicate,
        inside=enclosed,
    )


def check(path, report):
    b, ep = reopen(path)
    result = analyze(b.m, b.d, b.scene)
    result.update(identity=b.identity["compiled"], task=ep["key"])
    print(
        path,
        result["active"],
        result["identical"],
        result["inside"][:10],
        len(result["inside"]),
        flush=True,
    )
    dump(report / f"{ep['key']}-inventory.json", result)
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("report", type=Path)
    p.add_argument("paths", type=Path, nargs="+")
    a = p.parse_args()
    a.report.mkdir(parents=True, exist_ok=True)
    items = [check(t, a.report) for t in a.paths]
    if any(t["identical"] or any(i["mask_subset"] for i in t["inside"]) for t in items):
        raise SystemExit(1)
