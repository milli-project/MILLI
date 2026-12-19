"""Separate interference test against the evaluated, extra Cycles surfaces.

Includes cable sleeves, brackets, guard rail inserts, cases, working papers and fasteners,
but not fonts, light sources, distant walls or shader effects. The original physics and
rendered-workpiece checks remain separate. Fixed bolts/risers are recorded as fixed joints.
"""

from pathlib import Path
import json
from hashlib import sha256
import argparse
import numpy as np
from types import SimpleNamespace
import mujoco as mj
from engine.milli_living.mesh_audit import audit_meshes, _closed
from .skin import reopen
from .benchtest import dump


def catalog(path, m, d, meta):
    with np.load(path / "installed.npz") as f:
        vertices = f["vertex"]
        triangles = f["face"]
        v0 = f["v0"]
        f0 = f["f0"]
    surfaces = []
    open_mesh = []
    fixed = {}
    for i, (assembly, label, owner) in enumerate(meta["labels"]):
        v = vertices[v0[i] : v0[i + 1]]
        t = triangles[f0[i] : f0[i + 1]]
        body = int(m.geom_bodyid[owner]) if owner >= 0 else 0
        name = m.body(body).name
        if body:
            v = (v - d.xpos[body] * 1.0e3) @ d.xmat[body].reshape(3, 3)
        part = f"{assembly}/{label}@{i}"
        # As in skin.py only coincident model seams are merged, to 1e-6 millimetre.
        _, which, indices = np.unique(v.round(6), axis=0, return_index=True, return_inverse=True)
        t = indices[t]
        v = v[which]
        t = t[(t[:, 0] != t[:, 1]) & (t[:, 0] != t[:, 2]) & (t[:, 1] != t[:, 2])]
        if not len(t):
            continue
        if not _closed(t, len(v)):
            open_mesh.append(part)
        if not m.body_weldid[body]:
            fixed[name + "/" + part] = assembly
        surfaces.append(SimpleNamespace(body=name, label=part, vertices=v, faces=t))
    return surfaces, open_mesh, fixed


def check(trial, draw, hz, limit):
    b, ep = reopen(trial)
    meta = json.loads((draw / "installed.json").read_text())
    if meta["state"] != ep["state_hash"]:
        raise ValueError("drawing not registered to this episode")
    mj.mj_forward(b.m, b.d)
    surfaces, opened, fixed = catalog(draw, b.m, b.d, meta)
    if 2000 % hz:
        raise ValueError(hz)
    with np.load(trial / "dense.npz") as a:
        states = a["q"][:: 2000 // hz]
    print(
        ep["key"], len(surfaces), "decorative meshes", len(opened), "open", len(states), flush=True
    )
    station = SimpleNamespace(kit=SimpleNamespace(surfaces=surfaces))
    result = audit_meshes(b.m, station, b.arms, states, hz, limit)
    # These are contacts inside a static camera/robot foot assembly. Keep them all.
    # No exemptions for a moving link or the actual workpieces, even if welded.
    attached = []
    review = []
    for row in result["hits"]:
        if row["source"] == "cad" and all(row["fixed"]) and fixed.get(row["pair"][1]) == "mount":
            attached.append(row)
        elif row["violation"]:
            review.append(row)
    data = dict(
        source={
            n: sha256((draw / n).read_bytes()).hexdigest()
            for n in ("installed.json", "installed.npz")
        },
        physics=ep["identity"]["compiled"],
        state=ep["state_hash"],
        hz=hz,
        limit_mm=limit,
        valid=not review,
        frames=len(states),
        extra_surfaces=len(surfaces),
        open_surfaces=opened,
        inside_fixed_mount=attached,
        violations=review,
        hits=result["hits"],
    )
    dump(draw / f"installed-audit-{hz}.json", data)
    print(
        ep["key"],
        "valid",
        not review,
        "fixed assembly",
        len(attached),
        "issues",
        len(review),
        flush=True,
    )
    for q in review[:20]:
        print(q["pair"], q["frame"], q["depth_mm"], q["crossing"], flush=True)
    return data


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("trial", type=Path)
    p.add_argument("drawing", type=Path)
    p.add_argument("--hz", type=int, default=50)
    p.add_argument("--limit", type=float, default=0.10)
    a = p.parse_args()
    if not check(a.trial, a.drawing, a.hz, a.limit)["valid"]:
        raise SystemExit(1)
