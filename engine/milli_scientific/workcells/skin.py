"""Second, independent geometry pass over the actual visible shape inventory."""

from pathlib import Path
import argparse
from types import SimpleNamespace
import json
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from engine.milli_living.mesh_audit import _compiled, audit_meshes
from .benchtest import dump, setup
from .core import Trial


def visible(m, g):
    group = int(m.geom_group[g])
    mat = int(m.geom_matid[g])
    color = m.geom_rgba[g] if mat < 0 else m.mat_rgba[mat]
    return group <= 2 and color[3] > 0.001


def label(m, g):
    mesh = m.geom_dataid[g]
    return m.geom(g).name or ((m.mesh(mesh).name if mesh >= 0 else "geom") + f"-{g}")


def triangle_soup(m, g):
    kind = m.geom_type[g]
    if kind in (int(mj.mjtGeom.mjGEOM_BOX), int(mj.mjtGeom.mjGEOM_MESH)):
        return _compiled(m, g)
    import trimesh

    s = m.geom_size[g] * 1000
    if kind == int(mj.mjtGeom.mjGEOM_CYLINDER):
        shape = trimesh.creation.cylinder(s[0], 2 * s[1], sections=64)
    elif kind == int(mj.mjtGeom.mjGEOM_SPHERE):
        shape = trimesh.creation.icosphere(subdivisions=3, radius=s[0])
    elif kind == int(mj.mjtGeom.mjGEOM_CAPSULE):
        shape = trimesh.creation.capsule(radius=s[0], height=2 * s[1], count=[24, 24])
    elif kind == int(mj.mjtGeom.mjGEOM_ELLIPSOID):
        shape = trimesh.creation.icosphere(subdivisions=3)
        shape.vertices *= s
    else:
        raise ValueError((g, label(m, g), kind))
    return np.asarray(shape.vertices), np.asarray(shape.faces)


def rig_mask(m, scene):
    """Same assembly ownership as mesh_audit. A dual-arm camera has its own fixed root.
    Feeding its parts back as foreign obstacles double-counts the bracket joint.
    The native pass checks them against other links as part of the robot.
    """
    roots = [m.body_rootid[c] for c in m.cam_bodyid if c]
    return scene.hands | np.isin(m.body_rootid[m.geom_bodyid], roots)


def skin(m, scene):
    surfaces = []
    for g in np.flatnonzero(~rig_mask(m, scene)):
        if not visible(m, g):
            continue
        b = m.body(m.geom_bodyid[g]).name
        pts, f = triangle_soup(m, g)
        # STL seam welding at 1e-6 mm. No change to the collision model.
        _, index, inverse = np.unique(pts.round(6), axis=0, return_index=True, return_inverse=True)
        pts = pts[index]
        f = inverse[f]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
        A = Rotation.from_quat(np.roll(m.geom_quat[g], -1)).as_matrix()
        pts = pts @ A.T + 1000 * m.geom_pos[g]
        surfaces.append(SimpleNamespace(body=b, label=label(m, g), vertices=pts, faces=f))
    return SimpleNamespace(kit=SimpleNamespace(surfaces=surfaces))


def reopen(path):
    path = Path(path)
    episode = json.loads((path / "episode.json").read_text())
    if "setup_options" in episode:
        from .placement import build
        _, b = build(episode["key"], episode["seed"], episode["variant"],
                     full=False, **episode["setup_options"])
    else:
        _, scene = setup(episode["key"], episode["seed"], episode["variant"])
        b = Trial(scene)
    if b.identity["compiled"] != episode["identity"]["compiled"]:
        raise RuntimeError("physical drawing changed. Run episode again.")
    return b, episode


def verify(path, hz, skin_only=False, limit=1.0, other=None):
    b, ep = reopen(path)
    if 2000 % hz:
        raise ValueError(hz)
    if hz == 50:
        seq = np.load(path / "episode.npz")["states"]
    else:
        seq = np.load(path / "dense.npz")["q"][:: 2000 // hz]
    if len(seq) != 1 + round(ep["physics_s"] * hz):
        raise ValueError("incomplete pose stream")
    results = {}
    for name, station in (("visible", skin(b.m, b.scene)), ("collision", b.scene)):
        if name == "collision" and skin_only:
            continue
        report = audit_meshes(b.m, station, b.arms, seq, hz, limit)
        results[name] = report
        print(
            path,
            name,
            report["frames"],
            report["scene_parts"],
            report["open_surfaces"],
            report["valid"],
            report["violation"],
            flush=True,
        )
    dump(
        other or path / f"surfaces-{hz}-{limit:g}.json",
        dict(physics=ep["identity"]["compiled"], state_hash=ep["state_hash"], **results),
    )
    return results


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("path", type=Path)
    p.add_argument("--hz", type=int, default=50)
    p.add_argument("--limit", type=float, default=1.0)
    p.add_argument("--skin-only", action="store_true")
    a = p.parse_args()
    verify(a.path, a.hz, a.skin_only, a.limit)
