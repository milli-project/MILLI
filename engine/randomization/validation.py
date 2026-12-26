"""Reject unusable placements without advancing the simulation being edited."""
from copy import copy
import math

import mujoco as mj
import numpy as np

from .layout import targets_for


def _owners(m):
    # Attached child bodies have stable instance prefixes, including when a
    # local geom is anonymous. Direct world geoms have only a geom prefix.
    bodies = [m.body(i).name.partition("/")[0] for i in range(m.nbody)]
    return np.array([bodies[b] if b else m.geom(i).name.partition("/")[0]
                     for i, b in enumerate(m.geom_bodyid)])


def _penetrations(m, d, checked):
    """Measure inter-instance overlap, even for two welded or mask-filtered parts."""
    owners = _owners(m)
    active = (m.geom_contype | m.geom_conaffinity) != 0
    # Cull pairs using the oriented local bounding boxes in world coordinates.
    axes = d.geom_xmat.reshape(-1, 3, 3)
    centers = d.geom_xpos + np.einsum("ijk,ik->ij", axes, m.geom_aabb[:, :3])
    radii = np.einsum("ijk,ik->ij", np.abs(axes), m.geom_aabb[:, 3:])
    lower, upper = centers - radii, centers + radii
    depths = {}
    for name in sorted(checked):
        others = np.flatnonzero(active & (owners != name))
        for i in np.flatnonzero(active & (owners == name)):
            nearby = np.all((lower[i] < upper[others]) & (upper[i] > lower[others]), axis=1)
            for j in others[nearby]:
                if owners[j] in checked and owners[j] < name:
                    continue
                distance = mj.mj_geomDistance(m, d, i, j, 1.e-5, None)
                if distance < 0:
                    pair = tuple(sorted((name, str(owners[j]))))
                    depths[pair] = max(depths.get(pair, 0.), -distance)
    return depths


def _visible(m, d, camera, targets):
    """Require one unobstructed geom centre per target in the camera frustum."""
    cameras = {m.camera(i).name: i for i in range(m.ncam)}
    if camera not in cameras:
        matches = [k for k in cameras if k.endswith("/" + camera)]
        if len(matches) != 1:
            raise ValueError(f"Unknown or ambiguous layout camera {camera!r}")
        camera = matches[0]
    cam = cameras[camera]
    eye = d.cam_xpos[cam]
    basis = d.cam_xmat[cam].reshape(3, 3)
    width, height = m.cam_resolution[cam]
    # Registered MILLI cameras use 4:3 when MJCF has no explicit resolution.
    aspect = width / height if width > 1 and height > 1 else 4 / 3
    ortho = m.cam_projection[cam] == mj.mjtProjection.mjPROJ_ORTHOGRAPHIC
    half = m.cam_fovy[cam] / 2 if ortho else math.tan(math.radians(m.cam_fovy[cam]) / 2)
    owners = _owners(m)
    hit = np.empty(1, np.int32)
    exclude = int(m.cam_bodyid[cam]) or -1
    for name in sorted(targets):
        for geom in np.flatnonzero(owners == name):
            vector = d.geom_xpos[geom] - eye
            x, y, z = vector @ basis
            extent = half if ortho else -z * half
            if z >= 0 or abs(x) > aspect * extent or abs(y) > extent:
                continue
            start = eye + basis[:, :2] @ [x, y] if ortho else eye
            ray = -basis[:, 2].copy() if ortho else vector / np.linalg.norm(vector)
            mj.mj_ray(m, d, start, ray, None, True, exclude, hit)
            if hit[0] >= 0 and owners[hit[0]] == name:
                break
        else:
            raise ValueError(f"{name} is not visible from {camera}")


def _settle(scene, names, steps, tolerance):
    # Use the same force hooks as Scene.step. Seal material updates modify the
    # compiled model, so the speculative run also needs its own model.
    from ..scene_physics import bind

    m = copy(scene.model)
    d = mj.MjData(m)
    mj.mj_copyData(d, m, scene.data)
    physics = bind(m, scene._items)
    if physics is None:
        mj.mj_step(m, d, nstep=steps)
    else:
        physics.step(m, d, steps)
    mj.mj_forward(m, d)
    if d.warning.number.any() or not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
        raise ValueError("Unstable simulation during layout settling")
    for i in range(1, m.nbody):
        name = m.body(i).name.partition("/")[0]
        if name in names and np.linalg.norm(d.xpos[i] - scene.data.xpos[i]) > tolerance:
            raise ValueError(f"{name} moved beyond settle_tolerance")


def validate(original, candidate, layout, distractors):
    """Check layout constraints on instance origins and compiled collision geometry."""
    targets = targets_for(original, layout)
    items = {i.name: i for i in candidate.instances}
    added = items.keys() - {i.name for i in original.instances}
    m, d = candidate.model, candidate.data
    if d.warning.number.any() or not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
        raise ValueError("Invalid initial simulation state")
    checked = set()
    for group, cfg in ((targets, layout), (added, distractors)):
        if cfg.get("collision_check", True):
            checked.update(group)
        for name in sorted(group):
            pos = np.array(items[name].position)
            if "bounds" in cfg:
                lo, hi = cfg["bounds"]
                if np.any(pos < lo) or np.any(pos > hi):
                    raise ValueError(f"{name} outside bounds")
            if "reach_radius" in cfg and np.linalg.norm(pos - cfg["reach_center"]) > cfg["reach_radius"]:
                raise ValueError(f"{name} outside reach_radius")
            gap = cfg.get("min_distance", 0.)
            if gap:
                for other in items.values():
                    if other.name != name and np.linalg.norm(pos - other.position) < gap:
                        raise ValueError(f"{name} and {other.name} violate min_distance")
    if checked:
        depths = _penetrations(m, d, checked)
        if depths:
            previous = _penetrations(original.model, original.data, checked - added)
            for pair, depth in depths.items():
                if depth > previous.get(pair, 0.) + 1e-6:
                    raise ValueError(f"Initial collision between {pair[0]} and {pair[1]}")
    if targets and layout.get("camera"):
        _visible(m, d, layout["camera"], targets)
    if (targets or added) and layout.get("settle_steps", 0):
        _settle(candidate, targets | added, layout["settle_steps"], layout.get("settle_tolerance", .01))
