"""Offline camera, return-to-start and avoidance diagnostics at control boundaries.

A projection is not an occlusion test. The optional centre ray reports the first
render-group geom intersected, not the number of visible pixels or a safety gate.
"""

from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_robots.rig import LEFT, RIGHT
from engine.milli_robots.signals import plain
from .skin import reopen


def _run(flags):
    edges = np.flatnonzero(np.diff(np.r_[False, flags, False]))
    spans = edges.reshape(-1, 2)
    return dict(
        frames=int(np.count_nonzero(flags)),
        first_tick=int(spans[0, 0]) if len(spans) else None,
        longest_frames=int(max((end - start for start, end in spans), default=0)),
    )


def _camera(m, d, lens, point, target):
    i = lens.camera_id
    origin = d.cam_xpos[i]
    delta = point - origin
    x, y, z = delta @ d.cam_xmat[i].reshape(3, 3)
    depth = -z
    near, far = np.array([m.vis.map.znear, m.vis.map.zfar]) * m.stat.extent
    distance = np.linalg.norm(delta)
    if not near < depth < far:
        return (distance, np.nan, np.nan, False, False, False)
    fx, fy, cx, cy = lens.K640
    u, v = fx * x / depth + cx, cy - fy * y / depth
    du, dv = abs(u - 319.5), abs(v - 239.5)
    inside = du <= 319.5 and dv <= 239.5
    center = du <= 160.0 and dv <= 120.0
    hit = False
    if inside and target is not None:
        # Use the renderer's near clip and groups, avoiding rays from inside a housing.
        out = np.array([-1], dtype=np.int32)
        groups = np.array([1, 1, 1, 0, 0, 0], dtype=np.uint8)
        mj.mj_ray(
            m,
            d,
            origin + delta * (near / depth),
            delta / distance,
            groups,
            True,
            -1,
            out,
        )
        hit = out[0] == target
    return (distance, u, v, inside, center, hit)


def _summary(rows, contact, ray):
    dist, u, v, inside, central, hit = np.asarray(rows).T
    inside, central, hit = (x.astype(bool) for x in (inside, central, hit))
    offset = np.hypot(u - 319.5, v - 239.5)
    good = np.isfinite(offset)
    result = dict(
        distance_mm=[1000 * dist.min(), 1000 * dist.max()],
        in_frame=int(inside.sum()),
        outside_frame=_run(~inside),
        central_half=int(central.sum()),
        contact_frames_in_frame=int((inside & contact).sum()),
        contact_frames_central_half=int((central & contact).sum()),
        max_offset_px=float(offset[good].max()) if good.any() else None,
    )
    if ray:
        result.update(
            center_ray_hits=int(hit.sum()),
            center_ray_misses=_run(~hit),
            contact_frames_center_ray_hits=int((contact & hit).sum()),
        )
    return result


def _arm(arm, q, pos, contacts):
    joint = q[:, arm.qpos[:-2]]
    gap = np.array([arm.chain.measure(pair) for pair in q[:, arm.qpos[-2:]]])
    mm = np.asarray(pos) * 1000
    travel = np.linalg.norm(np.diff(mm, axis=0), axis=1)
    return dict(
        start_tcp_mm=mm[0],
        end_tcp_mm=mm[-1],
        final_tcp_offset_mm=np.linalg.norm(mm[-1] - mm[0]),
        final_max_joint_error_rad=np.abs(joint[-1] - joint[0]).max(),
        final_gap_change_mm=1000 * (gap[-1] - gap[0]),
        peak_tcp_excursion_mm=np.linalg.norm(mm - mm[0], axis=1).max(),
        path_mm=travel.sum(),
        max_tcp_step_mm=travel.max(initial=0),
        max_joint_step_rad=np.abs(np.diff(joint, axis=0)).max(initial=0),
        fixture_contact=_run(contacts),
    )


def diagnose(path, *, main=None, target=None):
    """Recompute statistics from recorded poses. Optional target is an exact geom name."""
    path = Path(path)
    b, ep = reopen(path)
    m, d = b.m, mj.MjData(b.m)
    with np.load(path / "episode.npz", allow_pickle=False) as arrays:
        states = arrays["states"]
    if sha256(states.tobytes()).hexdigest() != ep["state_hash"]:
        raise ValueError("trajectory digest differs")
    sides = [a.side for a in b.arms]
    if main is None:
        main = sides[ep["identity"]["layout"].get("installation", {}).get("main", 0)]
    if main not in sides:
        raise ValueError(f"main must be one of {sides}")
    geom = None
    if target is not None:
        geom = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, target)
        if geom < 0:
            raise ValueError(f"unknown geom {target!r}")
    masks = {}
    tcp = {side: [] for side in sides}
    contacts = {side: np.zeros(len(states), bool) for side in sides}
    pair_contact = np.zeros(len(states), bool)
    pad_contact = np.zeros(len(states), bool)
    cameras = b.rig.cameras
    views = {name: [] for name in cameras}
    own = {}
    wrist_travel = {}
    pads = np.isin(m.geom_bodyid, b.arms[sides.index(main)].pads)
    for side in sides:
        # Panda uses both bits for a single gripper. Paired units use one per arm.
        bit = LEFT if side == "left" else RIGHT
        masks[side] = b.scene.hands if len(sides) == 1 else (m.geom_contype & bit) != 0
        name = "wrist" if len(sides) == 1 else side + "_wrist"
        own[name] = []
        wrist_travel[name] = []
    for t, q in enumerate(states):
        d.qpos[:] = q
        mj.mj_fwdPosition(m, d)
        if d.ncon:
            i, j = d.contact.geom.T
            pad_contact[t] = np.any(
                (pads[i] & ~b.scene.hands[j]) | (pads[j] & ~b.scene.hands[i])
            )
            for side, mask in masks.items():
                contacts[side][t] = np.any(
                    (mask[i] & ~b.scene.hands[j]) | (mask[j] & ~b.scene.hands[i])
                )
            if len(sides) == 2:
                left, right = masks["left"], masks["right"]
                pair_contact[t] = np.any((left[i] & right[j]) | (right[i] & left[j]))
        for arm in b.arms:
            p = d.site_xpos[arm.tcp].copy()
            tcp[arm.side].append(p)
            name = "wrist" if len(sides) == 1 else arm.side + "_wrist"
            lens = cameras[name]
            own[name].append(_camera(m, d, lens, p, None))
            wrist_travel[name].append(d.cam_xpos[lens.camera_id].copy())
        point = d.geom_xpos[geom] if geom is not None else tcp[main][-1]
        for name, lens in cameras.items():
            views[name].append(_camera(m, d, lens, point, geom))
    wrists = {}
    for name, points in wrist_travel.items():
        offsets = np.linalg.norm(np.asarray(points) - points[0], axis=1) * 1000
        wrists[name] = dict(
            own_tcp=_summary(own[name], pad_contact, False),
            max_displacement_mm=offsets.max(),
            final_displacement_mm=offsets[-1],
        )
    report = dict(
        key=ep["key"],
        robot=ep["identity"]["robot"],
        main=main,
        frames=len(states),
        hz=b.hz,
        raster_wh=[640, 480],
        target_geom=target,
        target_tcp=None if target is not None else main,
        main_pad_contact=_run(pad_contact),
        arms={a.side: _arm(a, states, tcp[a.side], contacts[a.side]) for a in b.arms},
        wrists=wrists,
        cameras={
            k: _summary(rows, pad_contact, geom is not None)
            for k, rows in views.items()
        },
        control_boundary_only=True,
    )
    if len(sides) == 2:
        distances = np.linalg.norm(np.asarray(tcp["left"]) - tcp["right"], axis=1)
        report.update(
            inter_arm_contact=_run(pair_contact),
            min_tcp_spacing_mm=distances.min() * 1000,
            nearest_tcp_tick=int(np.argmin(distances)),
        )
    return plain(report)
