"""Independent triangle sampling of the instrument's internal collision pairs.

Unlike the arm clearance gate, both ends are parts of the instrument.
Analytic shapes are tessellated on the source side only. Check both
directions to retain the exact geometry of each primitive as a target.
"""

from itertools import combinations
from pathlib import Path
import argparse

import mujoco as mj
import numpy as np

from engine.milli_living.mesh_audit import _native, _closed, _Part, _poses
from .benchtest import dump
from .skin import label, reopen, rig_mask, triangle_soup


def internal_pairs(m, robot):
    """Contact candidates, without using solver forces, reach or sampled contacts."""
    pairs = {
        tuple(sorted((int(i), int(j))))
        for i, j in zip(m.pair_geom1, m.pair_geom2)
        if not (robot[i] or robot[j])
    }
    excluded = set(map(int, m.exclude_signature))
    weld = m.body_weldid
    parent = weld[m.body_parentid]
    ct, ca = m.geom_contype, m.geom_conaffinity
    # Drop hand-only proxies before forming combinations, e.g. the exposed threads.
    ids = np.flatnonzero(~robot & ((ct | ca) != 0))
    if not len(ids):
        return sorted(pairs)
    keep = (ct[ids] & np.bitwise_or.reduce(ca[ids])) | (ca[ids] & np.bitwise_or.reduce(ct[ids]))
    for i, j in combinations(ids[keep != 0].tolist(), 2):
        if not ((ct[i] & ca[j]) or (ct[j] & ca[i])):
            continue
        a, b = sorted((int(m.geom_bodyid[i]), int(m.geom_bodyid[j])))
        u, v = weld[a], weld[b]
        if u == v or ((a << 16) + b) in excluded:
            continue
        if u and v and not (m.opt.disableflags & mj.mjtDisableBit.mjDSBL_FILTERPARENT):
            if parent[u] == v or parent[v] == u:
                continue
        pairs.add((i, j))
    return sorted(pairs)


def audit_internal(m, states, pairs, hz, limit_mm=0.1):
    """Test supplied poses. A zero-hit result bounds the screened depths, not all gaps."""
    if not np.isfinite([hz, limit_mm]).all() or hz <= 0 or limit_mm <= 0:
        raise ValueError("invalid sampling or threshold")
    q = np.asarray(states, dtype=float)
    if q.ndim != 2 or q.shape[1] != m.nq or not len(q) or not np.isfinite(q).all():
        raise ValueError("invalid pose array")
    ids = sorted({g for pair in pairs for g in pair})
    if not ids or ids[0] < 0 or ids[-1] >= m.ngeom or any(i == j for i, j in pairs):
        raise ValueError("missing or invalid internal pairs")
    lib = _native()
    ctx = lib.mesh_create()
    if not ctx:
        raise MemoryError("mesh index allocation failed")
    parts = []
    source = {}
    target = {}
    try:
        for g in ids:
            kind = int(m.geom_type[g])
            if not 2 <= kind <= 7:
                raise ValueError(f"unsupported type at {g}")
            body = int(m.geom_bodyid[g])
            part = _Part(body, label(m, g), "instrument", g)
            v, f = triangle_soup(m, g)
            v = np.ascontiguousarray(v, dtype=np.float64)
            f = np.ascontiguousarray(f, dtype=np.int32)
            if not len(f) or f.min() < 0 or f.max() >= len(v) or not _closed(f, len(v)):
                raise ValueError(f"non-closed source {part.name}")
            source[g] = target[g] = len(parts)
            if lib.mesh_add(ctx, 7, None, v.ctypes.data, f.ctypes.data, len(f)):
                raise RuntimeError(f"triangle index failure on {part.name}")
            parts.append(part)
            if kind != 7:
                target[g] = len(parts)
                size = np.ascontiguousarray(m.geom_size[g] * 1000, dtype=np.float64)
                if lib.mesh_add(ctx, kind, size.ctypes.data, None, None, 0):
                    raise RuntimeError(f"primitive index failure on {part.name}")
                parts.append(part)
        directions = np.asarray(
            [(source[a], target[b], 0, 0) for i, j in pairs for a, b in ((i, j), (j, i))],
            dtype=np.int32,
        )
        hits = []
        block = max(1, 32 * 1024**2 // (96 * len(parts)))
        for start in range(0, len(q), block):
            loc, rot = _poses(m, parts, q[start : start + block])
            out = np.zeros((len(directions), 6), dtype=np.float64)
            if lib.mesh_check(
                ctx,
                len(loc),
                loc.ctypes.data,
                rot.ctypes.data,
                len(directions),
                directions.ctypes.data,
                limit_mm,
                out.ctypes.data,
            ):
                raise RuntimeError(f"interface check failed at frame {start}")
            for idx in np.flatnonzero(out[:, 0]):
                i, j = directions[idx, :2]
                depth, h, x, y, z, first = out[idx]
                frame = start + int(h)
                point = loc[int(h), j] + rot[int(h), j] @ np.array([x, y, z])
                hits.append(
                    dict(
                        source=parts[i].name,
                        target=parts[j].name,
                        frame=frame,
                        first=start + int(first),
                        time_s=frame / hz,
                        world_mm=point.tolist(),
                        depth_mm=float(depth),
                    )
                )
    finally:
        lib.mesh_free(ctx)
    return dict(
        valid=not hits,
        frames=len(q),
        hz=hz,
        limit_mm=limit_mm,
        pairs=len(pairs),
        parts=len(ids),
        hits=hits,
    )


def check(path, hz=50):
    if hz not in (50, 2000):
        raise ValueError("expected 50 or 2000 Hz")
    b, e = reopen(path)
    filename, field = ("episode.npz", "states") if hz == 50 else ("dense.npz", "q")
    with np.load(path / filename, allow_pickle=False) as f:
        states = f[field]
    from hashlib import sha256

    if (
        len(states) != 1 + round(e["physics_s"] * hz)
        or sha256(states[:: hz // 50].tobytes()).hexdigest() != e["state_hash"]
    ):
        raise ValueError("trajectory mismatch")
    pairs = internal_pairs(b.m, rig_mask(b.m, b.scene))
    report = audit_internal(b.m, states, pairs, hz)
    report.update(
        physics=b.identity["compiled"],
        state=e["state_hash"],
        pose_sha256=sha256(states.tobytes()).hexdigest(),
    )
    dump(path / f"interfaces-{hz}.json", report)
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("path", type=Path)
    p.add_argument("--hz", type=int, choices=(50, 2000), default=50)
    args = p.parse_args()
    report = check(args.path, args.hz)
    print(report["pairs"], report["frames"], report["valid"])
    raise SystemExit(0 if report["valid"] else 1)
