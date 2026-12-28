"""Measure optical motion from 2 kHz poses at actual Scientific RGB requests.

These are diagnostic trajectories, not segmentation or control inputs. We
track rigid surface points visible at the END of a hypothetical global exposure,
checking the path and occlusion every 500 microseconds. No synthetic images.
"""
import argparse
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.skin import reopen
from tools.check_workpiece_views import TARGETS, measure
from tools.scientific_frames import requested


WIDTH, HEIGHT = 640, 480
NEAR = .003
WINDOWS_MS = (1, 5, 10, 20)
# Match workcells.camera.render and workcells.skin.visible. A collision
# proxy can carry a nonzero alpha even though neither camera draws it.
CAMERA_GROUPS = (0, 1, 2)
CAMERA_MASK = np.isin(np.arange(mj.mjNGROUP), CAMERA_GROUPS).astype(np.uint8)
SCHEMA = "milli.exposure-motion/2"


def pixel_ray(lens, u, v):
    fx, fy, cx, cy = lens["K"]
    vector = np.asarray(lens["R"]) @ np.array([(u-cx)/fx, (cy-v)/fy, -1.])
    return np.asarray(lens["xyz"]) + NEAR*vector, vector/np.linalg.norm(vector)


def grid_hits(model, data, lens):
    """One ray per 40 x 40 tile. Empty tiles are excluded, not stationary."""
    hit = np.empty(1, dtype=np.int32)
    for v in range(20, HEIGHT, 40):
        for u in range(20, WIDTH, 40):
            start, ray = pixel_ray(lens, u, v)
            length = mj.mj_ray(model, data, start, ray, CAMERA_MASK, True, -1, hit)
            if length >= 0:
                yield u, v, int(hit[0]), start + length*ray


def local_points(model, data, samples):
    """Keep the actual hit on the rigid body, not its pivot or bounding box."""
    pixels = np.array([r[:2] for r in samples], dtype=float).reshape(-1, 2)
    bodies = np.array([model.geom_bodyid[r[2]] for r in samples], dtype=int)
    points = np.array([r[3] for r in samples]).reshape(-1, 3)
    rotation = data.xmat[bodies].reshape(-1, 3, 3)
    local = np.einsum("ij,ijk->ik", points - data.xpos[bodies], rotation)
    return pixels, bodies, local


def project_visible(model, data, lens, bodies, local):
    """Test subpixel projections against the same geometry used for acquisition."""
    points = np.einsum("ijk,ik->ij", data.xmat[bodies].reshape(-1, 3, 3), local)
    delta = points + data.xpos[bodies] - np.asarray(lens["xyz"])
    x, y, z = (delta @ np.asarray(lens["R"])).T
    fx, fy, cx, cy = lens["K"]
    depth = np.maximum(-z, NEAR)
    u, v = cx + fx*x/depth, cy - fy*y/depth
    valid = (-z > NEAR) & (u >= -.5) & (u < WIDTH-.5) & (v >= -.5) & (v < HEIGHT-.5)
    hit = np.empty(1, dtype=np.int32)
    for i in np.flatnonzero(valid):
        # Backproject the current material point. A different face of its
        # own body can also hide it. Test depth, not only body membership.
        start = np.asarray(lens["xyz"]) + delta[i]*(NEAR/depth[i])
        length = np.linalg.norm(delta[i])
        distance = mj.mj_ray(model, data, start, delta[i]/length, CAMERA_MASK, True, -1, hit)
        expected = length*(1-NEAR/depth[i])
        valid[i] = (distance >= 0 and model.geom_bodyid[hit[0]] == bodies[i]
                    and abs(distance-expected) <= 1e-6)
    return np.column_stack((u, v)), valid


def statistics(maximum, valid):
    values = maximum[valid]
    result = dict(samples=len(valid), continuous=len(values))
    if len(values):
        result.update(p50_px=float(np.median(values)), p95_px=float(np.percentile(values, 95)),
                      peak_px=float(values.max()), over_one_px=int((values > 1.).sum()))
    return result


def trace(model, data, pose, samples, windows=WINDOWS_MS):
    """pose(i) restores the pose i integration steps *before* acquisition."""
    queries = {name: local_points(model, data, group) for name, group in samples.items()}
    maximum = {name: np.zeros(len(group)) for name, group in samples.items()}
    continuous = {name: np.ones(len(group), dtype=bool) for name, group in samples.items()}
    metrics = {}
    for age in range(max(windows)*2+1):
        lens = pose(age)
        for name, (original, bodies, points) in queries.items():
            pixels, valid = project_visible(model, data, lens, bodies, points)
            displacement = np.linalg.norm(pixels-original, axis=1)
            if age == 0 and np.any(displacement > 1e-5):
                raise ValueError("Exposure surface failed pixel round trip")
            continuous[name] &= valid
            np.maximum(maximum[name], displacement, out=maximum[name])
        if age in {2*k for k in windows}:
            metrics[str(age//2)] = {name: statistics(maximum[name], continuous[name]) for name in samples}
    return metrics


def sample_frame(b, q, tick, camera, body):
    m, d = b.m, b.d

    def pose(age):
        step = tick*40-age
        if step < 0 or step >= len(q):
            raise ValueError("Insufficient pose history")
        d.qpos[:] = q[step]
        d.time = step*.0005
        mj.mj_forward(m, d)
        return next(c for c in b.rig.poses(d) if c["name"] == camera["name"])

    lens = pose(0)
    if not all(np.allclose(lens[k], camera[k], rtol=0, atol=1e-10) for k in ("K", "R", "xyz")):
        raise ValueError("Camera pose differs from the request")
    samples = []
    view = measure(m, d, body, lens, width=WIDTH, near=NEAR, surfaces=samples, groups=CAMERA_GROUPS)
    result = dict(body=body, groups=list(CAMERA_GROUPS), visibility=view, windows={})
    if tick > 0:
        index = np.linspace(0, len(samples)-1, min(64, len(samples)), dtype=int)
        result["windows"] = trace(m, d, pose, dict(
            target=[samples[i] for i in index], scene=list(grid_hits(m, d, lens))))
    return result


def observe(path, cell, entry):
    packet = list(requested(path, entry, cell))
    if not any(pic["rgb"] for _, pic, _ in packet):
        return []
    b, ep = reopen(path)
    if (entry["model"] != ep["identity"]["compiled"] or entry["reset"] != ep["identity"]["initial_sha256"]
            or b.hz != 50 or b.m.opt.timestep != .0005):
        raise ValueError(f"Different model, reset or clock for {cell}")
    with np.load(path/"dense.npz") as saved:
        q = saved["q"]
    if (q.shape != (entry["physical_steps"]+1, b.m.nq) or not np.isfinite(q).all()
            or sha256(q[::40].tobytes()).hexdigest() != entry["states"]):
        raise ValueError(f"Wrong pose history for {cell}")
    digest = sha256(q.tobytes()).hexdigest()
    rows = []
    for (tick, lens, sequence), pic, _ in packet:
        if not pic["rgb"]:
            continue
        if pic["size"] != [WIDTH, HEIGHT]:
            raise ValueError("Expected a 640 x 480 sensor")
        camera = ep["captures"][pic["index"]]["lens"]
        rows.append(dict(tick=tick, lens=lens, occurrence=sequence, index=pic["index"],
                         pixels=pic["pixels"], dense=digest, states=entry["states"],
                         **sample_frame(b, q, tick, camera, TARGETS[cell])))
    return rows


def summarize(rows):
    out = {}
    for side in ("native", "cycles"):
        frames = [f for r in rows.values() for f in r[side]]
        counts = Counter("initial" if not f["tick"] else "later" for f in frames)
        counts["target_in_view"] = sum(bool(f["visibility"]["visible_px"]) for f in frames)
        groups = {}
        for label in ("scene", "target"):
            series = {}
            for ms in WINDOWS_MS:
                stats = [f["windows"][str(ms)][label] for f in frames if f["tick"]]
                nonempty = [s for s in stats if s["continuous"]]
                series[str(ms)] = dict(frames=len(nonempty),
                    samples=sum(s["samples"] for s in stats),
                    continuous=sum(s["continuous"] for s in stats),
                    frames_over_one_px=sum(s["peak_px"] > 1 for s in nonempty),
                    points_over_one_px=sum(s["over_one_px"] for s in nonempty),
                    peak_px=max((s["peak_px"] for s in nonempty), default=None))
            groups[label] = series
        out[side] = dict(counts=dict(counts), **groups)
    return out


def check_motion(item, request, picture, cell, states):
    from tools.check_workpiece_views import validate_view
    if item.get("groups") != list(CAMERA_GROUPS):
        raise ValueError(f"Different camera geometry groups for {cell}")
    if (item["body"] != TARGETS[cell] or item["states"] != states
            or item["index"] != picture["index"] or item["pixels"] != picture["pixels"]
            or item["occurrence"] != request["repeat"] or item["tick"] != request["tick"]
            or item["lens"] != request["sensor"] or picture["size"] != [WIDTH, HEIGHT]):
        raise ValueError(f"Different request or history for {cell}")
    validate_view(item["visibility"], WIDTH)
    keys = {str(ms) for ms in WINDOWS_MS} if request["tick"] else set()
    if item["windows"].keys() != keys:
        raise ValueError("Missing or unexpected exposure durations")
    for group in ("scene", "target"):
        previous = None
        for ms in WINDOWS_MS if keys else ():
            row = item["windows"][str(ms)][group]
            size, keep = row["samples"], row["continuous"]
            if (type(size) is not int or type(keep) is not int or not 0 <= keep <= size <= 192
                    or (group == "target" and size != min(64, item["visibility"]["visible_px"]))
                    or (previous and (previous["samples"] != size or previous["continuous"] < keep))):
                raise ValueError("Invalid count of continuously visible points")
            if keep:
                if (not 0 <= row["p50_px"] <= row["p95_px"] <= row["peak_px"] < np.inf
                        or type(row["over_one_px"]) is not int or not 0 <= row["over_one_px"] <= keep
                        or bool(row["over_one_px"]) != (row["peak_px"] > 1.)):
                    raise ValueError("Inconsistent projected displacement")
            elif set(row) != {"samples", "continuous"}:
                raise ValueError("No motion estimate for hidden points")
            previous = row


def attach_motion(results, source, native, cycles):
    study = json.loads(source.read_bytes())
    if study["schema"] != SCHEMA or study["summary"] != summarize(study["rows"]):
        raise ValueError("Inconsistent exposure study")
    selected = {}
    for row in results:
        if row["domain"] != "scientific":
            continue
        cell = row["id"]
        selected[cell] = study["rows"][cell]
        for side, root in (("native", native), ("cycles", cycles)):
            entry = row["campaign"][side]
            frames = selected[cell][side]
            shots = [(req, req["images"][side]) for req in row["campaign"]["requests"]
                     if req["rgb"] and side in req["images"]]
            shots.sort(key=lambda pair: pair[1]["index"])
            if frames:
                with np.load(root/cell/entry["episode"]/"dense.npz") as npz:
                    digest = sha256(npz["q"].tobytes()).hexdigest()
            for item, (req, pic) in zip(frames, shots, strict=True):
                if item["dense"] != digest:
                    raise ValueError(f"Different 2 kHz pose history for {cell}")
                check_motion(item, req, pic, cell, entry["states"])
                pic["optical_motion"] = item
    return summarize(selected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("audit", "native", "cycles", "out"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--cells", nargs="+")
    args = parser.parse_args()
    audit = json.loads(args.audit.read_bytes())
    table = {r["cell"]: r for r in audit["rows"]}
    if not table or len(table) != len(audit["rows"]):
        parser.error("Empty or duplicate campaign")
    cells = args.cells or list(table)
    if not set(cells) <= table.keys() or len(set(cells)) != len(cells):
        parser.error("Select distinct audited workcells")
    records = {}
    for cell in cells:
        records[cell] = {}
        for side in ("native", "cycles"):
            entry = table[cell][side]
            if entry["status"] not in ("passed", "failed") or "cameras" not in entry:
                raise ValueError(f"Incomplete {cell} {side} recording")
            path = getattr(args, side)/cell/entry["episode"]
            records[cell][side] = observe(path, cell, entry)
        print(cell, [len(group) for group in records[cell].values()], flush=True)
    report = dict(schema=SCHEMA, summary=summarize(records), rows=records)
    with args.out.open("x", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, allow_nan=False, indent=2)
        f.write("\n")
    print(report["summary"])


if __name__ == "__main__":
    main()
