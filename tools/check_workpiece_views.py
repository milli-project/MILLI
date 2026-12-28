"""Offline, calibrated first-hit audit of instrument parts and loose workpieces.

Only registered simulator geometry is used. Ray hits are a geometric diagnostic,
never a segmentation mask for the policy or a substitute for Cycles pixels.
"""
import argparse
from collections import Counter
import copy
from itertools import product
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_robots.optics import AC
from milli_sim import environment
from tools.check_living_response import BODIES
from tools.realism import catalog
from tools.realism_state import physics, reset_identity


TARGETS = {
    **BODIES, "keycap": "keycap", "shirt-button": "button",
    "01": "plug", "02": "plug", "03": "plug", "04": "screw", "09": "header",
    "10": "ribbon", "11": "card", "12": "base_relay", "13": "ferrule", "15": "bearing",
    "18": "rub0", "21": "lens", "23": "plug", "26": "glass1", "30": "bridge_plate",
    "S01": "s01_wheel", "S02": "sample", "S03": "optical-post", "S04": "analyzer",
    "S05": "A/mirror_carriage", "S06": "saddle", "S07": "turret", "S08": "eyering",
    "S09": "stage/race", "S10": "field-stop", "S11": "s11_sample", "S12": "ratchet",
    "S13": "coupon", "S14": "gauge", "S15": "toe", "S16": "positive", "S17": "barrel",
    "S18": "high", "S19": "jockey", "S20": "screwdriver", "S21": "stock",
    "S22": "strip", "S23": "scanner", "S24": "sample", "S25": "wheel", "S26": "weight",
    "S27": "fine", "S28": "fork", "S29": "north", "S30": "left/knob",
}
CORNERS = np.asarray(list(product((-1.0, 1.0), repeat=3)))
SEGMENTS = {"18": [f"rub{i}" for i in range(1, 40)],
            "10": [f"pet{i:02d}" for i in range(7)]}
SECONDARY = {"chest-stocked": "key", "cabinet-stocked": "key", "shirt-button": "band",
             "04": "L_key", "10": "lever", "remote": "aa2", "S30": "right/knob"}


def rays(model, data, ids, camera, width, near):
    """Conservative camera-space rectangles, followed by actual ray intersections."""
    origin = np.asarray(camera["xyz"])
    rotation = np.asarray(camera["R"])
    fx, fy, cx, cy = camera["K"]
    ratio = width / 640.
    height = width * 3 // 4
    fx, fy = fx * ratio, fy * ratio
    cx, cy = (cx + .5)*ratio - .5, (cy + .5)*ratio - .5
    boxes = model.geom_aabb[ids]
    local = boxes[:, None, :3] + boxes[:, None, 3:] * CORNERS
    points = local @ data.geom_xmat[ids].reshape(-1, 3, 3).transpose(0, 2, 1)
    points = (points + data.geom_xpos[ids, None, :] - origin) @ rotation
    points = points[(-points[:, :, 2] > near).any(axis=1)].reshape(-1, 3)
    if not len(points):
        return
    x, y, z = points.T
    if np.all(-z > near):
        u, v = cx - fx*x/z, cy + fy*y/z
        u0, u1 = max(0, int(np.floor(u.min()))), min(width, int(np.ceil(u.max()))+1)
        v0, v1 = max(0, int(np.floor(v.min()))), min(height, int(np.ceil(v.max()))+1)
    else:
        # A near-plane crossing can place extrema on clipped edges.
        u0, u1, v0, v1 = 0, width, 0, height
    for v in range(v0, v1):
        for u in range(u0, u1):
            ray = rotation @ np.array([(u-cx)/fx, (cy-v)/fy, -1.])
            norm = np.linalg.norm(ray)
            yield u, v, origin + ray*near, ray/norm, norm, fx


def measure(model, data, body, camera, width=320, near=.005, segments=(), *, surfaces=None, groups=None):
    """Measure the named components only. Descendants must be explicitly included."""
    bodies = [model.body(name).id for name in (body, *segments)]
    ids = np.flatnonzero(np.isin(model.geom_bodyid, bodies))
    if not len(ids):
        raise ValueError(f"No geoms for {body}")
    if groups is not None:
        ids = ids[np.isin(model.geom_group[ids], groups)]
        if not len(ids):
            raise ValueError(f"No camera geom for {body} in groups {groups}")
    # Never mutate the model used by the simulator. MuJoCo skips alpha-zero surfaces.
    filtered = copy.copy(model)
    filtered.geom_group[:] = 0
    if groups is not None:
        filtered.geom_group[~np.isin(model.geom_group, groups)] = 2
    filtered.geom_group[ids] = 1
    camera_only = np.array([1, 1, 0, 0, 0, 0], dtype=np.uint8)
    target_only = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    hit = np.empty(1, dtype=np.int32)
    blockers = Counter()
    depths = []
    pixels = []
    for u, v, start, direction, norm, fx in rays(model, data, ids, camera, width, near):
        distance = mj.mj_ray(filtered, data, start, direction, target_only, True, -1, hit)
        if distance < 0:
            continue
        nearest = mj.mj_ray(filtered, data, start, direction, camera_only, True, -1, hit)
        if nearest < 0 or nearest > distance + 1e-8:
            raise RuntimeError("Inconsistent full-scene and isolated rays")
        if filtered.geom_group[hit[0]] == 1:
            pixels.append((u, v))
            depths.append(near + nearest/norm)
            if surfaces is not None:
                surfaces.append((u, v, int(hit[0]), start + nearest*direction))
        else:
            blocker = model.body(int(model.geom_bodyid[hit[0]])).name
            blockers[blocker or "(unnamed)"] += 1
    visible = len(pixels)
    total = visible + sum(blockers.values())
    result = dict(silhouette_px=total, visible_px=visible,
                  visible_fraction=visible/total if total else None,
                  blockers=dict(blockers.most_common(3)))
    if visible:
        median = float(np.median(depths))
        result.update(median_depth_mm=median*1000, horizontal_mm_per_px=1000*median/fx,
                      visible_extent_px=(np.ptp(pixels, axis=0)+1).tolist(),
                      visible_origin_px=np.min(pixels, axis=0).tolist())
    return result


def sample(row, width, seed):
    key = row["id"]
    science = row["domain"] == "scientific"
    if science:
        seed = 0
    elif row["domain"] == "industrial":
        seed = row["registered_seed"]
    with environment(row["key"], observation="proprio", command="joint",
                     hz=50 if science else 20, horizon=1) as (_, env):
        env.reset(seed=seed)
        m, d = physics(env)
        before = reset_identity(m, d)
        if science:
            cameras = env._trial.rig.poses(d)
        else:
            factory = json.loads(AC.read_bytes())
            cameras = [dict(name=name, K=values["K"], xyz=d.camera(name).xpos,
                            R=d.camera(name).xmat.reshape(3, 3)) for name, values in factory.items()]
        body = TARGETS[key]
        segments = SEGMENTS.get(key, [])
        secondary = SECONDARY.get(key)
        # Scientific exposes groups 0..2. Other domains reconstruct many
        # parts directly in Cycles, e.g. the key only has group 3 here. For
        # them we report a physical proxy without calling it an RGB mask.
        groups = (0, 1, 2) if science else None
        measurements, extra = {}, {}
        for camera in cameras:
            name = camera["name"]
            near = .003 if science else (.006 if name == "head" else .005)
            measurements[name] = measure(m, d, body, camera, width, near, segments, groups=groups)
            if secondary:
                extra[name] = measure(m, d, secondary, camera, width, near, groups=groups)
        if before != reset_identity(m, d):
            raise RuntimeError(f"Camera analysis changed state for {key}")
        result = dict(id=key, seed=seed, body=body, width=width, physical_reset_sha256=before,
                      cameras=measurements, segments=segments, groups=groups)
        if secondary:
            result["secondary"] = dict(body=secondary, cameras=extra)
        return result


def validate_view(view, width):
    """Validate the first-hit partition, including empty and occluded silhouettes."""
    total, visible = view["silhouette_px"], view["visible_px"]
    covered = view["blockers"]
    if (type(total) is not int or type(visible) is not int
            or not 0 <= visible <= total <= width * (3*width // 4)
            or view["visible_fraction"] != (visible/total if total else None)
            or not isinstance(covered, dict) or len(covered) > 3
            or not all(k and type(v) is int and v > 0 for k, v in covered.items())
            or sum(covered.values()) > total-visible
            or (len(covered) < 3 and sum(covered.values()) != total-visible)):
        raise ValueError("Invalid silhouette or blocker counts")
    fields = {"median_depth_mm", "horizontal_mm_per_px", "visible_extent_px"}
    if not visible:
        if fields.intersection(view) or "visible_origin_px" in view:
            raise ValueError("No visible pixels to estimate depth")
        return
    w, h = view["visible_extent_px"]
    if (not 0 < view["median_depth_mm"] < np.inf or not 0 < view["horizontal_mm_per_px"] < np.inf
            or type(w) is not int or type(h) is not int or not 0 < w <= width
            or not 0 < h <= width*3//4 or w*h < visible):
        raise ValueError("Invalid first-hit depth or extent")
    if "visible_origin_px" in view:
        x, y = view["visible_origin_px"]
        if (type(x) is not int or type(y) is not int or not 0 <= x <= width-w
                or not 0 <= y <= width*3//4-h):
            raise ValueError("Invalid visible pixel bounds")


def attach_views(rows, source):
    """Attach offline observations only to the very same physical reset."""
    with source.open(encoding="utf-8") as stream:
        records = {}
        for line in stream:
            record = json.loads(line)
            key = record["id"]
            if key in records or key not in TARGETS:
                raise ValueError(f"Duplicate or unknown station {key}")
            records[key] = record
    for row in rows:
        key = row["id"]
        record = records.get(key)
        if not record or not row["motion"].get("physical_reset_sha256"):
            raise ValueError(f"Missing view audit or physical identity for {key}")
        cameras, width = record["cameras"], record["width"]
        secondary = record.get("secondary", {})
        if ("groups" in record and record["groups"] != ([0, 1, 2] if key.startswith("S") else None)):
            raise ValueError(f"Unexpected ray geometry groups for {key}")
        if (record["seed"] != row["seed"] or record["body"] != TARGETS[key]
                or record["segments"] != SEGMENTS.get(key, [])
                or secondary.get("body") != SECONDARY.get(key)
                or record["physical_reset_sha256"] != row["motion"]["physical_reset_sha256"]
                or type(width) is not int or width < 4 or width % 4
                or set(cameras) not in ({"head", "wrist"}, {"head", "left_wrist", "right_wrist"})
                or not set(row["changes"]) <= set(cameras)
                or (secondary and secondary["cameras"].keys() != cameras.keys())):
            raise ValueError(f"Mismatched view audit for {key}")
        for group in (record, secondary):
            for view in group.get("cameras", {}).values():
                validate_view(view, width)
        row["visibility"] = record


def sensitivity(rows, sources):
    """Compare the same rays resampled at several pixel pitches for each camera."""
    if not sources or not rows or any("visibility" not in row for row in rows):
        raise ValueError("Provide the main --visibility file before adding comparison widths")
    tables = [[r["visibility"] for r in rows]]
    for source in sources:
        trials = [dict(row) for row in rows]
        attach_views(trials, source)
        tables.append([r["visibility"] for r in trials])
    widths = [table[0]["width"] for table in tables]
    if len(widths) != len(set(widths)) or any(
            item["width"] != w for w, table in zip(widths, tables) for item in table):
        raise ValueError("Choose distinct fixed camera widths")
    changes = Counter()
    for i, row in enumerate(rows):
        main = row["visibility"]
        if any(t[i].get("groups") != main.get("groups") for t in tables):
            raise ValueError("Different geometry filters at the same station")
        for side in ("primary", "secondary") if "secondary" in main else ("primary",):
            sets = [t[i]["cameras"] if side == "primary" else t[i][side]["cameras"] for t in tables]
            if any(set(group) != set(sets[0]) for group in sets):
                raise ValueError(f"Different named cameras for {row['id']}")
            for cam, result in sets[0].items():
                counts = {str(w): [group[cam]["visible_px"], group[cam]["silhouette_px"]]
                          for w, group in sorted(zip(widths, sets))}
                result["resolution_px"] = counts
                flags = {"visible" if v else "obscured" if n else "empty" for v, n in counts.values()}
                changes["views"] += 1
                changes["variable" if len(flags) > 1 else next(iter(flags))] += 1
    return dict(widths=sorted(widths), **changes)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--cells", nargs="+", choices=sorted(TARGETS))
    p.add_argument("--width", type=int, default=320)
    p.add_argument("--seed", type=int, default=4, help="Everyday seed only")
    args = p.parse_args()
    if args.width < 4 or args.width % 4:
        p.error("Expected a 4:3 image with a positive integer height")
    rows = catalog()
    if {r["id"] for r in rows} != set(TARGETS):
        p.error("Update target selection to match registered scenes")
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x", encoding="utf-8") as stream:
        for row in rows:
            if args.cells and row["id"] not in args.cells:
                continue
            result = sample(row, args.width, args.seed)
            print(json.dumps(result, allow_nan=False), file=stream, flush=True)
            print(row["id"], {k: v["visible_px"] for k, v in result["cameras"].items()}, flush=True)


if __name__ == "__main__":
    main()
