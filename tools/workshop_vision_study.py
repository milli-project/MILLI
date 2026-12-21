"""Audit paired PiPER vision runs offline, including the actual delivered RGB bytes.

Each input is an eval output folder. To use per-task shards, give all folders
for a track, optionally selecting e.g. runs/variant/inspect from a larger run.
"""

import argparse
import json
from collections import Counter
from hashlib import sha256
from pathlib import Path
from statistics import median

from PIL import Image

from milli_panel import LEVELS, workshop

TASKS = ("inspect", "recover")
SEEDS = tuple(range(5))
EXTRA = (71, 89, 97, 101, 113)
LIGHTS = {"bright": "visual-v1-light-s22", "dim": "visual-v1-light-s25"}
PROTOCOL = {
    "observation": "rgb_proprio",
    "command": "pose_base",
    "width": 640,
    "stride": 25,
    "hz": 50,
    "horizon": 750,
    "cameras": ["head", "wrist"],
    "maximum_chunk": 12,
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def verify_images(folder, key, episode):
    task, level, seed = key
    path = folder / task / level / str(seed) / "rgb"
    frames = {}
    for receipt in episode["rgb_reads"]:
        t, exp, name = receipt["tick"], receipt["exposure_tick"], receipt["camera"]
        require(
            0 <= t < episode["steps"] and exp == t - t % 25 and name in PROTOCOL["cameras"],
            f"Invalid exposure at {key}, tick {t}",
        )
        filename = f"{name}-{exp}.png"
        if filename not in frames:
            with Image.open(path / filename) as image:
                require(image.mode == "RGB" and image.size == (640, 480), f"Invalid frame at {key}")
                frames[filename] = sha256(image.tobytes()).hexdigest()
        require(frames[filename] == receipt["rgb_sha256"], f"Changed pixels at {key}, {filename}")
    require("head-0.png" in frames, f"Missing head frame at {key}")
    if task == "inspect" and episode["metrics"]["success"]:
        require(all(f"wrist-{i}.png" in frames for i in (75, 125, 175)), f"Incomplete scan at {key}")
    return frames


def load_track(paths, track):
    """Require a full grid. Keep all failures in the denominator."""
    renderer = "mujoco" if track == "native" else "cycles"
    agent = "make" if track in ("native", "original") else "make_cycles"
    sparse = track not in ("native", "eager")
    subsets = {"extra": EXTRA, "eager": (2,), **{mode: (71, 113) for mode in LIGHTS}}
    seeds = subsets.get(track, SEEDS)
    levels = ("hard",) if track in subsets else LEVELS
    expected = {(t, l, s) for t in TASKS for l in levels for s in seeds}
    results = {}
    for folder in paths:
        only = None
        if not (folder / "summary.json").is_file() and folder.name in TASKS:
            only, folder = folder.name, folder.parent
        summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        require(
            summary["agent"] == "milli_panel.workshop.vision:" + agent
            and summary["renderer"] == renderer
            and bool(summary.get("on_demand")) == sparse,
            f"Wrong agent or backend in {folder}",
        )
        with (folder / "episodes.jsonl").open(encoding="utf-8") as file:
            for r in map(json.loads, file):
                cfg = r["config"]
                task = cfg["task"].removeprefix("workshop/")
                if only and only != task:
                    continue
                layout = cfg["random_layout"]
                key = task, layout["placement"]["difficulty"], r["seed"]
                require(key not in results and key in expected, f"Unexpected or duplicate {key}")
                require(
                    cfg["task"] == "workshop/" + task
                    and layout["seed"] == r["seed"]
                    and cfg["version"] == workshop.VERSION
                    and cfg["arm"] == "piper"
                    and cfg["renderer"] == renderer
                    and all(cfg["protocol"][k] == v for k, v in PROTOCOL.items()),
                    f"Protocol mismatch at {key}",
                )
                if renderer == "cycles":
                    require(
                        cfg["protocol"]["samples"] == 4
                        and cfg["visual_profile"] == LIGHTS.get(track, "legacy"),
                        f"Wrong optical profile at {key}",
                    )
                if sparse:
                    require(cfg["exposure_mode"] == "mounted-on-demand-v1", f"Wrong RGB mode at {key}")
                m = r["metrics"]
                reason = (
                    m["fault"]
                    or m["failure"]
                    or r.get("policy_diagnostics", {}).get("abstention")
                    or ("timeout" if not m["success"] else "")
                )
                signals = (
                    ("bin_error_mm", "peak_single_post_N", "good_displacement_mm")
                    if task == "inspect"
                    else ("peak_socket_N", "last_grip_gap_mm", "lateral_error_mm", "depth_mm")
                )
                frames = verify_images(folder, key, r) if sparse else {}
                results[key] = dict(
                    task=task,
                    level=key[1],
                    seed=key[2],
                    model_sha=layout["model_sha"],
                    success=m["success"],
                    failure=reason,
                    steps=r["steps"],
                    valid_geometry=m["geometry"]["valid"],
                    action_sha256=r["action_sha256"],
                    observation_chain=r["observation_chain"],
                    rgb_sha256=frames,
                    metrics_sha256=sha256(
                        json.dumps(m, sort_keys=True, allow_nan=False).encode()
                    ).hexdigest(),
                    **{k: m[k] for k in signals},
                )
    require(results.keys() == expected, f"Missing {track} cases: {sorted(expected - results.keys())}")
    return results


def compare(tracks):
    common = 0
    for key, current in tracks["adapted"].items():
        for variant in ("native", "original"):
            require(current["model_sha"] == tracks[variant][key]["model_sha"], f"Physics mismatch at {key}")
        # The scan trajectory is fixed until perception accepts or abstains.
        before = tracks["original"][key]["rgb_sha256"]
        after = current["rgb_sha256"]
        for name in before.keys() & after.keys():
            require(before[name] == after[name], f"Input changed at {key}, {name}")
            common += 1
        if key in tracks["eager"]:
            for field in ("model_sha", "steps", "action_sha256", "metrics_sha256"):
                require(tracks["eager"][key][field] == current[field], f"Eager mismatch at {key}, {field}")
    for mode in LIGHTS:
        for key, row in tracks.get(mode, {}).items():
            base = tracks["extra"][key]
            require(base["model_sha"] == row["model_sha"], f"Relighting changed the model at {key}")
            require(
                base["rgb_sha256"]["head-0.png"] != row["rgb_sha256"]["head-0.png"],
                f"No visible lighting change at {key}",
            )
    return common


def summarize(rows):
    scores = {}
    for task in TASKS:
        for level in LEVELS:
            group = [r for r in rows if r["task"] == task and r["level"] == level]
            if not group:
                continue
            successful = [r for r in group if r["success"]]
            key = "bin_error_mm" if task == "inspect" else "peak_socket_N"
            values = [r[key] for r in successful]
            scores[task + "/" + level] = {
                "successes": len(successful),
                "episodes": len(group),
                "failures": dict(Counter(r["failure"] for r in group if not r["success"])),
                "metric_on_success": key,
                "median": median(values) if values else None,
                "maximum": max(values, default=None),
            }
    return scores


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    names = ("native", "original", "adapted", "extra", "eager")
    for track in names:
        parser.add_argument("--" + track, type=Path, nargs="+", required=True)
    for name in LIGHTS:
        parser.add_argument("--" + name, type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    runs = {k: load_track(getattr(args, k), k) for k in (*names, *LIGHTS) if getattr(args, k)}
    shared = compare(runs)
    study = {
        "version": workshop.VERSION,
        "protocol": PROTOCOL,
        "cycles_samples": 4,
        "identical_shared_exposures": shared,
        "tracks": {},
    }
    for track, cases in runs.items():
        rows = [cases[k] for k in sorted(cases)]
        study["tracks"][track] = {
            "renderer": "mujoco" if track == "native" else "cycles",
            "visual_profile": None if track == "native" else LIGHTS.get(track, "legacy"),
            "agent": "make" if track in ("native", "original") else "make_cycles",
            "on_demand": track not in ("native", "eager"),
            "scores": summarize(rows),
            "episodes": rows,
        }
        print(track, sum(r["success"] for r in rows), "/", len(rows), flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x", encoding="utf-8") as output:
        print(json.dumps(study, indent=2, allow_nan=False), file=output)


if __name__ == "__main__":
    main()
