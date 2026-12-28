"""Check matched household opening trials and render paired head-camera studies."""
import argparse
from contextlib import closing
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

from engine.visual_profile import light_seed, profile, stamp
from milli_sim import environment
from tools.realism_state import reset_identity
from tools.study_furniture_opening import BRAKES, CASES, COLUMNS, DURATION, RELEASE, summarize


def validate(path):
    record = json.loads(path.read_bytes())
    dt = record["step_s"]
    with np.load(path.with_suffix(".npz"), allow_pickle=False) as npz:
        trace, q = npz["trace"], npz["q"]
        if tuple(npz["columns"]) != COLUMNS:
            raise ValueError(f"Column mismatch at {path}")
    if (record["steps"] != len(q) or trace.shape != (round(DURATION/dt), len(COLUMNS))
            or len(trace) != len(q) or sha256(q.data).hexdigest() != record["q_sha256"]
            or sha256(trace.data).hexdigest() != record["trace_sha256"]
            or not np.isfinite(q).all() or not np.isfinite(trace).all()):
        raise ValueError(f"Damaged trace {path}")
    np.testing.assert_allclose(trace[:, 0], dt*np.arange(len(trace)), rtol=0., atol=1e-12)
    if (abs(trace[:, 4]).max() > record.get("hinge_capacity_Nm", .4)
            or abs(trace[:, 3]).max() > .06 or trace[trace[:, 0] >= RELEASE, 4].any()
            or (record["latched"] and trace[:, 3].any())):
        raise ValueError(f"Wrong load envelope at {path}")
    if summarize(trace) != record["metrics"]:
        raise ValueError(f"Metrics mismatch at {path}")
    if "brake" in record:
        b = record["brake"]
        if (b["rated_Nm"] != BRAKES[b["grade"]] or b["peak_Nm"] > b["rated_Nm"] + 1e-8
                or b["friction_work_mJ"] > 1e-3
                or b["holds_40"] != bool((trace[trace[:, 0] >= RELEASE, 2] >= np.deg2rad(40)).all())):
            raise ValueError(f"Invalid hinge response at {path}")
    for view in record["views"]:
        t, angle = trace[view["step"], [0, 2]]
        if (t != view["time_s"] or np.rad2deg(angle) != view["opening_deg"]
                or set(view["head"]) != set(record["contents"])):
            raise ValueError(f"Wrong sensor clock at {path}")
    return record, trace, q


def inventory(root):
    tracks = []
    reset = {}
    for directory in ("natural", "refined", "brakes"):
        paths = sorted((root/directory).glob("*.json"))
        if not paths:
            raise ValueError(f"Missing trials in {directory}")
        for path in paths:
            r, _, _ = validate(path)
            identity = (r["cell"], r["seed"])
            if reset.setdefault(identity, r["initial"]) != r["initial"]:
                raise ValueError(f"Mixed resets: {identity}")
            r["archive"] = path.relative_to(root).as_posix()
            r["visible"] = [dict(time_s=v["time_s"], opening_deg=v["opening_deg"],
                                 pixels={k: s["visible_px"] for k, s in v["head"].items()})
                            for v in r.pop("views")]
            r.setdefault("hinge_capacity_Nm", .4)
            tracks.append(r)
    matched = {}
    for r in tracks:
        if r["archive"].startswith("brakes/"):
            group = ("brakes", r["seed"], r["step_s"], r["hinge_capacity_Nm"])
            condition = r.get("brake", {}).get("grade", "original")
        else:
            group = ("furniture", r["cell"], r["seed"])
            condition = (r["step_s"], r["latched"], r["raised"])
        series = matched.setdefault(group, {})
        if condition in series:
            raise ValueError(f"Duplicate {group}, {condition}")
        series[condition] = r["trace_sha256"]
    for group, series in matched.items():
        if group[0] == "brakes":
            required = {"original", *BRAKES}
            _, seed, dt, capacity = group
            if capacity == .4 and dt in (.0005, .00025):
                control = matched["furniture", "chest-stocked", seed][dt, False, False]
                if series.get("original") != control:
                    raise ValueError("Independent nominal repeats must agree")
        else:
            required = {(dt, closed, raised) for dt in (.0005, .00025)
                        for closed, raised in ((True, False), (False, False), (False, True))}
        if set(series) != required:
            raise ValueError(f"Missing condition in {group}")
    return tracks


# Same time, same seed, same camera for both arms of each comparison.
COMPARISONS = {
    "cabinet-stocked": (31, [
        "natural/cabinet-stocked-31-1-rotated.json",
        "natural/cabinet-stocked-31-1-rotated-clear.json",
    ]),
    "chest-stocked": (4, ["brakes/4-1-0.40-original.json", "brakes/4-1-0.40-nominal.json"]),
}


def pictures(root, dest, width, samples, threads):
    if profile() != "reference" or light_seed() is not None:
        raise ValueError("Use the unseeded reference visual profile")
    dest.mkdir(parents=True, exist_ok=False)
    for cell, (seed, inputs) in COMPARISONS.items():
        with environment("life/"+cell, observation="proprio", command="joint", hz=20, horizon=1) as (_, env):
            from milli_living.render import Renderer
            env.reset(seed=seed)
            m, d = env.m, env.d
            start = reset_identity(m, d)
            replay = mj.MjData(m)
            frames = []
            with closing(Renderer(m, env.task.arm, env.scene, width, samples, threads)) as camera:
                for index, filename in enumerate(inputs):
                    result, trace, history = validate(root/filename)
                    if (start != result["initial"] or env.manifest["model_sha"] != result["model"]
                            or result["seed"] != seed or result["cell"] != cell):
                        raise ValueError("Different scene")
                    np.testing.assert_array_equal(history[0], d.qpos)
                    for seconds in (0., 1.75, 2.75, 3.55):
                        j = round(seconds/result["step_s"])
                        replay.qpos[:] = history[j]
                        mj.mj_forward(m, replay)
                        head, = (p for p in env.rig.poses(replay) if p["name"] == "head")
                        rgb = camera.frame(replay, head)
                        png = f"{cell}-{index}-{j}.png"
                        Image.fromarray(rgb).save(dest/png)
                        frames.append(dict(file=png, case=index, seconds=seconds,
                                           opening_deg=float(np.rad2deg(trace[j, 2])),
                                           step=j, archive=filename, rgb_sha256=sha256(rgb.data).hexdigest(),
                                           q_sha256=sha256(history[j].data).hexdigest()))
                        print(png, frames[-1]["opening_deg"], flush=True)
            if frames[0]["rgb_sha256"] != frames[4]["rgb_sha256"]:
                raise ValueError("Same reset gave two different photographs")
            result = dict(cell=cell, width=width, samples=samples, seed=seed,
                          profile=stamp(cell=cell), frames=frames)
            (dest/(cell+".json")).write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--render", type=Path)
    group.add_argument("--summary", type=Path)
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--samples", type=int, default=16)
    p.add_argument("--threads", type=int, default=3)
    args = p.parse_args()
    if args.render:
        pictures(args.root.resolve(), args.render.resolve(), args.width, args.samples, args.threads)
    else:
        tracks = inventory(args.root)
        with args.summary.open("x") as file:
            json.dump(tracks, file, separators=(",", ":"), allow_nan=False)
            file.write("\n")
        print(len(tracks), "recordings")


if __name__ == "__main__":
    main()
