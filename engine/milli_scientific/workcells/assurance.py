"""Consolidate verified independent evidence. Fails if a record is stale or incomplete."""

import argparse
import json
from pathlib import Path
import importlib
from hashlib import sha256
import numpy as np
from PIL import Image
from .benchtest import dump, WORK
from .verification import TASKS, check_evaluation, verify_pack, ensure
from .grading import load
from .recording import check_optics
from engine.milli_robots.signals import plain


def read(path):
    return json.loads(Path(path).read_text())


def same(a, b, msg):
    ensure(a == b, msg)


def dense(path, ep):
    report = read(path / "surfaces-2000-0.1.json")
    same(report["state_hash"], ep["state_hash"], "stale motion")
    same(report["physics"], ep["identity"]["compiled"], "stale assembly")
    parts = {}
    for k in ("visible", "collision"):
        r = report[k]
        same(r["frames"], ep["geometry"]["steps"] + 1, "dense frame count")
        same((r["hz"], r["limit_mm"]), (2000, 0.1), "sampling")
        ensure(r["valid"] and r["violation"] is None and not r["open_crossings"], "surface breach")
        parts[k] = [r["scene_parts"], r["open_surfaces"], r["robot_parts"]]
    return parts


def replay_checks(path, original, ep, raw):
    r = read(path / "exact.json")
    same(r["state"], ep["state_hash"], "replay state")
    same(r["action"], ep["action_hash"], "replay actions")
    same(r["identity"], ep["identity"]["compiled"], "replay model")
    same(r["steps"], ep["geometry"]["steps"], "replay duration")
    ensure(
        r["passed"] and len(r["checks"]) == 13 and all(r["checks"].values()),
        "recorded comparison failed",
    )
    if raw:
        for name in ["episode.npz", "dense.npz", "measure.npz"]:
            with np.load(path / name) as q, np.load(original / name) as a:
                same(q.files, a.files, "file contents")
                for field in q.files:
                    v, x = q[field], a[field]
                    ensure(v.dtype == x.dtype and np.array_equal(v, x), f"{name} {field}")
    return len(r["checks"])


def instrument_checks(p, ep):
    """A 240 px auxiliary sensor uses its device model even when mounted RGB uses Cycles."""
    import mujoco as mj
    from .skin import reopen

    captures = [q for q in ep["captures"] if "K" not in q["lens"]]
    if not captures:
        return
    b, _ = reopen(p)
    with np.load(p / "episode.npz", allow_pickle=False) as f:
        q, v, u = f["states"], f["velocity"], f["ctrls"]
    same(sha256(q.tobytes()).hexdigest(), ep["state_hash"], "instrument pose history")
    for cap in captures:
        t, name = cap["tick"], cap["lens"]["name"]
        ensure(name in getattr(b.scene, "ports", ()) and 0 <= t < len(q), "instrument channel")
        d = b.d
        d.qpos[:] = q[t]
        d.qvel[:] = v[t]
        d.ctrl[:] = u[t]
        d.time = t / b.hz
        mj.mj_forward(b.m, d)
        a, lens = b.scene.expose(b.m, d, name)
        same(plain(lens), cap["lens"], "instrument calibration")
        with Image.open(p / cap["file"]) as photo:
            ensure(np.array_equal(a, np.asarray(photo)), "instrument exposure differs from replay")


def capture_checks(p, ep):
    check_optics(p, ep)
    seen = set()
    errors = []
    for capture in ep["captures"]:
        frame = capture["file"]
        ensure(frame not in seen and Path(frame).name == frame, "exposure identity")
        seen.add(frame)
        with Image.open(p / frame) as image:
            pix = np.asarray(image)
        if "K" in capture["lens"]:
            same(pix.shape, (480, 640, 3), "RGB")
            ensure(np.std(pix) > 4.0, "no contrast in RGB")
        else:
            same(pix.shape, (240, 240), "profiler")
        if ep.get("observation_backend") == "cycles" and "K" in capture["lens"]:
            raw = p / "optics" / frame
            exp = read(raw.with_suffix(".json"))
            same(exp["tick"], capture["tick"], "exposure timing")
            same(exp["lens"], capture["lens"], "calibration")
            same(exp["samples"], ep["samples"], "Cycles sample budget")
            if "visual_profile" in exp:
                same(exp["visual_profile"], ep.get("visual_profile"), "Cycles appearance")
            same(exp["sha256"], sha256(raw.read_bytes()).hexdigest(), "frame digest")
            ensure(0 <= exp["max_projection_error_px"] < 0.002, "extrinsics")
            with Image.open(raw) as f:
                ensure(np.array_equal(pix, np.asarray(f.convert("RGB"))), "exposure changed")
            errors.append(exp["max_projection_error_px"])
    ensure(seen, "empty observations")
    if ep.get("observation_backend") == "cycles":
        instrument_checks(p, ep)
    return dict(frames=len(seen), max_projection_error_px=max(errors, default=None))


def controls(ep, root):
    k = ep["key"]
    inv = read(root / f"{k}-inventory.json")
    same(inv["identity"], ep["identity"]["compiled"], "inventory")
    ensure(not inv["identical"] and not inv["inside"], "redundant shape")
    qa = read(root / f"{k}-geometry.json")
    same(qa["state"], ep["state_hash"], "obstruction reference")
    control = qa["negative_control"]
    ensure(control["detected"] and control["clear"], "obstruction")
    faults = read(root / f"{k}-faults.json")
    same(faults["source"], ep["state_hash"], "fault reference")
    ensure(
        faults["cases"] and all(x["expected"] == x["observed"] for x in faults["cases"]),
        "boundary suite",
    )
    return dict(
        boundaries=len(faults["cases"]),
        obstruction_depth_mm=control["collision"]["depth_mm"],
        active=inv["active"],
    )


def validate(root, replay, verify, *, raw=True):
    results = []
    tests = {}
    for spec in TASKS:
        path = root / spec["key"]
        ep = verify_pack(path)
        station = ep["key"]
        same(
            [station, ep["seed"], ep["params"], ep["variant"]],
            [spec["station"], spec["seed"], spec["params"], spec["variant"]],
            "conditions",
        )
        module = importlib.import_module("." + WORK[station][0], __package__)
        tr = load(path / "measure.npz")
        # Any constants derived during binding are supplied by a fresh compiled scene.
        from .skin import reopen

        fresh, _ = reopen(path)
        verdict = plain(module.score(tr, fresh.scene))
        check_evaluation(ep, verdict)
        same(verdict["pass_task"], spec["pass"], "expected outcome")
        if spec["key"].endswith("_00"):
            tests[station] = controls(ep, verify)
        g = ep["geometry"]
        item = dict(
            run=path.name,
            key=station,
            model=ep["identity"]["compiled"],
            state=ep["state_hash"],
            action=ep["action_hash"],
            steps=g["steps"],
            duration_s=ep["physics_s"],
            contacts=g["contact_steps"],
            self_contacts=g["self_contact_steps"],
            peak_robot_depth_mm=g["max_depth_mm"],
            peak_normal_N=g["max_normal_N"],
            observations=capture_checks(path, ep),
            parts=dense(path, ep),
            exact_fields=replay_checks(replay / path.name, path, ep, raw),
            score=verdict,
        )
        results.append(item)
        print(path.name, verdict["pass_task"], g["steps"], item["exact_fields"], flush=True)
        del fresh, tr
    return dict(
        episodes=len(results),
        completed=sum(x["score"]["pass_task"] for x in results),
        steps=sum(x["steps"] for x in results),
        frames=sum(x["steps"] + 1 for x in results),
        fields=sum(x["exact_fields"] for x in results),
        controls=tests,
        records=results,
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("replay", type=Path)
    p.add_argument("reports", type=Path)
    p.add_argument(
        "--summary-only", action="store_true", help="trust exact.json for archived raw replays"
    )
    a = p.parse_args()
    report = validate(a.root, a.replay, a.reports, raw=not a.summary_only)
    dump(a.reports / "suite-results.json", report)
    print("confirmed", report["episodes"], report["steps"], report["fields"], flush=True)


if __name__ == "__main__":
    main()
