"""Revalidate supplemental trials. Cache exact and dense passes only under the original state."""

import argparse
import importlib
from pathlib import Path
import numpy as np
from .verification import check_evaluation, ensure, verify_pack, exact_replay, digest
from .skin import verify, reopen
from .benchtest import dump, WORK
from .grading import load
from .assurance import dense, replay_checks, read, same, capture_checks
from engine.milli_robots.signals import plain


def verify_one(row, replays, *, build):
    ep = verify_pack(row)
    key = ep["key"]
    if (row / "verdict.json").exists():
        meta = read(row / "verdict.json")
        orig = meta["spec"]
        same(
            [orig["station"], orig["key"], orig["variant"], orig["seed"]],
            [key, row.name, ep["variant"], ep["seed"]],
            "test conditions",
        )
        same(meta["state"], ep["state_hash"], "case identity")
        ensure(meta["valid"], "unexpected rejection")
        same(meta["score"], ep["evaluation"], "verdict")
    if not (row / "surfaces-2000-0.1.json").exists() and build:
        verify(row, 2000, False, 0.1)
    counts = dense(row, ep)
    replica = replays / row.name
    if build and not (replica / "exact.json").exists():
        exact_replay(row, replica)
    n = replay_checks(replica, row, ep, True)
    b, _ = reopen(row)
    module = importlib.import_module("." + WORK[key][0], __package__)
    grade = plain(module.score(load(row / "measure.npz"), b.scene))
    check_evaluation(ep, grade)
    ensure(grade["pass_task"], "positive task")
    with np.load(row / "dense.npz") as f:
        hash2 = digest(f["q"])
    g = ep["geometry"]
    return dict(
        key=key,
        run=row.name,
        score=grade,
        model=ep["identity"]["compiled"],
        state=ep["state_hash"],
        dense_sha256=hash2,
        action=ep["action_hash"],
        observations=capture_checks(row, ep),
        parts=counts,
        steps=g["steps"],
        duration_s=ep["physics_s"],
        exact_fields=n,
        contacts=g["contact_steps"],
        self_contacts=g["self_contact_steps"],
        peak_robot_depth_mm=g["max_depth_mm"],
        peak_normal_N=g["max_normal_N"],
    )


def batches(root, count):
    # Schedule the longest jobs first. Curved wheel meshes have the highest audit cost.
    sizes = []
    for path in root.glob("*/episode.json"):
        ep = read(path)
        cost = ep["physics_s"] * {"S26": 1, "S11": 1.66, "S05": 1.95, "S01": 6.39}[ep["key"]]
        sizes.append((cost, path.parent))
    slots = [(0, []) for _ in range(count)]
    for cost, path in sorted(sizes, reverse=True):
        i = min(range(count), key=lambda i: slots[i][0])
        t, work = slots[i]
        slots[i] = t + cost, work + [path]
    return [p for _, p in slots]


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("replays", type=Path)
    p.add_argument("--shard", nargs=2, type=int, default=(0, 1))
    p.add_argument("--build", action="store_true", help="run missing verification jobs")
    args = p.parse_args()
    i, n = args.shard
    paths = batches(args.root, n)[i]
    failed = []
    for path in paths:
        try:
            result = verify_one(path, args.replays, build=args.build)
            dump(args.replays / path.name / "assurance.json", result)
            print("confirmed", path.name, flush=True)
        except Exception:
            import traceback

            traceback.print_exc()
            failed.append(path.name)
    if failed:
        raise SystemExit(f"failed: {failed}")
