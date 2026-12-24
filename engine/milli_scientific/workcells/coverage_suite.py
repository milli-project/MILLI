"""Finite coverage of task *instructions*, independent of the primary 32-case suite.

A run can fail in sensing, control, physical integration, or grading. Never convert an
exception into a passing verdict or drop it from the denominator. Keeps full traces.
"""

from pathlib import Path
import argparse
import itertools
import json
import numpy as np
from .benchtest import setup, run, dump
from .verification import TASKS, verify_pack
from .skin import verify


def footprint(problem):
    k = problem["station"]
    module, scene = setup(k, problem["seed"], problem["variant"])
    if k == "S01":
        return scene.start % 6, scene.steps
    if k == "S05":
        return tuple(int(np.sign(q)) for q in scene.setting)
    if k == "S11":
        return scene.phase
    if k == "S26":
        return tuple(map(tuple, scene.points))
    raise ValueError(k)


def supplement():
    result = []
    occupied = {k: set() for k in ("S01", "S05", "S11", "S26")}
    for row in TASKS:
        if row["pass"]:
            occupied[row["station"]].add(footprint(row))

    def new(k, seed=0, **variant):
        spec = dict(station=k, variant=variant, params={}, seed=seed)
        key = footprint(spec)
        if key in occupied[k]:
            return False
        spec["key"] = k + "_x" + str(len(occupied[k])).zfill(2)
        occupied[k].add(key)
        result.append(spec)
        return True

    for delta in (3, -3, -2, 2, 1, -1):
        for phase in range(6):
            new("S01", start=phase, steps=delta)
    for signs in itertools.product((-1, 1), repeat=4):
        new("S05", error=(np.array([21.0, 15.0, 25.0, 15.0]) * signs).tolist())
    # Start on either side of the target. Large changes require more regrips.
    for phase in (-110.0, -98.0, -81.0, -68.0, -36.0, 12.0):
        new("S11", phase=phase)
    # The centre comes first. Exercise all 4! corner orders plus the four camera
    # calibration-window corners for the initial table position, without editing qpos.
    offsets = list(itertools.product((-3.2, 3.2), repeat=2))
    count = 0
    for seed in range(1, 1000):
        if len(occupied["S26"]) == 24:
            break
        if new("S26", seed, offset=list(offsets[count % 4])):
            count += 1
    for k, n in [("S01", 36), ("S05", 16), ("S26", 24)]:
        if len(occupied[k]) != n:
            raise RuntimeError(k)
    return result


def execute(spec, root, cycles=0):
    path = root / spec["key"]
    path.mkdir(parents=True, exist_ok=True)
    status = dict(spec=spec, valid=False)
    try:
        _, ep = run(
            spec["station"],
            path,
            spec["seed"],
            spec["variant"],
            spec["params"],
            debug=False,
            cycles=cycles,
        )
        verify(path, 50, True, 0.10)
        ep = verify_pack(path)
        status.update(
            valid=ep["evaluation"]["pass_task"], score=ep["evaluation"], state=ep["state_hash"]
        )
    except Exception as e:
        import traceback

        status.update(error=type(e).__name__, reason=str(e), trace=traceback.format_exc())
    dump(path / "verdict.json", status)
    print(
        path.name,
        status["valid"],
        status.get("reason", status.get("score", {}).get("failures")),
        flush=True,
    )
    return status["valid"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("ids", nargs="*")
    parser.add_argument("--plan", action="store_true")
    parser.add_argument("--cycles", type=int, default=0)
    parser.add_argument("--shard", type=int, nargs=2)
    args = parser.parse_args()
    specs = supplement()
    if args.ids:
        if set(args.ids) - {s["key"] for s in specs}:
            raise ValueError("unknown case")
        specs = [s for s in specs if s["key"] in args.ids]
    if args.plan:
        print(json.dumps(specs, indent=2))
        return
    if args.shard:
        i, n = args.shard
        if i < 0 or i >= n:
            raise ValueError("invalid batch")
        specs = specs[i::n]
    results = [execute(s, args.root, args.cycles) for s in specs]
    if not results or not all(results):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
