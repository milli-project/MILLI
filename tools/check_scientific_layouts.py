"""Reproduce the Scientific multi-seed installation gate from a clean checkout.

Run with python -m tools.check_scientific_layouts --out NEW_DIR --jobs 8
This tests an unproductive hold, not the controller's task success rate.
"""

import argparse
import contextlib
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys
import numpy as np

import milli_sim
from engine.milli_robots import resolve
from engine.milli_scientific.workcells.placement import installations
from engine.milli_scientific.workcells.registry import ROBOTS


def probe(key, robot, seeds):
    paired = ROBOTS[key] == "dual_piper" and not resolve(robot).dual
    rows = []
    with milli_sim.environment(
        key, robot=robot, paired=paired, observation="proprio", horizon=1, spatial=True
    ) as (_, env):
        for seed in seeds:
            obs, _ = env.reset(seed=seed)
            rig = env.manifest["installation"]
            gap = obs["target_gripper"]
            if len(gap) != (2 if paired or resolve(robot).dual else 1):
                raise ValueError("wrong arm count")
            u = np.column_stack((obs["target_q"].reshape(len(gap), -1), gap)).ravel()
            _, reward, done, truncated, _ = env.step(u)
            info = env.report()
            visible = json.loads((env.path / "surfaces-50-0.1.json").read_text())[
                "visible"
            ]
            good = (
                info["ticks"] == 40
                and reward == 0
                and truncated
                and not done
                and info["geometry"]["valid"]
                and info["mesh"]["valid"]
                and visible["valid"]
            )
            if not good:
                raise ValueError(f"failed hold at seed {seed}")
            rows.append(
                dict(
                    seed=seed,
                    model=env.manifest["model_sha"],
                    installation=rig,
                    state=info["state"],
                    action=info["action_hash"],
                    valid=True,
                )
            )
    return rows


def check(job):
    key, robot, seeds, out = job
    basename = f"{key}_{robot}"
    status = dict(key=key, robot=robot, passed=False)
    with (out / (basename + ".log")).open("x") as log, contextlib.redirect_stdout(log):
        try:
            rows = probe(key, robot, seeds)
            if rows != probe(key, robot, seeds[::-1])[::-1]:
                raise ValueError("seed order dependence")
            if len(set(r["model"] for r in rows)) != len(seeds):
                raise ValueError("identical compiled placements")
            status.update(passed=True, checks=rows)
        except Exception as exc:
            status["error"] = repr(exc)
    (out / (basename + ".json")).write_text(
        json.dumps(status, indent=2, allow_nan=False)
    )
    return status


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--seeds", type=int, nargs="+", default=[11, 29])
    p.add_argument("--tasks", choices=tuple(ROBOTS), nargs="+")
    a = p.parse_args()
    if a.jobs < 1 or len(set(a.seeds)) < 2 or len(set(a.seeds)) != len(a.seeds):
        p.error("select at least two distinct seeds and a positive job count")
    a.out.mkdir(parents=True, exist_ok=False)
    jobs = [
        (*name.split("/"), a.seeds, a.out)
        for name in sorted(installations())
        if not a.tasks or name[:3] in a.tasks
    ]
    with ProcessPoolExecutor(a.jobs) as pool:
        failures = [row for row in pool.map(check, jobs) if not row["passed"]]
    for f in failures:
        print(f, file=sys.stderr)
    print(
        f"{len(jobs) - len(failures)}/{len(jobs)} installations passed, seeds {a.seeds} checked in both orders"
    )
    return int(bool(failures))


if __name__ == "__main__":
    sys.exit(main())
