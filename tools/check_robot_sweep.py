"""Cross-platform physical smoke test for registered MILLI task/robot pairs.

The controller holds its initial joint and jaw targets. Only the evaluator reads
the physical state, checks TCP registration and inspects the solver. No frames
are requested. The trace covers the sampled control instants, not all substeps.
"""
import argparse
from collections import Counter
from contextlib import redirect_stdout
from hashlib import sha256
from io import StringIO
import json
import math
from pathlib import Path
import sys
import time
import traceback

import numpy as np
from scipy.spatial.transform import Rotation

from examples.environment import hold
from milli_eval import domains
from milli_sim import environment
from tools.realism_physics import inspect, reset_sample
from tools.realism_state import physics, reset_identity
from tools.visual_survey import state_digest


def registered(tasks=None, robots=None):
    registry = domains.catalog(include_designs=True)
    for values, known in ((tasks, registry), (robots, {r for v in registry.values() for r in v["robots"]})):
        if values and set(values) - set(known):
            raise ValueError(f"Unregistered selection {sorted(set(values) - set(known))}")
    jobs = [(key, robot, record["domain"]) for key, record in registry.items()
            if not tasks or key in tasks for robot in record["robots"] if not robots or robot in robots]
    if not jobs:
        raise ValueError("No registered pair in the selection")
    return jobs


def residuals(env, sides, obs):
    """Compare base-relative xyzw TCP observations to FK at the same joints."""
    joint_groups = np.split(obs["q"], len(sides))
    poses = np.asarray(obs["tcp"]).reshape(len(sides), 7)
    delta = []
    for side, q, tcp in zip(sides, joint_groups, poses, strict=True):
        p, r = env.forward(q, side)
        if not np.isclose(np.linalg.norm(tcp[3:]), 1., rtol=0, atol=1e-6):
            raise ValueError(f"Invalid TCP quaternion on {side}")
        rotation = Rotation.from_quat(tcp[3:]).as_matrix()
        angle = Rotation.from_matrix(rotation @ np.asarray(r).T).magnitude()
        delta.append([np.linalg.norm(tcp[:3]-p)*1000., math.degrees(angle)])
    return np.max(delta, axis=0)


def run(task, robot, domain, seed, steps):
    hz = 50 if domain == "scientific" else 20
    with environment(task_id=task, robot=robot, observation="proprio", command="joint",
                     horizon=steps, hz=hz) as (_, env):
        obs, _ = env.reset(seed=seed)
        port = env.interface()
        if (port.robot, port.task_id, port.hz, port.horizon) != (robot, task, hz, steps):
            raise ValueError(f"Different registered interface {port}")
        m, d = physics(getattr(env, "native", env))
        identity = reset_identity(m, d)
        digest = sha256()
        action = hold(obs)
        if not env.action_space.contains(action):
            raise ValueError("Initial hold command outside action limits")
        digest.update(action.tobytes())
        start = float(d.time)
        initial = np.array(obs["q"], copy=True)
        target = np.array(obs["target_q"], copy=True)
        target_gap = float(np.max(np.abs(initial-target)))
        terminated = truncated = False
        samples, errors, movement = [], [], []
        for i in range(steps+1):
            if i:
                obs, _, terminated, truncated, _ = env.step(action.copy())
            digest.update(state_digest(obs).encode("ascii"))
            samples.append(inspect(m, d, digest) if i else reset_sample(m, d, digest))
            movement.append(float(np.max(np.abs(obs["q"]-initial))))
            errors.append(residuals(env, port.active_sides, obs))
            if not math.isclose(d.time-start, i/hz, rel_tol=0., abs_tol=1e-7):
                raise RuntimeError("Simulator time differs from the requested control clock")
            if terminated or truncated:
                break
        report = env.report()
        if not (terminated or truncated):
            raise ValueError("Episode still active at horizon")
        manifest = getattr(env, "manifest", None) or {}
        peak = max(samples, key=lambda s: s["deepest_mm"])
        return dict(sides=list(port.active_sides), cameras=[m.cam(i).name for i in range(m.ncam)],
                    reset_method="mj_forward-copy", reset_normal_N=samples[0]["peak_normal_N"],
                    reset_depth_mm=samples[0]["deepest_mm"],
                    hz=hz, timestep_s=m.opt.timestep, steps=len(samples)-1, attempt=manifest.get("attempt"),
                    trace=digest.hexdigest(), physical_reset_sha256=identity,
                    max_depth_mm=peak["deepest_mm"], deepest_pair=peak["pair"],
                    max_normal_N=max(s["peak_normal_N"] for s in samples),
                    fk_position_mm=float(np.max(errors, axis=0)[0]),
                    fk_angle_deg=float(np.max(errors, axis=0)[1]),
                    initial_target_gap_rad=target_gap,
                    standby_lifted=manifest.get("placement", {}).get("standby_lifted", []),
                    joint_drift_rad=max(movement), fault=str(report.get("fault") or ""),
                    strict=bool(report["strict"]), terminated=bool(terminated), truncated=bool(truncated))


def write(out, jobs, seed, steps):
    out.parent.mkdir(parents=True, exist_ok=True)
    statuses = Counter()
    with out.open("x", encoding="utf-8") as stream:
        for task, robot, domain in jobs:
            start = time.monotonic()
            info = dict(task=task, robot=robot, domain=domain, seed=seed, horizon=steps)
            try:
                with redirect_stdout(StringIO()):
                    result = run(task, robot, domain, seed, steps)
                json.dumps(result, allow_nan=False)
            except Exception as exc:
                status = "error"
                info.update(error=type(exc).__name__, message=str(exc))
                traceback.print_exc()
            else:
                info.update(result)
                status = ("unexpected_success" if result["strict"] else "fault" if result["fault"]
                          else "early_stop" if result["steps"] != steps else "complete")
            info.update(status=status, wall_s=round(time.monotonic()-start, 3))
            print(json.dumps(info, allow_nan=False), file=stream, flush=True)
            print(task, robot, status, info["wall_s"], flush=True)
            statuses[status] += 1
    print(dict(statuses), flush=True)
    return int(statuses["complete"] != len(jobs))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--steps", type=int, default=5)
    p.add_argument("--robots", nargs="+")
    p.add_argument("--tasks", nargs="+")
    args = p.parse_args()
    if args.steps < 1 or args.seed < 0:
        p.error("Expected a positive step count and a non-negative seed")
    return write(args.out, registered(args.tasks, args.robots), args.seed, args.steps)


if __name__ == "__main__":
    sys.exit(main())
