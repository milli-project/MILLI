"""Run matched short motion and idle negatives on genuine random AC-One layouts.

Use bash milli python -m tools.check_industrial_reference runs/industrial-check.json.
These are dynamics probes, not a Cycles policy evaluation or a real-world calibration.
"""
import argparse
from contextlib import closing
from hashlib import sha256
import json
import os
from pathlib import Path

import numpy as np

import milli_sim


CELLS = {1: "rj45", 2: "typec", 3: "typea", 9: "icsp", 11: "m2", 12: "rail",
         13: "terminal", 15: "spindle", 18: "gland", 21: "optics", 23: "wirepath",
         26: "microstage", 30: "datumplate"}
PROFILES = ("realistic", "reference-r1", "reference")


def probe(number, seed, delta):
    from milli_layouts import task
    from precisionbench.catalog import hold

    with closing(task(number).open("proprio", "joint", hz=200, horizon=3)) as env:
        obs, _ = env.reset(seed=seed)
        a = env.native.a
        m, d = a.m, a.d
        start = float(d.time)
        initial = hold(obs)
        t = sha256()
        records = []
        q = obs["q"].copy()
        for offset in (delta, -delta, 0.):
            command = initial.copy()
            command[0] += offset
            obs, reward, terminated, timeout, _ = env.step(command)
            if terminated or not np.isfinite(d.qpos).all() or d.warning.number.any():
                raise RuntimeError(f"Early stop or dynamics warning in {number} / {seed}")
            for field in (d.qpos, d.qvel, d.ctrl, command, obs["q"]):
                t.update(np.ascontiguousarray(field).tobytes())
            pairs = sorted([m.geom(int(i)).name for i in c.geom] for c in d.contact)
            records.append(dict(contacts=int(d.ncon), min_distance_mm=min(
                (float(c.dist * 1000) for c in d.contact), default=None),
                contact_pair_hash=sha256(json.dumps(pairs).encode()).hexdigest(),
                max_joint_change_rad=float(np.max(np.abs(obs["q"] - q))),
                reward=float(reward)))
        report = env.report()
        if not timeout or report["strict"] or report["fault"]:
            raise RuntimeError(f"Failed idle / small motion negative in {number} / {seed}")
        return dict(integrator_steps=round((d.time - start) / m.opt.timestep),
                    state_digest=t.hexdigest(), trace=report.get("integrator_trace"),
                    strict=bool(report["strict"]), observations=records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--cells", type=int, nargs="+", choices=tuple(CELLS), default=list(CELLS))
    args = parser.parse_args()
    previous = os.environ.get("MILLI_VISUAL_PROFILE")
    rows = []
    try:
        with milli_sim.session():
            for number in args.cells:
                for seed, delta in ((17, 0.), (29, .001)):
                    results = []
                    for profile in PROFILES:
                        os.environ["MILLI_VISUAL_PROFILE"] = profile
                        results.append(probe(number, seed, delta))
                    if not all(row == results[0] for row in results):
                        raise ValueError(f"Dynamics differ by profile in {number} / {seed}")
                    rows.append(dict(task=number, seed=seed, name=CELLS[number],
                                     delta_rad=delta, **results[0]))
                    print(number, seed, rows[-1]["integrator_steps"], flush=True)
    finally:
        if previous is None:
            os.environ.pop("MILLI_VISUAL_PROFILE", None)
        else:
            os.environ["MILLI_VISUAL_PROFILE"] = previous
    with args.out.open("x", encoding="utf-8") as f:
        json.dump(dict(profiles=PROFILES, hz=200, rows=rows), f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    main()
