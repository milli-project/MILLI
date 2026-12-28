"""Paired actuator probes and contact diagnostics; no control policy is evaluated."""
import argparse
from contextlib import contextmanager
import copy
import hashlib
import json
import os
from pathlib import Path
import traceback

import mujoco as mj
import numpy as np
from examples.environment import hold
from milli_sim import environment
from tools.realism import catalog
from tools.realism_state import physics, reset_identity
from tools.visual_survey import state_digest


@contextmanager
def visual(name):
    old = os.environ.get("MILLI_VISUAL_PROFILE")
    os.environ["MILLI_VISUAL_PROFILE"] = name
    try:
        yield
    finally:
        if old is None:
            del os.environ["MILLI_VISUAL_PROFILE"]
        else:
            os.environ["MILLI_VISUAL_PROFILE"] = old


def inspect(m, d, digest):
    if (d.warning.number.any() or not all(np.isfinite(x).all() for x in
            (d.qpos, d.qvel, d.qacc, d.ctrl, d.efc_force, d.contact.dist))):
        raise RuntimeError("Solver warning or non-finite state")
    for x in (d.qpos, d.qvel, d.ctrl, d.contact.geom, d.contact.dist):
        digest.update(x.tobytes())
    # Contact outputs belong to the last solver evaluation in the control interval.
    forces = np.zeros(6)
    peak, depth = 0., 0.
    names = []
    for i, c in enumerate(d.contact):
        if c.efc_address < 0:
            continue
        mj.mj_contactForce(m, d, i, forces)
        peak = max(peak, float(forces[0]))
        if -c.dist > depth:
            depth = -float(c.dist)
            names = [m.geom(int(g)).name or "geom"+str(g) if g >= 0 else "flex" for g in c.geom]
    return dict(time_s=d.time, contacts=d.ncon, peak_normal_N=peak, deepest_mm=1000*depth, pair=names)


def reset_sample(m, d, digest):
    """Measure reset loads without trusting a position-only constraint buffer.

    Some archived starts restore integration state and call mj_fwdPosition only.
    efc_force there has not been evaluated. Solve at exactly the restored pose on
    a private copy, keeping both the integration state and solver warm start intact.
    """
    sample = copy.copy(d)
    mj.mj_forward(m, sample)
    return inspect(m, sample, digest)


def probe(row, profile, offset, everyday_seed=4):
    science = row["domain"] == "scientific"
    seed = 0 if science else row["registered_seed"] if row["domain"] == "industrial" else everyday_seed
    hz = 50 if science else 20
    with visual(profile), environment(row["key"], observation="proprio", command="joint",
                                      horizon=3, hz=hz) as (_, env):
        obs, _ = env.reset(seed=seed)
        m, d = physics(env)
        identity = reset_identity(m, d)
        digest = hashlib.sha256()
        init = state_digest(obs)
        action = hold(obs)
        samples = [reset_sample(m, d, digest)]
        start = obs["q"].copy()
        excursions = []
        for i in range(3):
            u = action.copy()
            if i == 1:
                u[0] += offset if u[0]+offset <= env.action_space.high[0] else -offset
            if not env.action_space.contains(u):
                raise ValueError("Probe outside action limits")
            obs, reward, term, timeout, _ = env.step(u)
            digest.update(u.tobytes())
            digest.update(state_digest(obs).encode())
            digest.update(str((float(reward), term, timeout)).encode())
            excursions.append(float(np.max(abs(obs["q"] - start))))
            samples.append(inspect(m, d, digest))
            if i < 2 and (term or timeout):
                raise RuntimeError("Early stop")
        report = env.report()
        return dict(key=row["key"], seed=seed, hz=hz, reset=init, trace=digest.hexdigest(),
                    physical_reset_sha256=identity,
                    timestep_s=m.opt.timestep, peak_joint_excursion_rad=max(excursions),
                    strict=bool(report["strict"]), fault=str(report.get("fault") or ""),
                    samples=samples)


def compare(row, offset, everyday_seed=4):
    result = [probe(row, name, offset, everyday_seed) for name in ("realistic", "reference-r1", "reference")]
    if not result[0] == result[1] == result[2]:
        raise ValueError("Divergent mechanical results")
    first = result[0]
    if first["fault"] or first["strict"]:
        raise ValueError(f"Unexpected fault or success {first['fault']}")
    return first


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--cells", nargs="+")
    parser.add_argument("--offset", type=float, default=.0003)
    parser.add_argument("--seed", type=int, default=4, help="Everyday only, matching tools.realism")
    args = parser.parse_args()
    rows = catalog()
    if args.cells and set(args.cells) - {r["id"] for r in rows}:
        parser.error("Unknown cell ID")
    if not np.isfinite(args.offset) or args.offset <= 0:
        parser.error("Expected positive finite joint offset")
    args.out.mkdir(exist_ok=True, parents=True)
    failed = []
    for row in rows:
        cell = row["id"]
        if args.cells and cell not in args.cells:
            continue
        try:
            result = compare(row, args.offset, args.seed)
            result["command_offset_rad"] = args.offset
            with (args.out / (cell+".json")).open("x") as f:
                json.dump(result, f, indent=2, allow_nan=False)
                f.write("\n")
            print("verified", cell, flush=True)
        except Exception:
            failed.append(cell)
            traceback.print_exc()
    if failed:
        raise SystemExit(str(failed))


if __name__ == "__main__":
    main()
