"""S08 solver sensitivity of the split nut, separate from the sensor and scoring protocol."""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_robots import motion
from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.verification import verify_pack
from tools.check_scientific_campaign import require
from tools.scientific_inertial_replay import matching_setup


def run(trial, actions, tolerance, warm):
    """Change the solver only after the production reset. Reuse the entire settled state."""
    m = trial.m
    d = mj.MjData(m)
    mj.mj_copyData(d, m, trial.d)
    m.opt.tolerance = tolerance
    flag = int(mj.mjtDisableBit.mjDSBL_WARMSTART)
    m.opt.disableflags = (m.opt.disableflags & ~flag) if warm else (m.opt.disableflags | flag)
    poses = []
    iterations = []

    def sample(m, d):
        poses.append(d.qpos.copy())
        iterations.append(int(d.solver_niter.max()))

    for action in actions:
        cmd = motion.commands(trial.arms, d.ctrl, action, trial.space, trial.command)
        motion.advance(m, d, trial.arms, cmd, trial.steps, on_contact=sample)
    require(not d.warning.number.any() and np.isfinite(poses).all(), "unstable dynamics")
    final = trial.scene.measure(m, d, {})
    return np.asarray(poses), {
        "tolerance": tolerance,
        "warmstart": warm,
        "mean_iterations": float(np.mean(iterations)),
        "max_iterations": max(iterations),
        "zero_um": final["zero"],
        "far_um": final["far"],
    }


def study(path):
    ep = verify_pack(path)
    _, trial = build("S08", 0, None, full=False, robot="panda", spatial=False, paired=False)
    m = trial.m
    require(
        matching_setup(ep["identity"], trial.identity)
        and m.opt.timestep == 0.0005
        and trial.steps == 40,
        "requires matching S08 nominal model and 50 Hz commands",
    )
    with np.load(path / "episode.npz", allow_pickle=False) as data:
        actions = data["actions"]
    with np.load(path / "dense.npz", allow_pickle=False) as data:
        recorded = data["q"][1:]
    require(len(recorded) == len(actions) * 40, "incorrect clocks")
    lost = [int(m.joint("lost/" + axis).qposadr[0]) for axis in "xy"]
    screw = [int(m.joint("screw/" + axis).qposadr[0]) for axis in "xy"]
    result = {
        "model": trial.identity["compiled"],
        "source_actions": ep["action_hash"],
        "physics_steps": len(recorded),
        "initial_tolerance": m.opt.tolerance,
        "iterations": m.opt.iterations,
        "trials": [],
    }
    reference = recorded[:, screw] + recorded[:, lost]
    warm = not m.opt.disableflags & int(mj.mjtDisableBit.mjDSBL_WARMSTART)
    cases = [(m.opt.tolerance, warm), (m.opt.tolerance, not warm)]
    cases.extend((tol, True) for tol in (1e-13, 1e-15, 1e-16, 1e-17))
    cases.append((1e-17, False))
    for index, (tol, state) in enumerate(cases):
        poses, row = run(trial, actions, tol, state)
        row["same_positions"] = np.array_equal(poses, recorded)
        require(index or row["same_positions"], "failed to reproduce nominal dense states")
        nuts = poses[:, lost] * 1e6
        displacement = poses[:, screw] + poses[:, lost]
        row["nut_xy_span_um"] = np.ptp(nuts, axis=0).tolist()
        row["nut_xy_min_um"] = nuts.min(axis=0).tolist()
        row["nut_xy_max_um"] = nuts.max(axis=0).tolist()
        row["max_stage_path_delta_um"] = float(
            np.linalg.norm(displacement - reference, axis=1).max() * 1e6
        )
        result["trials"].append(row)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay", type=Path, help="S08 seed 0 archive for this physical model")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.out and args.out.exists():
        raise FileExistsError(args.out)
    report = json.dumps(study(args.replay), indent=2, allow_nan=False)
    if args.out:
        with args.out.open("x") as f:
            print(report, file=f)
    else:
        print(report)


if __name__ == "__main__":
    main()
