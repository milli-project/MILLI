"""S04 vertical load path on the three rollers and optional fixed-command replay."""

import argparse
import json
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.placement import build
from tools.check_scientific_campaign import require
from tools.probe_scientific_supports import reactions
from tools.scientific_force_replay import replay as force_replay

# Positive vertical loads act downwards. Contact vectors are world-frame forces on the ring.
WEIGHT = 0.115 * 9.81
LOADS = (-0.2, 0.0, 0.2)


def required_stiffness():
    """Three identical radial springs, 0.17 mm compression at tangency, no friction."""
    c = math.cos(math.radians(88))
    mg = 0.012 * 9.81
    # The lower roller's travel points down, the other two slightly up.
    # N_bottom = k*d - mg and N_side = k*d + mg*c.
    return (WEIGHT + mg * (1 + 2 * c * c)) / (0.00017 * (1 - 2 * c))


def forces(m, d):
    i = m.body("analyzer").id
    require(abs(m.body_mass[i] * 9.81 - WEIGHT) < 1e-12 and not m.body_gravcomp[i], "ring weight")
    # The ring COM lies on its hinge and all translational joints precede it.
    # The linear Jacobian therefore has no time derivative.
    require(not m.body_ipos[i].any(), "off-axis ring")
    j = np.empty((3, m.nv))
    mj.mj_jacBodyCom(m, d, j, None, i)
    acc = j[2] @ d.qacc
    needed = m.body_mass[i] * (acc - m.opt.gravity[2]) - d.xfrc_applied[i, 2]
    all_forces, _ = reactions(m, d, [i])
    rollers = np.zeros(3)
    other = 0.0
    for label, f in all_forces.items():
        name = label.split(" -> ")[0]
        if name in ("roller/0", "roller/1", "roller/2"):
            rollers[int(name[-1])] += f[2]
        else:
            other += f[2]
    hidden = needed - other - rollers.sum()
    y, z = d.xpos[i, 1:] * 1e3 - [-24.0, 82.0]
    return [y, z, *rollers, other, hidden, acc]


def load_test():
    """Restore the same seed-0 reset for each independent dead load, without arm commands."""
    _, trial = build("S04", 0, None, full=False, robot="panda", spatial=False, paired=False)
    m = trial.m
    i = m.body("analyzer").id
    trials = []
    for load in LOADS:
        d = mj.MjData(m)
        mj.mj_setState(m, d, trial.initial, mj.mjtState.mjSTATE_INTEGRATION)
        d.xfrc_applied[i, 2] = -load
        mj.mj_step(m, d, 1000)
        data = []
        for _ in range(200):
            mj.mj_step(m, d)
            data.append(forces(m, d))
        means = np.mean(data, axis=0)
        require(abs(np.asarray(data)[:, 5]).max() < 1e-10, "foreign support during static check")
        trials.append(
            {
                "downward_N": load,
                "z_mm": float(means[1]),
                "roller_z_N": means[2:5].tolist(),
                "sum_roller_z_N": float(sum(means[2:5])),
                "other_support_z_N": float(means[6]),
                "mean_acceleration_m_s2": float(means[7]),
            }
        )
    a, mid, b = trials
    return {
        "weight_N": WEIGHT,
        "ideal_N_m": required_stiffness(),
        "actual_N_m": [float(m.joint(f"roller/{n}/travel").stiffness[0]) for n in range(3)],
        "roller_share": mid["sum_roller_z_N"] / WEIGHT,
        "load_slope": (b["sum_roller_z_N"] - a["sum_roller_z_N"])
        / (b["downward_N"] - a["downward_N"]),
        "compliance_um_N": 1e3 * (a["z_mm"] - b["z_mm"]) / (b["downward_N"] - a["downward_N"]),
        "trials": trials,
    }


def dynamics(samples, trace):
    require(len(samples) == len(trace.samples), "sensor count")
    normals = trace.samples[:, [trace.index[f"bearing{i}"] for i in range(3)]]
    tail = slice(-600, None)
    require(not trace.samples[tail, trace.index["pads"]].any(), "hands still touching")
    require(abs(samples[tail, 5]).max() < 1e-10, "additional terminal support")
    return {
        "max_offset_mm": float(np.linalg.norm(samples[:, :2], axis=1).max()),
        "zero_normal_steps": np.count_nonzero(normals < 1e-6, axis=0).tolist(),
        "terminal_min_normal_N": normals[tail].min(axis=0).tolist(),
        "terminal_roller_z_N": samples[tail, 2:5].mean(axis=0).tolist(),
        "terminal_share": float(np.mean(samples[tail, 2:5].sum(axis=1)) / WEIGHT),
        "terminal_other_support_z_N": float(samples[tail, 6].mean()),
        "max_other_support_z_N": float(abs(samples[:, 6]).max()),
        "max_external_contact_z_N": float(abs(samples[:, 5]).max()),
    }


def replay(native, cycles, keep):
    report, trace, ticks, data = force_replay("S04", native, cycles, keep, forces, "step")
    require(ticks[0] == 0 and ticks[-1] + 1 == report["steps"], "missing measured interval")
    report["support"] = dynamics(data, trace)
    if keep:
        np.savez_compressed(keep / "forces.npz", y_z_mm_rollers_external_other_N_acc=data)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, help="Native reference episode, S04 seed 0")
    parser.add_argument("--cycles", type=Path, help="Matching Cycles episode, reference 12 spp")
    parser.add_argument("--keep", type=Path, help="New directory for replay and reaction traces")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if bool(args.native) != bool(args.cycles) or (args.keep and not args.native):
        parser.error("use --native and --cycles together for replay")
    if args.out and args.out.exists():
        raise FileExistsError(args.out)
    row = {"static": load_test()}
    if args.native:
        if args.keep:
            args.keep.mkdir(parents=True)
        row["replay"] = replay(
            args.native.resolve(), args.cycles.resolve(), args.keep.resolve() if args.keep else None
        )
    report = json.dumps(row, indent=2, allow_nan=False)
    if args.out:
        with args.out.open("x") as f:
            print(report, file=f)
    else:
        print(report)


if __name__ == "__main__":
    main()
