"""Reintegrate a complete M3 archive from its own initial condition.

The reference uses smooth finger motion and relieves preload on undo.
Select base to replay the archived 1 kHz targets without modifications.
Both loose parts remain unactuated.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np

import milli_sim


def socket_measurement(model, data, origin):
    """Reconstruct signed world-Z moment and downward force on the screw.

    Compare to the native witness before advancing or recomputing any kinematics.
    Establish the pair from the two bodies, independently of the region tags.
    """
    screw, tool = model.body("screw").id, model.body("L_key").id
    wrench = np.empty(6)
    force_z = moment = direct = 0.
    for i, contact in enumerate(data.contact):
        if contact.efc_address < 0:
            continue
        a, b = model.geom_bodyid[contact.geom]
        if (a, b) not in ((screw, tool), (tool, screw)):
            continue
        mj.mj_contactForce(model, data, i, wrench)
        if a == screw:
            wrench *= -1
        basis = contact.frame.reshape(3, 3)
        f = wrench[:3] @ basis
        moment += np.cross(contact.pos-origin, f)[2]
        direct += (wrench[3:] @ basis)[2]
        force_z += f[2]
    return np.array([moment*1000, -force_z, direct*1000])


def evidence(out, trial, mode, limit_ms=None, variant=None):
    from fastener.accept import inspect
    from fastener.baseline import plan, motor
    from fastener.grade import decision
    from fastener.sensing import Native, load, model, state

    if variant is None:
        variant = "relieved" if mode == "undo" else "smooth"
    m, d = model(trial)
    x, targets, _ = plan(trial, mode, variant)
    total = len(targets)
    if limit_ms is not None:
        if not 1 <= limit_ms <= total:
            raise ValueError("Invalid prefix duration")
        targets = targets[:limit_ms]
    dt = m.opt.timestep
    substeps = round(.001/dt)
    if (not np.isclose(dt*substeps, .001, rtol=0, atol=1e-12)
            or not np.isfinite(targets).all() or np.any(targets < m.actuator_ctrlrange[:, 0])
            or np.any(targets > m.actuator_ctrlrange[:, 1])):
        raise ValueError("Invalid control clock or motor target")
    mj.mj_resetData(m, d)
    load(d, x)
    witness = Native(m)
    witness.reset(d)
    np.testing.assert_array_equal(state(d), x)
    out.mkdir(exist_ok=False, parents=True)
    rows = np.lib.format.open_memmap(out/"substeps.npy", mode="w+", dtype=np.float64,
                                   shape=(substeps*len(targets), witness.width))
    meta = dict(trial=trial, mode=mode, variant=variant, solver_dt_s=dt, substeps=substeps, total_ms=total,
                commands=len(targets), motor_sha256=motor(targets), reset_sha256=motor(x),
                mujoco=mj.__version__)
    (out/"setup.json").write_text(json.dumps(meta, indent=2)+"\n")
    stamps, states, checks = [], [], []
    tic = time.monotonic()
    for j, command in enumerate(targets, start=1):
        d.ctrl[:] = command
        block = rows[(j-1)*substeps:j*substeps]
        witness.measure(d, block)
        if j % 20 == 0 or j == len(targets):
            stamps.append(j)
            states.append(state(d))
            independent = socket_measurement(m, d, d.body("screw").xpos)
            checks.append(np.r_[abs(independent[:2]-block[-1, 8:10]), abs(independent[2])])
        if j % 2000 == 0 or j == len(targets):
            rows.flush()
            print(trial, mode, j, "/", len(targets), round(time.monotonic()-tic, 2),
                  "s", *np.round(block[-1, [1, 2, 8, 9]], 6), flush=True)
    end = state(d)
    states = np.asarray(states)
    stamps = np.asarray(stamps)
    np.savez_compressed(out/"intervals.npz", initial=x, commands=targets, states=states,
                        sample_ms=stamps, final=end, checks=np.asarray(checks))
    report = dict(**meta, raw_sha256=motor(rows), end_sha256=motor(end),
                  checkpoints_sha256=motor(states), limits=witness.summary(),
                  elapsed_s=time.monotonic()-tic, complete=len(targets) == total,
                  impulse=inspect(rows, states, stamps, x, end, dt, m.body("fixture").pos),
                  witness_delta_mNm_N=np.max(checks, axis=0)[:2].tolist(),
                  max_direct_mNm=float(np.max(checks, axis=0)[2]))
    if report["complete"]:
        report["decision"] = decision(rows, dt, mode, report["limits"], m.opt.iterations)
    (out/"process.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print("archive", sha256((out/"intervals.npz").read_bytes()).hexdigest(), flush=True)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--trial", choices=(0, 2, 3, 4), type=int, default=0)
    p.add_argument("--mode", choices=("drive", "undo", "store"), default="drive")
    p.add_argument("--variant", choices=("base", "smooth", "relieved"),
                   help="Default: relieved on undo and smooth otherwise. Use base for original actions.")
    p.add_argument("--limit-ms", type=int, help="Record an ungraded prefix for installation testing")
    args = p.parse_args()
    if args.variant == "relieved" and args.mode != "undo":
        p.error("--variant relieved requires --mode undo")
    out = args.out.resolve()
    with milli_sim.session():
        report = evidence(out, args.trial, args.mode, args.limit_ms, args.variant)
    outcome = report.get("decision", {})
    print(json.dumps(dict(complete=report["complete"], passed=outcome.get("passed"),
                          failed=outcome.get("failed"), checks=report["witness_delta_mNm_N"])))


if __name__ == "__main__":
    main()
