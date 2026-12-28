"""Probe the FFC lock with the existing linear stage, independently of arm scores."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim


CASES = {
    "nominal": ({}, {}),
    "short": ({}, {"short": .42}),
    "missing_5": ({"missing": 4}, {}),
    "reversed": ({"reverse": True}, {}),
    "unlocked": ({}, {"unlock": True}),
    "closed_at_entry": ({}, {"closed": True}),
}


def probe(name, step_us):
    from flexlock.stage import Spec, sequence, stage

    spec, plan = CASES[name]
    c = Spec(step=step_us, **spec)
    model = stage(c)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    names = [model.geom(i).name for i in range(model.ngeom)]
    samples = []
    force = np.empty(6)
    for phase, target, dwell in sequence(c, **plan):
        data.ctrl[:] = target
        mj.mj_step(model, data, nstep=dwell)
        if data.warning.number.any() or not np.isfinite(data.qpos).all():
            raise RuntimeError(f"Unstable stage: {name} at {data.time}")
        # Contact forces and xpos correspond to the last dynamics evaluation,
        # before the final integration. Use the same instant for the lever.
        load = np.zeros(12)
        for i, contact in enumerate(data.contact):
            a, b = sorted(names[g] for g in contact.geom)
            if a.startswith("crown") and b.startswith("land") and a[5:] == b[4:]:
                mj.mj_contactForce(model, data, i, force)
                load[int(a[5:])] += force[0]
        angle = np.rad2deg(np.arctan2(data.body("lever").xmat[2], data.body("lever").xmat[0]))
        x = data.body("ribbon").xpos[0] * 1000.
        samples.append((phase, float(angle), float(x), load))
    terminal = [row for row in samples if row[0] == "terminal"]
    pull = [row for row in samples if row[0] == "pull"]
    angle, x = terminal[-1][1:3]
    unloaded = np.min([row[3] for row in terminal], axis=0)
    return dict(case=name, step_us=step_us, sample_ms=.3, lift_deg=max(row[1] for row in samples),
                final_angle_deg=angle, insertion_mm=x, seat_error_mm=abs(x - c.travel),
                pull_min_matches=min(int(np.count_nonzero(row[3] > .005)) for row in pull),
                unloaded_min_force_N=unloaded.tolist(),
                unloaded_matches=int(np.count_nonzero(unloaded > .005)),
                closed=abs(angle) < 3., seated=abs(x - c.travel) < .09)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--steps", type=int, choices=[5, 10, 20], nargs="+", default=[20, 10])
    args = parser.parse_args()
    rows = []
    with milli_sim.session():
        for step in args.steps:
            for case in CASES:
                r = probe(case, step)
                print(step, case, round(r["lift_deg"], 2), round(r["final_angle_deg"], 2),
                      round(r["seat_error_mm"], 3), r["pull_min_matches"], r["unloaded_matches"], flush=True)
                rows.append(r)
    with args.output.open("x", encoding="utf-8") as out:
        json.dump(rows, out, indent=2, allow_nan=False)
        out.write("\n")


if __name__ == "__main__":
    main()
