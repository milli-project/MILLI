"""Paired, open-loop mechanism tests. Run with bash milli python -m tools.workshop_mechanics."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from milli_panel import LEVELS, environment, workshop
from milli_panel.reference import plan


def compare(task, seed, offset=0.):
    levels = tuple(LEVELS) if task == "sleeve" else ("hard", "hard")
    with environment(task, difficulty=levels[0]) as env:
        env.reset(seed=seed)
        tape = np.asarray(plan(env, offset_mm=offset))
    cases = []
    for i, level in enumerate(levels):
        with environment(task, difficulty=level) as env:
            env.reset(seed=seed)
            if task == "index" and i:
                # Only change the spring coefficient, before the first command.
                env.m.jnt_stiffness[env.m.joint("follower").id] = 0.
            for action in tape:
                _, _, done, timeout, _ = env.step(action)
                if done or timeout:
                    break
            r = env.report()
            row = dict(difficulty=level, base_model_sha=env.manifest["model_sha"],
                       executed_ticks=env.ticks, success=r["success"], failure=r["failure"],
                       fault=r["fault"], valid_geometry=r["geometry"]["valid"])
            if task == "index":
                tr = env.contact_trace()
                final = dict(zip(tr["columns"], tr["samples"][-1]))
                row.update(spring_N_m=float(env.m.jnt_stiffness[env.m.joint("follower").id]),
                           ball_lift_mm=final["ball_lift_mm"], cam_normal_N=final["cam_normal_N"])
                keys = ("angle_deg", "error_deg", "detent_engaged", "crests_crossed",
                        "peak_lift_mm", "peak_torque_Nm", "work_J")
            else:
                row["radial_clearance_mm"] = env.scene.radial
                keys = ("peak_pin_N", "pin_impulse_Ns", "engagement_mm", "face_support_N",
                        "goal_margin_mm", "max_penetration_mm", "guided_to_seat")
            row.update({key: r[key] for key in keys})
            cases.append(row)
    return dict(task=task, seed=seed, offset_mm=offset, planned_ticks=len(tape),
                action_sha256=hashlib.sha256(tape.tobytes()).hexdigest(), trials=cases)


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--out", type=Path, required=True)
    args.add_argument("--index-seed", type=int, default=1)
    args.add_argument("--sleeve-seed", type=int, default=2)
    options = args.parse_args()
    options.out.mkdir(parents=True, exist_ok=False)
    results = []
    for task, seed, offset in (("index", options.index_seed, 0.),
                               ("sleeve", options.sleeve_seed, .35),
                               ("sleeve", options.sleeve_seed, .60)):
        pair = compare(task, seed, offset)
        results.append(pair)
        print(task, seed, offset, [v["success"] for v in pair["trials"]], flush=True)
    study = dict(version=workshop.VERSION, hz=50, comparisons=results)
    (options.out/"mechanics.json").write_text(json.dumps(study, indent=2, allow_nan=False)+"\n",
                                              encoding="utf-8")


if __name__ == "__main__":
    main()
