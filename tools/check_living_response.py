"""Off-score, paired disturbance and recovery runs. Never apply loads in a policy."""

import argparse
from contextlib import closing
import json
from pathlib import Path

import numpy as np

import milli_sim

# Select the loose workpiece where possible. Fasteners and flexible cloth
# use the moving leaf or slider, stocked furniture uses a loose stored item.
BODIES = {
    "binder": "punched", "bottle": "cap", "cabinet": "key", "cabinet-stocked": "journal",
    "change-refill": "spent", "chest": "key", "chest-stocked": "bangle", "door-key": "key",
    "ear-tip": "sleeve", "earbuds": "bud_L", "jotter": "cartridge", "jotter-change": "spent",
    "laptop-power": "lead", "laptop-usbc": "lead", "lens": "lens", "lint-filter": "filter",
    "lockbox": "bow", "mac-mag": "plug", "mac-usb": "plug", "p52": "plug", "pods": "tip",
    "refill": "cartridge", "remote": "aa1", "shirt-button": "band", "stapler": "staples",
    "x230": "plug", "yellow-leaf": "leaf0/blade", "zip-bag": "pouch", "zipper": "slider",
}


def trial(task, seed, relative_force):
    """Hold the robot at home. Apply +X load to one centre of mass for 25 ms."""
    from milli_living import task as living
    with closing(living('life/' + task).open("proprio", "joint", hz=40, horizon=3)) as env:
        obs, _ = env.reset(seed=seed)
        m, d = env.m, env.d
        index = m.body(BODIES[task]).id
        weight = float(m.body_mass[index] * np.linalg.norm(m.opt.gravity))
        if weight <= 0:
            raise ValueError("Cannot load a massless body")
        start = d.xipos[index].copy()
        action = np.column_stack([obs["target_q"].reshape(len(obs["target_gripper"]), -1),
                                  obs["target_gripper"]]).ravel()
        trace = []
        for i in range(3):
            d.xfrc_applied[index, 0] = relative_force * weight if i == 0 else 0.
            _, _, done, timeout, _ = env.step(action)
            trace.append(((d.xipos[index] - start) * 1000.).tolist())
            if done or timeout:
                break
        report = env.report()
        geometry = report["geometry"]
        return dict(model=env.manifest["model_sha"], start_m=start.tolist(), force_N=weight*relative_force,
                    path_mm=trace, geometry=geometry["valid"], mesh=geometry["mesh"]["valid"],
                    violation=geometry.get("first_violation"), warning=int(d.warning.number.sum()),
                    fault=report["fault"], success=report["success"], complete=report["task_complete"])


def compare(task, seed):
    control, push = [trial(task, seed, load) for load in (0., .8)]
    if control["model"] != push["model"] or control["start_m"] != push["start_m"]:
        raise RuntimeError("Initial conditions changed")
    valid = all(
        r["geometry"] and r["mesh"] and len(r["path_mm"]) == 3
        and np.isfinite(r["path_mm"]).all()
        and not (r["warning"] or r["fault"] or r["success"] or r["complete"])
        for r in (control, push)
    )
    diff = (np.linalg.norm(np.subtract(push["path_mm"], control["path_mm"]), axis=1).tolist()
            if len(push["path_mm"]) == len(control["path_mm"]) else None)
    return dict(task=task, seed=seed, body=BODIES[task], control=control, push=push,
                separation_mm=diff, valid=valid)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--seeds", type=int, nargs="+", default=[4, 13])
    parser.add_argument("--cells", choices=BODIES, nargs="+", default=list(BODIES))
    args = parser.parse_args()
    valid = True
    args.path.parent.mkdir(exist_ok=True, parents=True)
    with args.path.open("x", encoding="utf-8") as stream, milli_sim.session():
        for task in args.cells:
            for seed in args.seeds:
                try:
                    result = compare(task, seed)
                except Exception as exc:
                    result = dict(task=task, seed=seed, valid=False, error=repr(exc))
                print(task, seed, result["valid"], result.get("error", ""), flush=True)
                print(json.dumps(result, allow_nan=False), file=stream, flush=True)
                valid &= result["valid"]
    return int(not valid)


if __name__ == "__main__":
    raise SystemExit(main())
