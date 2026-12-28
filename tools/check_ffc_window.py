"""Reproduce the independent 12-way FFC clearance and passive slide experiment."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim


WIDTHS = (6.44, 6.50, 6.56)
CONTROLS = {
    "nominal": ({}, {}),
    "short": ({}, {"short": .42}),
    "missing_5": ({"missing": 4}, {}),
    "reversed": ({"reverse": True}, {}),
    "unlocked": ({}, {"unlock": True}),
    "closed_at_entry": ({}, {"closed": True}),
    "weak_pull": ({}, {"pull": .02}),
    "left": ({"bias": -.20}, {}),
    "right": ({"bias": .20}, {}),
}
BATCHES = ("fixed", "controls", "floating", "refinement")


def registration(seed):
    """One shared draw of tool+strip offset (mm) and strip yaw (degrees)."""
    rng = np.random.Generator(np.random.PCG64([0xFFC12, seed]))
    return dict(bias=rng.uniform(-.19, .19), yaw=rng.uniform(-.45, .45))


def cases(batch):
    if batch == "controls":
        for name, (spec, motion) in CONTROLS.items():
            yield dict(batch=batch, name=name, spec=spec, motion=motion, floating=False)
        return
    if batch not in BATCHES:
        raise ValueError(batch)
    n = {"fixed": 64, "floating": 24, "refinement": 4}[batch]
    for seed in range(n):
        for width in WIDTHS:
            for step in ((10, 5) if batch == "refinement" else (20,)):
                spec = dict(width=width, step=step, **registration(seed))
                yield dict(batch=batch, seed=seed, spec=spec, motion={}, floating=batch=="floating")


def provenance():
    """Called from the engine directory inside milli_sim.session."""
    from runtime_paths import native_name
    sources = [
        "flexlock/fixture.py", "flexlock/stage.py", "flexlock/audit.py",
        "flexlock/watch.c", "flexlock/fit_window.py", "ethernet/mechanics.py",
        "experiments/flexlock/" + native_name("watch"),
    ]
    return dict(mujoco=mj.__version__, numpy=np.__version__,
                sha256={path: sha256(Path(path).read_bytes()).hexdigest() for path in sources})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New JSONL file, flushed after each trial")
    parser.add_argument("--batch", choices=BATCHES, required=True)
    args = parser.parse_args()
    plan = list(cases(args.batch))
    with args.output.open("x", encoding="utf-8") as out, milli_sim.session():
        from flexlock.fit_window import Spec, run
        header = dict(batch=args.batch, count=len(plan), **provenance())
        print(json.dumps(header, allow_nan=False), file=out, flush=True)
        for i, case in enumerate(plan, start=1):
            result = run(Spec(**case["spec"]), case["floating"], **case["motion"])
            print(json.dumps(dict(case=case, result=result), allow_nan=False), file=out, flush=True)
            print(i, len(plan), case.get("seed", case.get("name")), case["spec"].get("width", 6.50),
                  result["strict"], result["failed"], flush=True)


if __name__ == "__main__":
    main()
