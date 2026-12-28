"""Run serial AC-One registration and contact diagnostics for the six-pin ICSP header."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np
import milli_sim


DIAMETERS = (.91, .95, 1.02)
PATTERNS = ("common", "alternating")
CONTROLS = ("nominal", "wide", "fast", "legacy", "held_short", "released_short",
            "side", "wrong_row", "roll", "yaw", "missing", "bent")
FINE = ("nominal", "fast", "legacy", "wrong_row", "roll", "released_short")


def cases():
    for step in (25., 12.5):
        for action in (CONTROLS if step == 25. else FINE):
            yield dict(action=action, step=step, diameter=.95, seed=None, mode=None)
        for seed in (range(16) if step == 25. else (0, 4)):
            for diameter in DIAMETERS:
                for mode in PATTERNS:
                    yield dict(action="nominal", step=step, diameter=diameter, seed=seed, mode=mode)


def digest(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def manifest():
    from runtime_paths import native_name
    files = ["throughhole/" + name for name in (
        "model.py", "run.py", "audit.py", "measure.c", "gauge.py", "gauge_meter.py")]
    files.extend(("ethernet/mechanics.py", "experiments/tht/board.json",
                  "experiments/tht/" + native_name("observer")))
    return dict(mujoco=mj.__version__, numpy=np.__version__, launcher=digest(__file__),
                source={f: digest(f) for f in files}, cases=list(cases()))


def perform(case, plan):
    from throughhole.gauge import Coupon, Config, margin, registration
    from throughhole.gauge_meter import inspect
    action = case["action"]
    faults = {"missing": {"miss": 4}, "bent": {"bend": 4, "bend_mm": .20}}
    c = Config(step=case["step"], diameter=case["diameter"], **faults.get(action, {}))
    offsets = np.zeros((6, 2))
    if case["mode"]:
        offsets = registration(case["seed"], case["mode"])
    station = Coupon(c, offsets)
    record, frames = inspect(station, plan, "nominal" if action in faults else action)
    if case["mode"]:
        record.update(offsets_mm=offsets.tolist(), centred_um=margin(c, offsets)*1000,
                      optimal_um=margin(c, offsets, offsets.mean(axis=0))*1000)
    return record, frames


def run(root, resume=False):
    from throughhole.gauge import Plan, teach
    metadata = manifest()
    path = root / "plan.npz"
    index = root / "manifest.json"
    if resume:
        if json.loads(index.read_text()) != dict(metadata, archive=digest(path)):
            raise ValueError("Plan, source or experimental design changed")
        with np.load(path) as f:
            plan = Plan(**f)
    else:
        root.mkdir(exist_ok=False, parents=True)
        plan = teach()
        with path.open("xb") as out:
            np.savez_compressed(out, **vars(plan))
        with index.open("x") as out:
            print(json.dumps(dict(metadata, archive=digest(path)), indent=2), file=out)

    for i, case in enumerate(metadata["cases"]):
        dest = root / f"{i:03d}.json"
        if resume and dest.is_file():
            if json.loads(dest.read_text())["case"] != case:
                raise ValueError("Unmatched existing record")
            continue
        start = time.monotonic()
        record, frames = perform(case, plan)
        if case["action"] in ("nominal", "missing", "bent") and record["command_sha256"] != plan.digest:
            raise ValueError("Input stream differs")
        if case["mode"] is None and case["step"] == 25.:
            frame_path = dest.with_suffix(".npz")
            with frame_path.open("xb") as out:
                np.savez_compressed(out, **frames)
            record["snapshot_sha256"] = digest(frame_path)
        with dest.open("x") as out:
            print(json.dumps(dict(case=case, result=record), allow_nan=False), file=out)
        print(i, case, round(time.monotonic()-start, 1), record["observed_fit"],
              record["phase"], record["design_fails"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--resume", action="store_true", help="Continue an interrupted, unchanged plan")
    args = parser.parse_args()
    root = args.output.resolve()
    with milli_sim.session():
        run(root, args.resume)


if __name__ == "__main__":
    main()
