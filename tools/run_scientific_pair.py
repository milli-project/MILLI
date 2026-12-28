"""Run and audit matched Scientific controllers under the two observation backends.

Each trial has its own process and terminal record. Repeating the command fills
unstarted slots, retaining failed or interrupted runs for the final audit.
"""

import argparse
import json
import os
import subprocess
import sys
from datetime import datetime, timezone  # noqa: UP017
from pathlib import Path
from tempfile import NamedTemporaryFile

from engine.milli_scientific.workcells.registry import ROBOTS
from tools.check_scientific_campaign import campaign, phases


def prepare(root, plan):
    root.mkdir(exist_ok=True, parents=True)
    path = root / "plan.json"
    if path.exists():
        if json.loads(path.read_bytes()) != plan:
            raise ValueError(
                f"Settings differ from {path}. Use a separate output directory."
            )
    else:
        if any(root.iterdir()):
            raise ValueError(f"Cannot resume an unrelated directory: {root}")
        with path.open("x", encoding="utf-8") as f:
            print(json.dumps(plan, indent=2), file=f)
    for name in ("native", "cycles"):
        (root / name).mkdir(exist_ok=True)
    if (root / "native").samefile(root / "cycles"):
        raise ValueError("Expected separate native and Cycles outputs")


def run_one(folder, cell, plan):
    """Only the Cycles process receives the appearance profile. S05 uses its own profiler."""
    enabled = folder.name == "cycles" and cell != "S05"
    env = os.environ.copy()
    env.pop("MILLI_VISUAL_SEED", None)
    env.pop("MILLI_VISUAL_PROFILE", None)
    env["THREADS"] = str(plan["threads"])
    if enabled:
        env["MILLI_VISUAL_PROFILE"] = "reference"
    args = [
        sys.executable,
        "-m",
        "examples.scientific",
        cell,
        "--seed",
        str(plan["seed"]),
        "--out",
        str(folder / cell),
        "--cycles",
        str(plan["samples"] if enabled else 0),
    ]

    def record(status):
        with (folder / "timing").open("a", encoding="utf-8") as f:
            print(datetime.now(timezone.utc).isoformat(), cell, status, file=f)
        print(folder.name, cell, status, flush=True)

    with (folder / (cell + ".log")).open("x", encoding="utf-8") as f:
        record("start")
        result = subprocess.run(
            args, env=env, stdout=f, stderr=subprocess.STDOUT, check=False
        )
        record("failed" if result.returncode else "complete")


def run(root, plan):
    prepare(root, plan)
    native, cycles = root / "native", root / "cycles"
    for cell in plan["cells"]:
        for folder in (native, cycles):
            # The producer creates the log exclusively before recording start.
            # Do not infer success from a folder left by an interrupted process.
            if phases(folder).get(cell) == "not_run":
                run_one(folder, cell, plan)
            else:
                print(folder.name, cell, "retained", flush=True)
    result = campaign(
        cycles,
        native,
        cells=plan["cells"],
        seed=plan["seed"],
        profile="reference",
        samples=plan["samples"],
    )
    with NamedTemporaryFile(
        "w", dir=root, prefix="audit-", suffix=".json", encoding="utf-8", delete=False
    ) as f:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2), file=f)
    print(json.dumps(result["counts"], ensure_ascii=False))
    print(f.name)
    return int(
        any(
            row["native"]["status"] != "passed"
            or row["cycles"]["status"] != "passed"
            or row["comparison"]["status"] == "mismatch"
            for row in result["rows"]
        )
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--cells", choices=ROBOTS, nargs="+", default=sorted(ROBOTS))
    parser.add_argument(
        "--seed",
        type=int,
        default=0,
        help="0 for fixed, nonzero for sampled installations",
    )
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()
    if len(set(args.cells)) != len(args.cells):
        parser.error("Choose distinct registered cell IDs")
    if not (
        0 <= args.seed < 2**32 and 1 <= args.samples <= 512 and 1 <= args.threads <= 64
    ):
        parser.error("Use a uint32 seed, 1–512 samples and 1–64 threads")
    plan = {
        "protocol": "scientific-reference-pair/1",
        "cells": sorted(args.cells),
        "seed": args.seed,
        "samples": args.samples,
        "threads": args.threads,
    }
    try:
        return run(args.out.resolve(), plan)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
