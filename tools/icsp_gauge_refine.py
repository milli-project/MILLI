"""Complete the 12.5 us ICSP sensitivity check at 0.95 mm without reusing sample counts."""
import argparse
import json
from pathlib import Path

import numpy as np
import milli_sim

from .check_icsp_gauge import PATTERNS, digest, perform
from .icsp_gauge_report import paired, read, statistics, verify_record


def compare(rows):
    """Count each coupon once per step, including the two original anchor seeds."""
    comparison = {}
    fine = []
    for mode in PATTERNS:
        pairs = []
        for seed in range(16):
            def result(step):
                case = dict(action="nominal", seed=seed, diameter=.95, mode=mode, step=step)
                match, = [i["result"] for i in rows if i["case"] == case]
                return match
            a, b = result(25.), result(12.5)
            if a["command_sha256"] != b["command_sha256"] or a["offsets_mm"] != b["offsets_mm"]:
                raise ValueError("Mismatched control or geometry")
            pairs.append((a, b))
        fine.append([b for _, b in pairs])
        comparison[mode] = dict(
            finer=statistics(fine[-1]),
            lost=[i for i, (a, b) in enumerate(pairs) if a["observed_fit"] and not b["observed_fit"]],
            gained=[i for i, (a, b) in enumerate(pairs) if b["observed_fit"] and not a["observed_fit"]],
            both_pass=[i for i, (a, b) in enumerate(pairs) if a["observed_fit"] and b["observed_fit"]],
            stop_changed=[i for i, (a, b) in enumerate(pairs) if a["halt"] != b["halt"]])
    return dict(patterns=comparison, finer_paired=paired(*fine))


def refine(root, output, resume):
    from throughhole.gauge import Plan
    meta, items = read(root)
    with np.load(root / "plan.npz") as archive:
        plan = Plan(**archive)
    cases = [dict(row["case"], step=12.5) for row in items
             if row["case"]["diameter"] == .95 and row["case"]["step"] == 25.
             and row["case"]["mode"] and row["case"]["seed"] not in (0, 4)]
    if len(cases) != 28:
        raise ValueError("Incomplete nominal cohort")
    header = dict(source=digest(__file__), provenance=meta)
    output.mkdir(exist_ok=resume)
    records = output / "extra.jsonl"
    existing = []
    if resume:
        existing = [json.loads(line) for line in records.read_text().splitlines()]
        if existing.pop(0) != header or [r["case"] for r in existing] != cases[:len(existing)]:
            raise ValueError("Cannot resume a different study")
        for r in existing:
            verify_record(r["case"], r["result"], plan.digest)
    with records.open("a" if resume else "x", encoding="utf-8", newline="") as out:
        if not resume:
            print(json.dumps(header), file=out, flush=True)
        for case in cases[len(existing):]:
            result, _ = perform(case, plan)
            verify_record(case, result, plan.digest)
            item = dict(case=case, result=result)
            print(json.dumps(item, allow_nan=False, separators=(",", ":")), file=out, flush=True)
            print(case["seed"], case["mode"], result["observed_fit"], result["design_fails"], flush=True)
            existing.append(item)
    summary = dict(extra_sha256=digest(records),
                   extra_steps=sum(i["result"]["steps"] for i in existing),
                   extra_force_balance_error_N=max(i["result"]["force_balance_error_N"] for i in existing),
                   **compare(items+existing))
    with (output / "comparison.json").open("x", encoding="utf-8") as out:
        print(json.dumps(summary, allow_nan=False, indent=2), file=out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--resume", action="store_true")
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    with milli_sim.session():
        refine(root, output, args.resume)


if __name__ == "__main__":
    main()
