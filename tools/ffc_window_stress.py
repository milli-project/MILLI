"""Re-test borderline FFC alignments and the blocked entry at smaller time steps."""
import argparse
import json
from pathlib import Path

import milli_sim

from .check_ffc_window import WIDTHS, provenance
from .ffc_window_report import read_batches


def select(batches):
    """Select one pass and one fail per width without reusing the 4 refinement seeds."""
    def distance(row):
        r = row["result"]
        # Dimensionless distance to the most limiting terminal geometry threshold.
        ratio = max(r["lateral_um"]/65, r["angle_deg"]/1.5, r["corner_error_um"]/90)
        return abs(ratio - 1)

    for width in WIDTHS:
        for passed in (True, False):
            eligible = [r for r in batches["fixed"]
                        if r["case"]["seed"] >= 4 and r["case"]["spec"]["width"] == width
                        and r["result"]["strict"] == passed and r["result"]["contacts"] == 12]
            yield min(eligible, key=distance)
    yield next(r for r in batches["controls"] if r["case"]["name"] == "closed_at_entry")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batches", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    header, batches = read_batches(args.batches)
    with args.output.open("x", encoding="utf-8") as out, milli_sim.session():
        from flexlock.fit_window import Spec, run
        if provenance() != header:
            raise ValueError("Use the original runtime and sources")
        print(json.dumps(header), file=out)
        for row in select(batches):
            case, ref = row["case"], row["result"]
            for step in (10, 5):
                spec = dict(case["spec"], step=step)
                result = run(Spec(**spec), **case["motion"])
                if (ref["command_sha256"] != result["command_sha256"]
                        or ref["steps"]*20 != result["steps"]*step):
                    raise ValueError("Input or integration duration changed")
                record = dict(case=dict(case, spec=spec), baseline=ref["trace_sha256"], result=result)
                print(json.dumps(record, allow_nan=False), file=out, flush=True)
                print(case.get("seed", case.get("name")), spec.get("width", 6.5),
                      step, result["strict"], result["failed"], flush=True)


if __name__ == "__main__":
    main()
