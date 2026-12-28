"""Validate paired FFC batches, replay rail contacts and export a compact report."""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import NormalDist, median

import milli_sim
from scipy.integrate import quad

from .check_ffc_window import BATCHES, WIDTHS, cases, provenance
from .ffc_window_plot import draw_pairs


def paired(left, right):
    """Exact two-sided McNemar test conditioned on the discordant pairs."""
    if not left or len(left) != len(right):
        raise ValueError("Mismatched pairs")
    a = sum(x and not y for x, y in zip(left, right))
    b = sum(y and not x for x, y in zip(left, right))
    p = 2 * sum(math.comb(a+b, i) for i in range(min(a, b)+1)) / 2**(a+b)
    return dict(n=len(left), left_only=a, right_only=b, p=min(1., p))


def holm(tests):
    """Family-wise adjusted probabilities, keeping the original test order."""
    previous = 0.
    for i, row in enumerate(sorted(tests, key=lambda r: r["p"])):
        previous = min(1., max(previous, row["p"] * (len(tests)-i)))
        row["holm"] = previous
    return tests


def wilson(wins, n):
    z = NormalDist().inv_cdf(.975)
    mid = (wins + z*z/2) / (n + z*z)
    delta = z * math.sqrt(wins*(n-wins)/n + z*z/4) / (n + z*z)
    return [max(0., mid-delta), min(1., mid+delta)]


def free_interval(width, theta):
    """Bounds on the admissible offset, empty if upper is below lower."""
    half, wall, distance = width/2, 6.57/2, 2.-.37
    front = wall - half*math.cos(theta)
    side = wall - half/math.cos(theta)
    delta = distance*math.tan(theta)
    return max(-.19, -front, delta - side), min(.19, front, delta + side)


def rigid_probability(width):
    """Integrate allowable lateral offsets over the uniform yaw distribution."""
    angle = math.radians(.45)

    def span(theta):
        lower, upper = free_interval(width, theta)
        return max(0., upper - lower)

    return quad(span, 0., angle, epsabs=1.e-13)[0] / (.38*angle)


def read_batches(root):
    batches = {}
    header = None
    hashes = set()
    for batch in BATCHES:
        with (root / f"{batch}.jsonl").open(encoding="utf-8") as f:
            meta = json.loads(next(f))
            rows = [json.loads(line) for line in f]
        plan = list(cases(batch))
        if (meta.pop("batch") != batch or meta.pop("count") != len(plan)
                or [r["case"] for r in rows] != plan):
            raise ValueError(f"{batch}: incomplete, reordered, or mismatched design")
        if header is not None and header != meta:
            raise ValueError("Mixed model or runtime versions")
        header = meta
        for row in rows:
            r = row["result"]
            json.dumps(r, allow_nan=False)
            if type(r["strict"]) is not bool or r["strict"] == bool(r["failed"]):
                raise ValueError("Inconsistent decision")
            if not row["case"]["motion"]:
                hashes.add(r["command_sha256"])
                if r["steps"] * row["case"]["spec"].get("step", 20) != 739800:
                    raise ValueError("Control duration differs")
        batches[batch] = rows
    if len(hashes) != 1:
        raise ValueError("Unpaired commands")
    return header, batches


def rails(root, header, batches, replay):
    """Check the same 4 seeds at every available step size and fork type."""
    path = root / "rails.jsonl"
    source = Path(__file__).resolve().parents[1] / "engine/flexlock/window_replay.py"
    digest = sha256(source.read_bytes()).hexdigest()
    selected = [row for rows in batches.values() for row in rows
                if row["case"].get("seed", 4) < 4]
    if replay:
        with milli_sim.session():
            from flexlock.window_replay import replay_rails
            if header != provenance():
                raise ValueError("Replay needs the original runtime and sources")
            with path.open("x", encoding="utf-8") as out:
                print(json.dumps({"probe_sha256": digest}), file=out, flush=True)
                for i, row in enumerate(selected, start=1):
                    result = replay_rails(**row)
                    record = dict(trace=row["result"]["trace_sha256"], rails=result)
                    print(json.dumps(record, allow_nan=False), file=out, flush=True)
                    print(i, len(selected), row["case"], flush=True)
    with path.open(encoding="utf-8") as f:
        if json.loads(next(f))["probe_sha256"] != digest:
            raise ValueError("Different rail instrumentation")
        observed = [json.loads(line) for line in f]
    if [r["trace"] for r in observed] != [r["result"]["trace_sha256"] for r in selected]:
        raise ValueError("Missing or mismatched side-contact replay")
    for row, observation in zip(selected, observed):
        row["rails"] = observation["rails"]


def by_width(results):
    wins = sum(r["strict"] for r in results)
    free = [r for r in results if r["free_margin_um"] > 0.]
    return dict(
        n=len(results), passed=wins, wilson95=wilson(wins, len(results)),
        failures=Counter(tag for r in results for tag in r["failed"]),
        free=len(free), passed_free=sum(r["strict"] for r in free),
        passed_despite_interference=wins - sum(r["strict"] for r in free),
        contacts12_failed=sum(r["contacts"] == 12 and not r["strict"] for r in results),
        median_guide_sample_peak_N=median(r["guide_sample_peak_N"] for r in results),
        max_fork_sample_um=max(r["fork_sample_peak_um"] for r in results),
        median_corner_error_um=median(r["corner_error_um"] for r in results),
    )


def summary(batches):
    full = {}
    for batch in ("fixed", "floating"):
        rows = batches[batch]
        full[batch] = [[row["result"] for row in rows if row["case"]["spec"]["width"] == w]
                       for w in WIDTHS]
    fixed, floating = full["fixed"], full["floating"]
    # Exact design order has already been checked. Every column shares its seeds.
    decisions = [[r["strict"] for r in col] for col in fixed]
    adjacent = holm([paired(a, b) for a, b in zip(decisions, decisions[1:])])
    intervention = holm([paired(a[:len(b)], [r["strict"] for r in b])
                         for a, b in zip(decisions, floating)])
    refinements = []
    for i, row in enumerate(batches["refinement"]):
        base = batches["fixed"][i//2]["result"]
        current = row["result"]
        refinements.append(dict(
            seed=row["case"]["seed"], **row["case"]["spec"],
            changed=base["strict"] != current["strict"],
            corner_delta_um=abs(base["corner_error_um"] - current["corner_error_um"]),
            contacts_changed=base["contacts"] != current["contacts"],
        ))
    all_rows = [r for rows in batches.values() for r in rows]
    rail_rows = [r for r in all_rows if "rails" in r]
    rail_summary = {}
    for width in WIDTHS:
        selected = [r for r in rail_rows if r["case"]["spec"]["width"] == width]
        rail_summary[width] = dict(
            n=len(selected), max_overlap_um=max(r["rails"]["rail_overlap_um"] for r in selected),
            max_stroke_um=max(r["rails"]["stroke_um"] for r in selected),
            max_before_rail_um=max(r["rails"]["before_rail_um"] for r in selected),
            max_end_stroke_um=max(r["rails"]["end_stroke_um"] for r in selected),
            max_unsampled_peak_N=max(
                r["rails"]["insert_rail_peak_N"]-r["result"]["guide_sample_peak_N"] for r in selected),
        )
    return dict(
        trials=len(all_rows), total_steps=sum(r["result"]["steps"] for r in all_rows),
        controls={row["case"]["name"]: row["result"]["failed"] for row in batches["controls"]},
        widths_mm=WIDTHS, free_probability=[rigid_probability(w) for w in WIDTHS],
        fixed=[by_width(col) for col in fixed],
        fixed_matched=[by_width(a[:len(b)]) for a, b in zip(fixed, floating)],
        floating=[by_width(col) for col in floating],
        seed_patterns=Counter("".join(str(int(val)) for val in values) for values in zip(*decisions)),
        adjacent=adjacent, fixed_vs_floating=intervention,
        max_peak_um=max(r["result"]["peak_um"] for r in all_rows),
        numeric_failures=sum("numeric" in r["result"]["failed"] for r in all_rows),
        rails=rail_summary, refinement=refinements)


def export(directory, header, batches):
    data = summary(batches)
    directory.mkdir(parents=True, exist_ok=False)
    trials = directory / "trials.csv"
    with trials.open("x", encoding="utf-8", newline="") as out:
        writer = None
        for rows in batches.values():
            for row in rows:
                case = row["case"]
                opts = dict(width=6.5, step=20, bias=0., yaw=0., missing=-1, reverse=False)
                opts.update(case["spec"])
                result = {**row["result"], "failed": "|".join(row["result"]["failed"])}
                line = dict(batch=case["batch"], seed=case.get("seed"), name=case.get("name"),
                            floating=case["floating"], motion=json.dumps(case["motion"]),
                            **opts, **result, **row.get("rails", {}))
                if writer is None:
                    writer = csv.DictWriter(out, fieldnames=list(line), lineterminator="\n")
                    writer.writeheader()
                writer.writerow(line)
    draw_pairs(batches, free_interval, directory / "pairs.png")
    data["trials_sha256"] = sha256(trials.read_bytes()).hexdigest()
    source = Path(__file__).resolve().parents[1]
    tools = ("engine/flexlock/window_replay.py", "tools/check_ffc_window.py",
             "tools/ffc_window_report.py", "tools/ffc_window_plot.py")
    data["analysis_sha256"] = {p: sha256((source / p).read_bytes()).hexdigest() for p in tools}
    with (directory / "summary.json").open("x", encoding="utf-8") as out:
        json.dump(dict(provenance=header, **data), out, indent=2, allow_nan=False)
        out.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batches", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--replay", action="store_true", help="Create rails.jsonl from dynamic replay")
    args = parser.parse_args()
    root = args.batches.resolve()
    header, batches = read_batches(root)
    rails(root, header, batches, args.replay)
    export(args.output, header, batches)


if __name__ == "__main__":
    main()
