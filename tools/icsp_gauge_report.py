"""Check the AC-One records and summarize the paired hole-position experiment."""
import argparse
from collections import Counter
from hashlib import sha256
import json
from math import hypot, sqrt
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import binomtest
import milli_sim

from .check_icsp_gauge import DIAMETERS, PATTERNS, cases, digest, manifest


def verify_record(case, result, plan_hash):
    r = result
    if (r["steps"] * case["step"] != 1000*r["issued"] or r["commands"] < r["issued"]
            or (not r["halt"] and r["commands"] != r["issued"])):
        raise ValueError("Wrong command or integration count")
    if r["commands"] == r["issued"] and r["command_sha256"] != r["issued_sha256"]:
        raise ValueError("Unmatched input stream")
    if case["action"] in ("nominal", "bent", "missing") and r["command_sha256"] != plan_hash:
        raise ValueError("Unexpected correction supplied to a registration trial")
    nominal = not r["design_fails"]
    other = set(r["design_fails"]) - {"through_all"}
    observed = not r["halt"] and not other and all(r["observed_through"])
    if nominal != r["design_pass"] or observed != r["observed_fit"]:
        raise ValueError("Inconsistent diagnostics")
    if case["mode"] is None and r["observed_through"] != r["design_through"]:
        raise ValueError("Unshifted geometry must agree with the native audit")
    if r["force_balance_error_N"] > 1.e-8:
        raise ValueError("Lead force discrepancy")
    json.dumps(r, allow_nan=False)


def read(root):
    """Only read the exact case list and the matching metrology implementation."""
    from throughhole.gauge import Plan, REFERENCE, registration
    meta = json.loads((root / "manifest.json").read_text())
    if meta != dict(manifest(), archive=digest(root / "plan.npz")):
        raise ValueError("Mismatched plan or software version")
    with np.load(root / "plan.npz") as archive:
        plan = Plan(**archive)
    records = []
    for i, case in enumerate(cases()):
        path = root / f"{i:03d}.json"
        item = json.loads(path.read_text())
        if item["case"] != case:
            raise ValueError(f"Wrong condition in {path.name}")
        r = item["result"]
        verify_record(case, r, plan.digest)
        if "snapshot_sha256" in r:
            if r["snapshot_sha256"] != digest(path.with_suffix(".npz")):
                raise ValueError("Snapshot changed")
            with np.load(path.with_suffix(".npz")) as frames:
                q = frames["align"]
            orientation = Rotation.from_quat(np.roll(q[19:23], -1)).as_matrix()
            relative = Rotation.from_matrix(REFERENCE.R.T @ orientation)
            r["alignment_rotvec_deg"] = relative.as_rotvec(degrees=True).tolist()
        if case["mode"]:
            expected = registration(case["seed"], case["mode"])
            np.testing.assert_array_equal(r["offsets_mm"], expected)
        records.append(item)
    if not records[0]["result"]["matched_reference"]:
        raise ValueError("Missing full aligned replay")
    meta.pop("cases")
    return meta, records


def statistics(rows):
    flags = Counter(tag for r in rows for tag in r["design_fails"])
    return dict(n=len(rows), optimal=sum(r["optimal_um"] > 0. for r in rows),
                centred=sum(r["centred_um"] > 0. for r in rows),
                passed=sum(r["observed_fit"] for r in rows),
                all_apices=sum(r["deepest_apex"] == [1, 2, 3, 4, 5, 6] for r in rows),
                halted=sum(r["halt"] for r in rows), flags=flags,
                nominal_disagreements=sum(r["design_pass"] != r["observed_fit"] for r in rows))


def paired(common, alternating):
    if len(common) != len(alternating) or not common:
        raise ValueError("Unmatched patterns")
    a = b = 0
    for x, y in zip(common, alternating):
        if abs(x["centred_um"]-y["centred_um"]) > 1.e-9:
            raise ValueError("Different centred margins")
        a += int(x["observed_fit"] and not y["observed_fit"])
        b += int(y["observed_fit"] and not x["observed_fit"])
    p = float(binomtest(a, a+b).pvalue) if a+b else 1.
    return dict(common_only=a, alternating_only=b, p=p)


def adjust(tests):
    last = 0.
    for i, row in enumerate(sorted(tests, key=lambda r: r["p"])):
        last = min(1., max(last, row["p"]*(len(tests)-i)))
        row["holm"] = last
    return tests


def adjacent(base):
    """A separate exploratory family of four within-pattern width contrasts."""
    results = []
    for mode in PATTERNS:
        columns = [[r["result"]["observed_fit"] for r in base
                    if r["case"]["mode"] == mode and r["case"]["diameter"] == size]
                   for size in DIAMETERS]
        for j, (x, y) in enumerate(zip(columns, columns[1:])):
            if len(x) != 16 or len(y) != 16:
                raise ValueError("Unmatched seed count")
            better = sum(b and not a for a, b in zip(x, y))
            worse = sum(a and not b for a, b in zip(x, y))
            p = float(binomtest(better, better+worse).pvalue) if better+worse else 1.
            results.append(dict(mode=mode, lower=DIAMETERS[j], upper=DIAMETERS[j+1],
                                better=better, worse=worse, p=p))
    return adjust(results)


def axial_signatures(rows):
    """A single, fully sliding contact on the straight shank or entry bevel.

    With slope k, axial projection of the normal is k/hypot(1,k) and
    the axial component of the opposing friction is mu/hypot(1,k).
    Multiple contacts, sticking or twist need not reproduce these values.
    """
    mu = .21
    bevel = (.635/2-.145)/.38
    def projection(k):
        return (k+mu)/hypot(1., k)
    results = dict(shank=projection(0.), bevel_face=projection(bevel),
                   bevel_corner=projection(sqrt(2.)*bevel))
    for stage, group in (("stopped", [r for r in rows if r["halt"]]),
                         ("completed", [r for r in rows if not r["halt"]])):
        ratios = [r["axial_at_normal_peak_N"]/r["barrel_normal_N"] for r in group
                  if r["barrel_normal_N"] > .001]
        results[stage] = dict(n=len(group), included=len(ratios))
        if ratios:
            results[stage].update(low=min(ratios), median=float(np.median(ratios)), high=max(ratios))
    return results


def summarise(items):
    base = [r for r in items if r["case"]["step"] == 25.]
    tiers = []
    for diameter in DIAMETERS:
        groups = [[i["result"] for i in base if i["case"]["diameter"] == diameter
                   and i["case"]["mode"] == mode] for mode in PATTERNS]
        tiers.append(dict(diameter=diameter, common=statistics(groups[0]),
                          alternating=statistics(groups[1]), **paired(*groups)))
    fine = []
    for item in items[len(base):]:
        case, r = item["case"], item["result"]
        match, = [i["result"] for i in base if i["case"] == dict(case, step=25.)]
        if r["command_sha256"] != match["command_sha256"]:
            raise ValueError("Step-size comparison has different motor inputs")
        fine.append(dict(case=case, changed=r["observed_fit"] != match["observed_fit"],
                         changed_stop=r["halt"] != match["halt"],
                         issued_delta_ms=r["issued"] - match["issued"],
                         normal_delta_N=r["barrel_normal_N"]-match["barrel_normal_N"],
                         incident_delta_N=r["incident_N"]-match["incident_N"]))
    rows = [r["result"] for r in items]
    return dict(
        trials=len(rows), steps=sum(r["steps"] for r in rows),
        decomposed_steps=sum(r["decomposed_steps"] for r in rows),
        force_balance_error_N=max(r["force_balance_error_N"] for r in rows),
        numeric_flags=Counter(tag for r in rows for tag in r["design_fails"]
                              if tag in ("peak_pin", "all_contacts", "solver")),
        registration=adjust(tiers), adjacent=adjacent(base), refinement=fine,
        force_ratios=axial_signatures([i["result"] for i in base if i["case"]["mode"]]))


def export(root, output):
    meta, rows = read(root)
    summary = summarise(rows)
    output.mkdir(parents=True, exist_ok=False)
    text = "".join(json.dumps(r, separators=(",", ":"), allow_nan=False) + "\n" for r in rows)
    with (output / "trials.jsonl").open("x", encoding="utf-8", newline="") as f:
        f.write(text)
    with (output / "summary.json").open("x", encoding="utf-8") as f:
        record = dict(provenance=meta, report_sha256=digest(__file__),
                      trials_sha256=sha256(text.encode()).hexdigest(), **summary)
        print(json.dumps(record, indent=2, allow_nan=False), file=f)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    with milli_sim.session():
        export(root, output)


if __name__ == "__main__":
    main()
