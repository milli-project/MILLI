"""Paired sensitivity analysis on verified v4 bundles. Never change native outcomes."""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
from statistics import mean

import numpy as np

from milli_eval.common import load, local, require
from milli_eval.verify import verify


def index(root, axis="policy"):
    receipt = verify(root, allow_incomplete=True)
    report = load(root / "evaluation.json")
    manifest = load(root / "records/manifest.json")
    require(report["run_id"] == receipt["run_id"], "mixed evaluation files")
    variants = defaultdict(dict)
    for key, row in manifest["episodes"].items():
        transfer = axis == "robot"
        group = variants[row["robot"] if transfer else row["variant"]]
        identity = (row["task"], row["variant"] if transfer else row["robot"], row["track"], row["seed"], row["repeat"], row.get("case_key")
                    if row["track"] == "fixed" else None)
        require(identity not in group, f"ambiguous repeated episode {identity}")
        entry = dict(row=row, score=report["episodes"][key])
        if row["score_status"] == "scored":
            raw = local(root, row["raw"])
            entry["launch"] = load(raw / "launch.json")
            entry["layout"] = load(raw / "layout.json") if row.get("layout_sha256") else {}
        group[identity] = entry
    return variants, receipt


def comparable(entry, axis):
    r, launch = entry["row"], entry["launch"]
    layout = entry["layout"].copy()
    options = launch["options"].copy()
    controls = {k: r.get(k) for k in ("robot", "arm", "track", "posture", "budget", "start",
                "input_cameras", "visual_profile", "exposure_mode", "privileged", "rules_sha256")}
    controls.update({k: launch.get(k) for k in ("views", "hand", "revision", "release", "build")})
    if axis != "policy":
        controls.update({k: r.get(k) for k in ("method", "checkpoint", "checkpoint_sha256", "label")})
    if axis == "robot":
        # Native robot geometry, mounted hands and rig IDs differ. Keep the
        # actual placement, object parameters, time budget and camera inputs.
        for key in ("arm", "model_sha"):
            layout.pop(key, None)
        for key in ("arm", "robot"):
            controls.pop(key, None)
    if axis == "difficulty":
        layout.pop("difficulty", None)
        options.pop("difficulty", None)
    if axis == "language":
        options.pop("language", None)
    return dict(layout=layout, options=options, **controls)


def binary(value):
    return {"PASS": 1, "FAIL": 0}.get(value)


def paired(left, right, axis):
    """Keep missing evidence visible, including episodes planned on only one side."""
    pairs = []
    for key in sorted(left.keys() | right.keys(), key=str):
        a, b = left.get(key), right.get(key)
        row = dict(task=key[0], robot=key[1], track=key[2], seed=key[3], repeat=key[4],
                   baseline=a["row"]["episode_id"] if a else None,
                   candidate=b["row"]["episode_id"] if b else None)
        if axis == "robot":
            row["variant"] = row.pop("robot")
            row["robot"] = " → ".join(e["row"]["robot"] if e else "?" for e in (a, b))
        pairs.append(row)
        if not a or not b:
            row["status"] = "missing_candidate" if a else "missing_baseline"
            continue
        if any(e["row"]["score_status"] != "scored" for e in (a, b)):
            row["status"] = "unscored"
            continue
        x, y = comparable(a, axis), comparable(b, axis)
        if x != y:
            row.update(status="mismatch", fields=sorted(k for k in x if x[k] != y[k]))
            continue
        if axis == "robot":
            require(a["row"]["robot"] != b["row"]["robot"], "expected different robots")
            row.update(before=a["row"]["robot"], after=b["row"]["robot"])
        elif axis != "policy":
            default = "nominal" if axis == "difficulty" else "zh"
            values = [e["launch"]["options"].get(axis, default) for e in (a, b)]
            require(values[0] != values[1], f"no {axis} intervention for {key}")
            row.update(before=values[0], after=values[1])
        row.update(status="matched", budget=a["row"]["budget"])
        checks_a, checks_b = (e["score"].get("checks", {}) for e in (a, b))
        # Changes in reachability are separate from observed PASS ↔ FAIL changes.
        transitions = defaultdict(list)
        for check in sorted(checks_a.keys() | checks_b.keys()):
            u = checks_a.get(check, {}).get("status", "ABSENT")
            v = checks_b.get(check, {}).get("status", "ABSENT")
            if u != v:
                transitions[f"{u} → {v}"].append(check)
        row["check_changes"] = json.dumps(transitions, ensure_ascii=False)
        for name, e in (("base", a), ("test", b)):
            score = e["score"]
            row[name + "_score"] = score.get("episode_score")
            row[name + "_success"] = binary(score["functional"])
            row[name + "_safety"] = binary(score["gates"]["safety"])
            row[name + "_steps"] = e["row"]["steps"]
        for metric in ("score", "success", "safety"):
            u, v = row["base_"+metric], row["test_"+metric]
            row["delta_"+metric] = v - u if u is not None and v is not None else None
    return pairs


def task_mean(rows, metric):
    by_task = defaultdict(list)
    for r in rows:
        by_task[r["task"]].append(r["delta_" + metric])
    return mean(mean(values) for values in by_task.values())


def interval(values):
    rng = np.random.default_rng(7341)
    samples = np.concatenate([rng.choice(values, (100, len(values))).mean(axis=1) for _ in range(20)])
    return np.quantile(samples, [.025, .975]).tolist()


def summarize(rows):
    matched = [r for r in rows if r["status"] == "matched"]
    result = dict(planned=len(rows), matched=len(matched), tasks=len({r["task"] for r in rows}),
                  statuses=dict(Counter(r["status"] for r in rows)))
    for metric in ("score", "success", "safety"):
        usable = [r for r in matched if r["delta_"+metric] is not None]
        deltas = [r["delta_"+metric] for r in usable]
        info = dict(n=len(usable), missing=len(matched)-len(usable),
                    mean_delta=mean(deltas) if deltas else None,
                    improved=sum(v > 0 for v in deltas), regressed=sum(v < 0 for v in deltas),
                    tied=deltas.count(0), ci95=None, task_macro_ci95=None,
                    task_macro_delta=task_mean(usable, metric) if usable and len(usable) == len(rows) else None)
        # Cluster by seed to keep shared layouts together. A diagnostic or
        # incomplete grid has no inferential interval, irrespective of sample size.
        clusters = defaultdict(list)
        for r in usable:
            clusters[r["seed"]].append(r)
        if (len(usable) == len(rows) and len(clusters) >= 10 and None not in clusters and
                all(r["budget"] == "full-budget" and r["track"] != "fixed" for r in usable)):
            grid = {tuple(sorted((r["task"], r["robot"], r["repeat"]) for r in group))
                    for group in clusters.values()}
            if len(grid) == 1:
                ordered = [clusters[s] for s in sorted(clusters)]
                info["ci95"] = interval([mean(r["delta_"+metric] for r in group) for group in ordered])
                info["task_macro_ci95"] = interval([task_mean(group, metric) for group in ordered])
        result[metric] = info
    return result


def write(out, pairs, metadata):
    require(pairs, "empty comparison")
    out.mkdir(parents=True, exist_ok=False)
    groups = defaultdict(list)
    for row in pairs:
        groups[row["task"], row["robot"]].append(row)
    summary = dict(**metadata, overall=summarize(pairs), groups=[
        dict(task=k[0], robot=k[1], **summarize(v)) for k, v in groups.items()])
    (out / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    with (out / "pairs.csv").open("x", encoding="utf-8-sig", newline="") as stream:
        w = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in pairs for k in r)))
        w.writeheader()
        w.writerows(pairs)
    return summary["overall"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("bundle", type=Path)
    p.add_argument("--other", type=Path, help="second verified bundle, defaults to the first")
    p.add_argument("--axis", choices=("difficulty", "language", "policy", "robot"), required=True)
    p.add_argument("--baseline", required=True)
    p.add_argument("--candidate", required=True)
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    a, ra = index(args.bundle, args.axis)
    b, rb = index(args.other, args.axis) if args.other else (a, ra)
    require(args.baseline in a and args.candidate in b, "unknown variant or robot")
    results = paired(a[args.baseline], b[args.candidate], args.axis)
    require(len({r["budget"] for r in results if r["status"] == "matched"}) <= 1,
            "cannot pool diagnostic and full-budget episodes")
    require(len({(r.get("before"), r.get("after")) for r in results if r["status"] == "matched"}) <= 1,
            "mixed interventions")
    meta = dict(axis=args.axis, baseline=args.baseline, candidate=args.candidate,
                baseline_run=ra["run_id"], candidate_run=rb["run_id"])
    stats = write(args.out, results, meta)
    print(json.dumps(stats, indent=2))
    if stats["matched"] != stats["planned"]:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
