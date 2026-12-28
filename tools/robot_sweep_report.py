"""Validate and summarize fixed-target negative controls across registered robots."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import re

from tools.check_robot_sweep import registered


METRICS = ("max_depth_mm", "max_normal_N", "fk_position_mm", "fk_angle_deg", "joint_drift_rad")


def validate(row):
    """Reject incomplete ledgers without hiding failed or stopped attempts."""
    if type(row["seed"]) is not int or row["seed"] < 0 or type(row["horizon"]) is not int or row["horizon"] < 1:
        raise ValueError("Invalid seed or horizon")
    if row["status"] == "error":
        if not row.get("error") or not isinstance(row.get("message"), str) or "trace" in row:
            raise ValueError("Invalid execution error")
        return
    if "initial_target_gap_rad" in row:
        gap = row["initial_target_gap_rad"]
        if not (type(gap) in (int, float) and 0 <= gap < math.inf):
            raise ValueError("Invalid standby target gap")
        if not set(row["standby_lifted"]) <= set(row["sides"]):
            raise ValueError("Invalid lifted home pose")
    if (row["reset_method"] != "mj_forward-copy"
            or not all(re.fullmatch(r"[0-9a-f]{64}", row[k]) for k in ("physical_reset_sha256", "trace"))
            or not all(type(row[k]) in (float, int) and 0 <= row[k] < math.inf
                       for k in (*METRICS, "reset_normal_N", "reset_depth_mm"))
            or row["reset_normal_N"] > row["max_normal_N"] or row["reset_depth_mm"] > row["max_depth_mm"]
            or not 0 < row["steps"] <= row["horizon"]
            or row["hz"] != (50 if row["domain"] == "scientific" else 20)
            or not 0 < row["timestep_s"] <= 1./row["hz"]
            or not math.isclose(1./(row["timestep_s"]*row["hz"]), round(1./(row["timestep_s"]*row["hz"])),
                                abs_tol=1e-7, rel_tol=0.)
            or not row["sides"] or len(row["sides"]) != len(set(row["sides"]))
            or type(row["strict"]) is not bool or type(row["truncated"]) is not bool
            or type(row["terminated"]) is not bool or not (row["terminated"] or row["truncated"])):
        raise ValueError(f"Invalid record for {row['task']} / {row['robot']}")
    expected = ("unexpected_success" if row["strict"] else "fault" if row["fault"]
                else "early_stop" if row["steps"] != row["horizon"] else "complete")
    if row["status"] != expected:
        raise ValueError("Status inconsistent with observed terminal state")


def summarize(rows):
    sampled = [r for r in rows if r["status"] != "error"]
    totals = dict(records=len(rows), statuses=dict(Counter(r["status"] for r in rows)),
                  steps=sum(r["steps"] for r in sampled), metrics={})
    verified = sum("initial_target_gap_rad" in r for r in sampled)
    if verified and verified != len(sampled):
        raise ValueError("Mixed standby measurement protocols")
    metrics = (*METRICS, "initial_target_gap_rad") if verified else METRICS
    for key in metrics:
        if not sampled:
            continue
        peak = max(sampled, key=lambda row: row[key])
        totals["metrics"][key] = dict(peak=peak[key], task=peak["task"], robot=peak["robot"], seed=peak["seed"])
    return totals


def audit(files, jobs=None):
    """Every input file must contain exactly one occurrence of each selected pair."""
    expected = set(registered() if jobs is None else jobs)
    seeds = set()
    all_rows, sources = [], []
    horizon = None
    for path in files:
        content = path.read_bytes()
        rows = [json.loads(line) for line in content.splitlines()]
        observed = {(r["task"], r["robot"], r["domain"]) for r in rows}
        if observed != expected or not rows or len(rows) != len(observed):
            raise ValueError(f"Duplicate, missing or unregistered pair in {path}")
        seed = rows[0]["seed"]
        if horizon is None:
            horizon = rows[0]["horizon"]
        if seed in seeds or any((r["seed"], r["horizon"]) != (seed, horizon) for r in rows):
            raise ValueError("Repeated or mixed seeds or horizons")
        seeds.add(seed)
        sources.append(dict(seed=seed, file=path.name, sha256=hashlib.sha256(content).hexdigest()))
        for row in rows:
            validate(row)
        all_rows.extend(rows)
    if not all_rows:
        raise ValueError("No observations")
    report = dict(protocol="milli.robot/1", control="initial joint targets", horizon=horizon,
                  pairs=len(expected), seeds=sorted(seeds), sources=sources, overall=summarize(all_rows),
                  problems=[r for r in all_rows if r["status"] != "complete"])
    for key in ("domain", "robot"):
        groups = defaultdict(list)
        for row in all_rows:
            groups[row[key]].append(row)
        report["by_"+key] = {name: summarize(part) for name, part in sorted(groups.items())}
    return report, all_rows


def attach_sweeps(registry, files):
    summary, rows = audit(files)
    by_task = {t["key"]: t for tasks in registry.values() for t in tasks}
    for row in rows:
        task = by_task[row["task"]]
        task.setdefault("controls", []).append({k: row[k] for k in ("seed", "robot", "status", "sides",
                                                "steps", "hz", "attempt", "trace", "physical_reset_sha256",
                                                *METRICS, "standby_lifted", "initial_target_gap_rad",
                                                "error", "message", "fault") if k in row})
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("files", nargs="+", type=Path)
    p.add_argument("--tasks", nargs="+")
    p.add_argument("--robots", nargs="+")
    args = p.parse_args()
    report, _ = audit(args.files, registered(args.tasks, args.robots))
    with args.out.open("x", encoding="utf-8") as stream:
        print(json.dumps(report, allow_nan=False, ensure_ascii=False, indent=2), file=stream)
    print(report["overall"]["statuses"])
    return int(bool(report["problems"]))


if __name__ == "__main__":
    raise SystemExit(main())
