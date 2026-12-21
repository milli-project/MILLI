"""Run paired Everyday reference trajectories and injected mistakes, then audit each tape."""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from html import escape
import json
from pathlib import Path
import subprocess
import sys

from milli_eval.common import load, require
from milli_eval.protocol_v2 import assess, public_result, public_rules
from milli_sim import ROOT, session


# Require the intended failure. A dropped key before insertion, for example,
# does not test whether turning without pulling is sufficient to open a door.
FAULT_CHECKS = {
    "lens": {"misindex": "inserted", "unlocked": "latched"},
    "earbuds": {"swapped": "bud_fit", "open": "lid_closed"},
    "binder": {"skew": "threaded", "open": "open_deg"},
    "stapler": {"edge": "in_guide", "open": "open_deg"},
    "zipper": {"unseated": "inserted"},
    "lint-filter": {"miss": "hooks"},
    "door-key": {"insert": "unlocked", "turn": "swing_deg"},
    "lockbox": {"insert": "unlocked", "turn": "lid_deg"},
    "ear-tip": {"shallow": "seated", "across": "seated"},
    "zip-bag": {"skip": "closed"},
    "laptop-usbc": {"shallow": "seated"},
    "laptop-power": {"shallow": "seated"},
    "keycap": {"offset": "seated"},
    "bottle": {"press": "clockwise_deg", "partial": "clockwise_deg"},
    "yellow-leaf": {"open": "detached"},
    "shirt-button": {"press": "through"},
    "refill": {"short": "seated"},
    "change-refill": {"reuse": "put_aside", "empty": "fed"},
    "remote": {"one": "cells"},
}


def run(*args):
    cmd = [sys.executable, str(ROOT / "tools/life.py"), *map(str, args)]
    result = subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True)
    if result.returncode:
        detail = (result.stderr or result.stdout).strip().splitlines()
        raise RuntimeError(detail[-1] if detail else f"{args[0]} exited with {result.returncode}")
    return json.loads(result.stdout)


def check(folder, task, fault, robot, seed):
    if not folder.exists():
        args = ["demo", task, folder, "--arm", robot, "--seed", seed,
                "--record", "--observation", "proprio", "--raw-only"]
        if fault:
            args.extend(("--fault", fault))
        run(*args)
    tag = load(folder / "launch.json")
    require(tag["case"] == {"key": "life/" + task, "arm": robot} and
            tag["seed"] == seed and tag["privileged"] and tag["method"] == "privileged-reference" and
            tag["options"]["observation"] == "proprio" and tag["options"]["command"] == "joint" and
            tag["options"]["hz"] == 50 and tag["budget"] == "example" and tag["example_fault"] == fault,
            f"unexpected reference in {folder}")
    audit = run("audit", folder, "--check-reference")
    require(audit["verified"] and audit["physics"] and audit["regenerated_observations"], "incomplete replay")
    row = dict(task=task, condition=fault or "normal", steps=audit["steps"], verified=True,
               layout_sha=tag["layout_sha"])
    return assess_control(folder.parent, row)


def assess_control(out, r):
    tape = load(out / (r["task"] + "-" + r["condition"]) / "report.json")
    metrics = tape["metrics"]
    assessment = assess(r["task"], metrics)
    result = public_result(r["task"], assessment)
    geometry = assessment["checks"]["motion_geometry"]
    rules = public_rules(r["task"])
    normal = r["condition"] == "normal"
    expected = "PASS" if normal else "FAIL"
    target = None if normal else FAULT_CHECKS[r["task"]][r["condition"]]
    target_met = metrics["strict"] if normal else target in result["failed"]
    r.update(expected=expected, actual=result["functional"], safety=result["groups"]["safety"],
             geometry=geometry, native_strict=metrics["strict"], expected_failure=target,
             failed=result["failed"], fault=metrics["fault"],
             safety_failed=[k for k, v in result["checks"].items()
                            if rules[k].group == "safety" and v == "FAIL"],
             matched=result["functional"] == expected and not metrics["fault"] and target_met
             and result["groups"]["safety"] == "PASS" and geometry == "PASS")
    r["action_sha256"] = tape["action_sha256"]
    r["first_violation"] = metrics.get("geometry", {}).get("first_violation")
    return r


def references():
    with session():
        from milli_living import TASKS
        from milli_living.expansion import catalog
        tasks = {k.split("/")[1]: ("ac", 4, t[2]) for k, t in TASKS.items()}
        for key, spec in catalog(None)["tasks"].items():
            tasks[key.split("/")[1]] = (spec["example_arms"][0], spec["example_seed"], spec["faults"])
    return tasks


def controls(out, name, robot, seed, faults):
    baseline = None
    rows = []
    for fault in ("", *faults):
        folder = out / (name + "-" + (fault or "normal"))
        try:
            row = check(folder, name, fault, robot, seed)
            if not fault:
                baseline = row["layout_sha"]
            require(row["layout_sha"] == baseline, "layout changed between controls")
        except Exception as exc:
            row = dict(task=name, condition=fault or "normal", error=str(exc), matched=False)
        row.update(robot=robot, seed=seed)
        rows.append(row)
        print(name, row["condition"], row.get("actual"), row.get("error", row.get("failed")), flush=True)
    return rows


def classify(rows):
    """A failed positive control cannot establish that a fault is discriminative."""
    baseline, actions = {}, set()
    for row in rows:
        name = row["task"]
        normal = row["condition"] == "normal"
        action = name, row.get("action_sha256")
        if not row.get("verified"):
            status = "audit_error"
        elif action in actions:
            status = "duplicate_actions"
        elif normal:
            status = "reference_pass" if row["matched"] else "reference_fail"
        elif not baseline.get(name):
            status = "inconclusive"
        else:
            status = "fault_detected" if row["matched"] else "unexpected_result"
        if normal:
            baseline[name] = status == "reference_pass"
        if row.get("verified"):
            actions.add(action)
        row["status"] = status
    counts = Counter(r["status"] for r in rows)
    return dict(budget="example", planned=len(rows), verified=sum(bool(r.get("verified")) for r in rows),
                matched=sum(r["matched"] for r in rows), statuses=dict(counts),
                validated=counts["reference_pass"] + counts["fault_detected"], rows=rows)


def write_report(out, rows):
    result = classify(rows)
    (out / "controls.json").write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    labels = {"reference_pass": "正常通过", "reference_fail": "基线失败", "inconclusive": "基线无效",
              "fault_detected": "识别错误", "unexpected_result": "判定异常",
              "duplicate_actions": "动作重复", "audit_error": "核验失败"}
    counts = result["statuses"]
    html = ['''<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>MILLI · 评分对照</title><style>
body{font:15px/1.6 system-ui;background:#f8fafb;color:#173449;max-width:1250px;margin:32px auto;padding:0 18px}
section{overflow:auto}table{border-collapse:collapse;width:100%;font-size:13px;background:white}
td,th{padding:9px;text-align:left;border-bottom:1px solid #e2e7ee;white-space:nowrap}
th{color:white;background:#15334a}tr.issue{background:#fff0df}a{color:#076c70}
td:last-child{white-space:normal;min-width:210px}p{max-width:80ch}b{color:#08665d}
</style><h1>Everyday 评分对照</h1>''']
    positives = sum(r["condition"] == "normal" for r in rows)
    html.append(f'<b>物理回放 {result["verified"]}/{len(rows)}　·　正常通过 '
                f'{counts.get("reference_pass", 0)}/{positives}　·　有效错误对照 '
                f'{counts.get("fault_detected", 0)}/{len(rows) - positives}</b>')
    html.append('''<p>参考控制器可读取初始几何，结果只用于检查仿真和评分。正常轨迹和反例均需通过安全和几何检查。
    如果正常轨迹失败，同一任务的反例将标为基线无效。点击条件可查看原始物理报告。</p>
    <p><a href="controls.json">下载汇总 JSON</a>　<label><input type="checkbox"
    onchange="document.querySelectorAll('tbody tr:not(.issue)').forEach(r=>r.hidden=this.checked)"> 只看需复查的记录</label></p>
    <section><table><thead><tr><th>任务</th><th>机器人</th><th>种子</th><th>条件</th><th>步数</th>
    <th>功能</th><th>安全</th><th>几何</th><th>结论</th><th>失败条件与首个物理异常</th></tr></thead><tbody>''')
    for r in rows:
        issue = r["status"] not in ("reference_pass", "fault_detected")
        details = r.get("error") or ", ".join(r.get("failed", []) + r.get("safety_failed", []))
        if r.get("expected_failure") and r["expected_failure"] not in r["failed"]:
            details = f'未命中 {r["expected_failure"]} · ' + details
        if r.get("first_violation"):
            v = r["first_violation"]
            details += f' · {v.get("time_s", "?")} s {v.get("reason", "")} ' + " / ".join(v.get("pair", ()))
        name, condition = escape(r["task"]), escape(r["condition"])
        linked = f'<a href="{name}-{condition}/report.json">{condition}</a>' if r.get("verified") else condition
        cells = [name, escape(r["robot"]), str(r["seed"]), linked, str(r.get("steps", "—")),
                 escape(r.get("actual", "—")), escape(r.get("safety", "—")), escape(r.get("geometry", "—")),
                 labels[r["status"]], escape(details)]
        html.append(('<tr class="issue">' if issue else "<tr>") + "".join(f"<td>{c}</td>" for c in cells) + "</tr>")
    (out / "index.html").write_text("".join(html) + "</tbody></table></section></html>", encoding="utf-8")
    return result


def main():
    tasks = references()
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--tasks", nargs="+", choices=tasks, default=list(tasks))
    p.add_argument("--robot", help="override each reference robot")
    p.add_argument("--seed", type=int, help="override each reference layout")
    p.add_argument("--jobs", type=int, default=1, help="concurrent workcells")
    p.add_argument("--resume", action="store_true", help="audit existing tapes before reusing them")
    args = p.parse_args()
    if len(set(args.tasks)) != len(args.tasks) or args.jobs < 1:
        p.error("expected distinct tasks and at least one worker")
    if args.seed is not None and not 0 <= args.seed < 2**32:
        p.error("expected a uint32 seed")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=args.resume)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        jobs = []
        for name in args.tasks:
            robot, seed, faults = tasks[name]
            jobs.append(pool.submit(controls, out, name, args.robot or robot,
                                    seed if args.seed is None else args.seed, faults))
        rows = [row for job in jobs for row in job.result()]
    result = write_report(out, rows)
    if result["validated"] != len(rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
