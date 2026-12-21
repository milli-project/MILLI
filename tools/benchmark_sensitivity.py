"""Measure sensitivity to gripper aperture bias on privileged Everyday trajectories."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import hashlib
from html import escape
import json
from pathlib import Path

import mujoco
import numpy as np

from milli_eval.common import fingerprint, require
from milli_eval.protocol_v2 import assess, digest, public_result
from milli_sim import environment
from runner import milli
from tools.benchmark_controls import references


def perturb(commands, arms, low, high, bias_um):
    """Offset only aperture setpoints (metres), leaving all joints and timing intact."""
    adjusted = np.array(commands, dtype=np.float64, copy=True)
    require(adjusted.ndim == 2 and adjusted.shape[1] == len(low) == len(high)
            and arms > 0 and len(low) % arms == 0, "invalid joint action blocks")
    require(np.isfinite(adjusted).all() and (adjusted >= low).all() and (adjusted <= high).all(),
            "invalid reference actions")
    width = len(low) // arms
    apertures = slice(width - 1, None, width)
    target = adjusted[:, apertures] + bias_um * 1e-6
    bounded = np.clip(target, low[apertures], high[apertures])
    adjusted[:, apertures] = bounded
    return adjusted, int(np.count_nonzero(bounded != target))


def rollout(job):
    name, robot, seed, bias = job
    with environment("life/" + name, arm=robot, observation="proprio", hz=50) as (_, env):
        from milli_living.reference import example
        env.prepare(seed)
        plan = example(env)
        nominal = np.asarray(plan.commands, dtype="<f8")
        actions, clipped = perturb(nominal, len(env.arms), env.action_space.low, env.action_space.high, bias)
        env.protocol = replace(env.protocol, horizon=len(actions)).validate()
        layout = fingerprint(env.manifest)
        env.reset(seed=seed)
        for steps, u in enumerate(actions, 1):
            _, _, terminated, truncated, _ = env.step(u)
            if terminated or truncated:
                break
        metrics = env.report()
        verdict = public_result(name, assess(name, metrics))
        if clipped and steps < len(actions):
            _, clipped = perturb(nominal[:steps], len(env.arms), env.action_space.low, env.action_space.high, bias)
        return dict(task=name, robot=robot, seed=seed, bias_um=bias, layout=layout,
                    nominal_sha256=hashlib.sha256(nominal.tobytes()).hexdigest(),
                    executed_sha256=hashlib.sha256(actions[:steps].astype("<f8", copy=False).tobytes()).hexdigest(),
                    planned_steps=len(actions), steps=steps, clipped_setpoints=clipped,
                    functional=verdict["functional"], safety=verdict["groups"]["safety"],
                    strict=metrics["strict"], fault=metrics["fault"],
                    measurements={k: v for k, v in metrics.items() if type(v) in (float, int, bool)},
                    failed=[k for k, v in verdict["checks"].items() if v == "FAIL"],
                    final_phase=plan.phases[steps-1], first_violation=metrics["geometry"]["first_violation"])


def measure(job):
    try:
        return rollout(job)
    except Exception as exc:
        name, robot, seed, bias = job
        return dict(task=name, robot=robot, seed=seed, bias_um=bias, error=f"{type(exc).__name__}: {exc}")


def label(row, baseline):
    if "error" in row:
        return "error"
    if not baseline.get("strict") or baseline.get("safety") != "PASS" or baseline.get("functional") != "PASS":
        return "invalid_reference"
    if any(row[k] != baseline[k] for k in ("layout", "nominal_sha256", "planned_steps", "robot", "seed")):
        return "mismatch"
    if row["fault"]:
        return "fault"
    if row.get("first_violation"):
        return "geometry"
    if row["safety"] == "FAIL":
        return "unsafe"
    if row["functional"] == "FAIL":
        return "failed"
    if row["strict"] and row["functional"] == row["safety"] == "PASS":
        return "passed"
    return "unknown"


def report(out, rows, biases):
    grid = {}
    for r in rows:
        grid.setdefault(r["task"], {})[r["bias_um"]] = r
    for group in grid.values():
        for r in group.values():
            r["status"] = label(r, group[0])
    doc = dict(privileged=True, command="joint", hz=50, mujoco=mujoco.__version__, rules=digest(),
               release=milli.sha(milli.HERE / "inventory.json"),
               biases_um=biases, rows=rows)
    (out / "sensitivity.json").write_text(json.dumps(doc, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                                          encoding="utf-8")
    names = dict(passed="通过", failed="功能失败", unsafe="安全失败", geometry="几何异常", fault="仿真终止", unknown="未知",
                 error="执行异常", invalid_reference="基线无效", mismatch="条件不符")
    html = ['''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>MILLI · 夹爪开度偏差</title><style>
body{font:15px/1.65 system-ui;max-width:1100px;margin:40px auto;padding:0 18px;color:#16364a;background:#f8fafc}
section{overflow:auto}table{white-space:nowrap;border-spacing:4px}th,td{padding:12px;border-radius:5px}
th{background:#17354a;color:white}td{background:#eceef0;text-align:center}td small{display:block}
.passed{background:#d3f2e7;color:#105841}.failed{background:#fee9ca;color:#7d4712}
.unsafe,.fault,.geometry{background:#ffe0df;color:#902a30}a{color:#076c70}</style>
<h1>夹爪开度偏差实验</h1><p>列标题是夹爪开度指令偏差，负值收紧，正值放宽。每行固定参考动作、机器人和布局。
小字列出失败判据。功能与安全分别记录，颜色优先标出安全问题。</p>
<section><table><thead><tr><th>任务 · 机器人 · 种子</th>''']
    html.extend(f'<th>{b:+d} µm</th>' if b else '<th>原始动作</th>' for b in biases)
    html.append('</tr></thead><tbody>')
    for task, group in grid.items():
        base = group[0]
        html.append(f'<tr><th>{escape(task)} · {escape(base["robot"])} · {base["seed"]}</th>')
        for b in biases:
            r = group[b]
            detail = r.get("error") or r.get("fault") or ", ".join(r.get("failed", []))
            measurement = ""
            for key, title, unit in (("swing_deg", "开门", "°"), ("green_lost", "损失绿叶", " 片"),
                                     ("insertion_mm", "插入", " mm")):
                if key in r.get("measurements", {}):
                    measurement = f'{title} {r["measurements"][key]:.5g}{unit}'
                    break
            html.append(f'<td class="{r["status"]}">{names[r["status"]]}<small>{measurement}</small>'
                        f'<small>{escape(detail)}</small></td>')
        html.append('</tr>')
    html.append('''</tbody></table></section><p>工程参考轨迹使用初始几何。各点只测一个固定布局，不能推断策略成功率或硬件容差。
开度限制在机器人允许范围内。<a href="sensitivity.json">查看限幅次数、动作摘要、末阶段及核对信息</a></p></html>''')
    (out / "index.html").write_text("".join(html), encoding="utf-8")
    return all(r["status"] in ("passed", "failed", "unsafe") for r in rows)


def main():
    refs = references()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--tasks", nargs="+", choices=refs, default=["door-key", "yellow-leaf", "change-refill"])
    parser.add_argument("--bias-um", type=int, nargs="+", default=[-200, -100, 100, 200])
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args()
    if args.jobs < 1 or len(set(args.tasks)) != len(args.tasks) or not any(args.bias_um):
        parser.error("expected distinct tasks, a nonzero offset and at least one worker")
    biases = sorted(set(args.bias_um) | {0})
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    jobs = [(name, *refs[name][:2], b) for b in biases for name in args.tasks]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(measure, jobs))
    passed = report(out, rows, biases)
    for r in rows:
        print(r["task"], r["bias_um"], r["status"], r.get("error", r.get("failed")))
    if not passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
