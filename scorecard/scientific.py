"""Command-line and standalone report for the native Scientific evaluation."""

import argparse
from collections import Counter
from html import escape
from pathlib import Path

from milli_eval import scientific as sci
from milli_eval.common import atomic, load, require, save
from .schedule import table

NAMES = {"single": "单机", "paired": "同型双机"}
STATES = {"pass": "通过", "fail": "未通过", "invalid": "证据无效", "missing": "缺失"}
POLICIES = {"native": "默认参考控制器", "joint_reference": "关节示教", "sdk": "SDK 提交",
            "unspecified": "策略未声明", "unassigned": "暂无判定", "mixed": "策略分列"}
GROUPS = ("by_policy", "by_robot_policy", "by_robot", "by_robot_seed", "by_seed", "by_task", "by_robot_task")


def _plan(path):
    return load(path / "plan.json" if path.is_dir() else path)


def _describe(plan):
    return dict(format=plan["format"], plan_sha256=plan["plan_sha256"],
                cases=dict(Counter(c["lane"] for c in plan["cases"])),
                excluded_pairs=len(plan["excluded"]), seeds=plan["selection"]["seeds"])


def _make(a):
    require(a.episodes > 0 and a.episodes <= 2**32, "positive episode count required")
    first = a.seed or [0]
    require(a.episodes == 1 or len(first) == 1, "use one starting seed with --episodes")
    seeds = first
    if a.episodes > 1:
        require(0 <= first[0] <= 2**32 - a.episodes, "seed range outside uint32")
        seeds = list(range(first[0], first[0] + a.episodes))
    plan = sci.build_plan(a.task, a.robot, seeds, paired=a.paired, spatial=a.spatial,
                          defaults=a.defaults)
    a.output.mkdir(exist_ok=False, parents=True)
    save(a.output / "plan.json", plan)
    table(a.output / "cases.csv", plan["cases"])
    table(a.output / "excluded.csv", plan["excluded"])
    return _describe(plan)


def _certify(a):
    require(not a.out.resolve().is_relative_to(a.episode.resolve()),
            "certification output must be outside the episode")
    a.out.mkdir(parents=True, exist_ok=False)
    row = sci.review(a.episode, a.out)
    save(a.out / "score.json", row)
    return row


def _compact(row):
    omit = {"native", "files", "failures"}
    return dict({k: v for k, v in row.items() if k not in omit},
                failures=" | ".join(row["failures"]))


def _rate(r, mode):
    if r["score_pct"] is not None:
        return f'{r["score_pct"]:.2f}%'
    if mode == "inspect":
        return "仅预览"
    if r["policy"] == "mixed":
        return "策略分列"
    return f'{r["lower_pct"]:.2f}–{r["upper_pct"]:.2f}%'


def render(card):
    """Escape all evidence strings and render a self-contained, searchable page."""
    def e(v):
        return escape(str(v), quote=True)

    def grid(labels, items):
        head = "".join(f"<th>{e(v)}</th>" for v in labels.split())
        body = "".join("<tr>" + "".join(f"<td>{e(v)}</td>" for v in item) + "</tr>"
                       for item in items)
        return (f"<div class=scroll><table><thead><tr>{head}</tr></thead>"
                f"<tbody>{body}</tbody></table></div>")

    mode = card["mode"]
    title = "逐步认证" if mode == "certify" else "检查预览"
    page = ['''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MILLI Scientific · 评测</title>
<style>
*{box-sizing:border-box}body{background:#f7f6f2;color:#142f32;font:15px/1.55 system-ui;
max-width:1140px;margin:auto;padding:2rem 4vw}header,section{border-top:3px solid #00665e;
margin:1rem 0 2rem;padding:.8rem 0}header{display:flex;justify-content:space-between;
flex-wrap:wrap;color:#00665e;letter-spacing:.08em}h1{font-size:clamp(22px,4vw,34px);
line-height:1.2}h2{margin:.35em 0}h3{margin-top:1.6rem}a,summary{color:#00665e}
strong{color:#00665e;font-size:1.2em}code{word-break:break-all}.scroll{overflow:auto}
table{width:100%;border-collapse:collapse;background:white;text-align:left;
font-variant-numeric:tabular-nums}th,td{padding:.5rem .75rem;border-bottom:1px solid #deebe7;
white-space:nowrap}th{background:#deebe7}tbody tr:hover{background:#edf6f3}details{margin:1rem 0}
summary{cursor:pointer}input{font:inherit;width:min(100%,340px);padding:.45rem .7rem;margin-left:1em;
border:1px solid #79918f;background:white}small{color:#4d6b6b}@media print{input,label{display:none}
body{font-size:10px;padding:0}th,td{white-space:normal;padding:2px}.scroll{overflow:visible}}
</style><header><b>MILLI &nbsp; SCIENTIFIC</b><span>50 Hz 控制 · 2 kHz 物理积分</span></header>''',
            f"<h1>科学仪器操作 · {title}</h1>",
            "<p>每个任务、本体和种子组合各占一次。单机与同型双机分别统计。各机型适用任务数可能不同。</p>"]
    page.append("<p>关节示教只统计已知指令序列的任务完成率。SDK 提交不自动认定为闭环策略。"
                "同组有多种指令来源时分表列出，不合并计算分数。</p>")
    if mode == "inspect":
        page.append("<p><strong>仅预览</strong>　未重新积分或逐步核对网格，不产生分数。</p>")
    else:
        page.append("<p>通过率按计划总数计算。证据无效或缺失时，仅展示这些回合全部失败至全部通过的区间。</p>")
    page.append('<p><a href="report.json">完整判定</a> · <a href="plan.json">评测计划</a> · '
                '<a href="cases.csv">逐例 CSV</a></p>')
    for lane, group in card["tables"].items():
        total = group["coverage"]
        page.append(f'<section><h2>{NAMES[lane]}　<strong>{_rate(total, mode)}</strong></h2>'
                    f'<p>计划 {total["planned"]} 条，{total["passed"]} 条通过，{total["failed"]} 条未通过，'
                    f'{total["invalid"]} 条证据无效，{total["missing"]} 条缺失。</p>')
        for field, label in (("by_robot_policy", "按机型与指令来源"), ("by_robot_seed", "各机型分种子")):
            rows = group[field]
            page.append(f"<h3>{label}</h3>" if field == "by_robot_policy" else f"<details><summary>{label}</summary>")
            page.append(grid("机型 指令来源 种子 计划 通过 未通过 无效 缺失 通过率",
                             [(r["robot"], POLICIES[r["policy"]], r.get("seed", "全部"), r["planned"], r["passed"],
                               r["failed"], r["invalid"], r["missing"], _rate(r, mode)) for r in rows]))
            if field != "by_robot_policy":
                page.append("</details>")
        page.append(f'<a href="{lane}-by_robot_task.csv">各机型逐任务 CSV</a></section>')
    page.append('<label>查找回合<input id="search" type="search" placeholder="任务、机型、失败原因"></label>')
    rows = []
    for r in card["cases"]:
        value = r.get("value")
        measurement = "—" if value is None else f'{value:.6g} / {r["limit"]} {r["unit"]}'
        reason = r.get("error") or " · ".join(r["failures"]) or "—"
        rows.append((r["key"], r["name"], r["robot"], NAMES[r["lane"]], POLICIES[r["policy"]], r["seed"],
                     STATES[r["status"]], measurement, reason))
    page.append('<div id="records">' + grid("任务 工位 机型 配置 指令来源 种子 判定 主指标实测／上限 原因", rows) + "</div>")
    page.append(f'<p><small>{sci.VERSION} · 计划 SHA-256 <code>{e(card["plan_sha256"])}</code></small></p>')
    page.append('''<script>document.getElementById('search').oninput=function(){
const q=this.value.trim().toLowerCase();
for(const r of document.querySelectorAll('#records tbody tr'))r.hidden=!r.textContent.toLowerCase().includes(q)
}</script></html>''')
    return "\n".join(page)


def _report(a):
    plan = sci.verify_plan(_plan(a.plan))
    out = a.output
    require(not out.resolve().is_relative_to(a.runs.resolve()), "output must be outside the runs")
    out.mkdir(parents=True, exist_ok=False)
    card = sci.evaluate(plan, a.runs, audit=None if a.inspect_only else out / "audit", jobs=a.jobs)
    save(out / "plan.json", plan)
    save(out / "report.json", card)
    table(out / "cases.csv", [_compact(r) for r in card["cases"]])
    for lane, group in card["tables"].items():
        for field in GROUPS:
            table(out / f"{lane}-{field}.csv", group[field])
    atomic(out / "report.html", render(card))
    if a.require_complete:
        require(card["complete"], f"incomplete evidence. See {out / 'report.json'}")
    return dict(format=card["format"], mode=card["mode"], complete=card["complete"],
                tables={k: v["coverage"] for k, v in card["tables"].items()},
                report=str(out / "report.html"))


def register(cmds):
    menu = cmds.add_parser("scientific", help="independent Scientific 1.0 plan and native verification")
    sub = menu.add_subparsers(required=True)
    p = sub.add_parser("plan", help="freeze Scientific tasks, robots and seeds")
    p.add_argument("output", type=Path)
    p.add_argument("--task", action="append", help="S01 or scientific/<slug> (repeatable)")
    p.add_argument("--robot", "--arm", action="append", help="robot ID (repeatable)")
    p.add_argument("--seed", type=int, action="append", help="seed or first seed (default 0)")
    p.add_argument("--episodes", type=int, default=1, help="consecutive seeds per task and robot")
    p.add_argument("--defaults", action="store_true", help="one registered default robot per task")
    p.add_argument("--paired", action="store_true", help="include a SEPARATE two-robot table")
    p.add_argument("--spatial", action=argparse.BooleanOptionalAction, default=None,
                   help="override native layout mode (default spatial for nonzero seeds)")
    p.set_defaults(fn=_make)
    v = sub.add_parser("verify", help="rebuild the plan from the current code and assets")
    v.add_argument("plan", type=Path)
    v.set_defaults(fn=lambda a: _describe(sci.verify_plan(_plan(a.plan))))
    i = sub.add_parser("inspect", help="native inspection only, no certified score")
    i.add_argument("episode", type=Path)
    i.set_defaults(fn=lambda a: sci.review(a.episode))
    c = sub.add_parser("certify", help="replay a single source episode at 2 kHz")
    c.add_argument("episode", type=Path)
    c.add_argument("--out", required=True, type=Path)
    c.set_defaults(fn=_certify)
    r = sub.add_parser("report", help="verify source episodes and summarize by robot, task and seed")
    r.add_argument("plan", type=Path)
    r.add_argument("runs", type=Path, help="root of the submitted native episodes")
    r.add_argument("output", type=Path)
    r.add_argument("--inspect-only", action="store_true", help="preview only, no replay or score")
    r.add_argument("--jobs", type=int, default=1)
    r.add_argument("--require-complete", action="store_true")
    r.set_defaults(fn=_report)
