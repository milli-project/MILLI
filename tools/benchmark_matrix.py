"""Exercise the registered task–robot matrix without running a learned controller."""
import argparse
from collections import Counter, defaultdict
from datetime import datetime, timezone
import gc
from html import escape
import json
from pathlib import Path
import platform
import time
import traceback

import mujoco
from engine.milli_robots import available
from engine.milli_robots.protocol import COMMANDS
from milli_eval.protocol_v2 import catalog, digest, VERSION
from runner import milli
from tools.check_robot_interface import probe


def jobs(tasks, robots, seeds, commands):
    for name, task in catalog().items():
        if tasks and name not in tasks:
            continue
        for robot in task["robots"]:
            if not robots or robot in robots:
                for seed in seeds:
                    for command in commands:
                        yield name, robot, seed, command


def report(rows, meta, out):
    by_pair = defaultdict(list)
    for r in rows:
        by_pair[r["task"], r["robot"]].append(r)
    failures = [r for r in rows if r["error"]]
    counts = Counter(r["domain"] for r in rows)
    totals = dict(probes=len(rows), pairs=len(by_pair), failed=len(failures), domains=dict(counts))
    (out / "summary.json").write_text(json.dumps(dict(meta, **totals), indent=2) + "\n")
    robots = available()
    html = ['''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>MILLI · 接口覆盖</title>
<style>
body{font:14px system-ui;color:#172c3c;background:#f7f9fc;max-width:1440px;margin:32px auto;padding:0 20px}
h1{font-size:29px;margin:10px 0}small,p{color:#4d6275;line-height:1.7}
input,select{border:1px solid #c8d3df;border-radius:6px;padding:9px;background:white;font:inherit}
section{overflow:auto;max-height:70vh;background:white;border:1px solid #dae2ea;border-radius:8px;margin:14px 0}
table{width:100%;border-spacing:3px;font-size:12px;white-space:nowrap}
th,td{padding:7px;text-align:center;border-radius:3px}th{position:sticky;left:0;background:#f1f5fa;text-align:left}
thead th{top:0;z-index:1;background:#16354b;color:white;text-align:center}thead th:first-child{z-index:2}
td{color:#8191a1;background:#f3f5f8}.ok{background:#cceee5;color:#075944}.bad{background:#ffe0d8;color:#891909}
pre{white-space:pre-wrap;overflow-wrap:anywhere}a{color:#086b75}b{font-size:18px}
</style><small>MILLI　/　接口与物理检查</small><h1>任务与机器人覆盖</h1>''']
    html.append(f'<b>{len(by_pair)} 个组合　·　{len(rows)} 次检查　·　{len(failures)} 次异常</b>')
    html.append(f'<p>种子 {escape(str(meta["seeds"]))}　动作 {escape(", ".join(meta["commands"]))}　'
                f'MuJoCo {escape(meta["mujoco"])}　{escape(meta["utc"])}<br>'
                '✓ 所选检查通过　× 有异常　○ 未测　— 未注册。检查重置、观测、运动学和短步控制，不衡量策略成功率。'
                '悬停查看每个组合的检查次数和总耗时。</p>')
    html.append('''<input id="query" type="search" placeholder="搜索任务编号或名称">
<select id="domain"><option value="">全部场景</option><option>industrial</option><option>everyday</option></select>
<label><input id="fail" type="checkbox"> 只看异常</label>
<section><table><thead><tr><th>任务</th>''')
    html.extend(f'<th>{escape(r)}</th>' for r in robots)
    html.append('</tr></thead><tbody>')
    for name, task in catalog().items():
        title = f'{task["native_id"]} · {task["zh"]}'
        html.append(f'<tr data-domain="{task["domain"]}" data-task="{escape(name)}"><th>{escape(title)}</th>')
        for robot in robots:
            cell = by_pair.get((name, robot), [])
            bad = sum(bool(r["error"]) for r in cell)
            if not cell:
                html.append("<td>○</td>" if robot in task["robots"] else "<td>—</td>")
            else:
                cls, mark = ("bad", "×") if bad else ("ok", "✓")
                elapsed = sum(r["seconds"] for r in cell)
                html.append(f'<td class="{cls}" title="{name} / {robot} · {len(cell)} 次 · {elapsed:.2f} s">{mark}</td>')
        html.append("</tr>")
    html.append('</tbody></table></section><a href="probes.jsonl">逐次记录</a> · <a href="summary.json">环境与版本</a>')
    for r in failures:
        html.append(f'<details><summary>{escape(r["task"])} · {escape(r["robot"])} · {r["command"]} · {r["seed"]}</summary>'
                    f'<pre>{escape(r["error"])}</pre></details>')
    html.append('''<script>
const q=document.querySelector('#query'),d=document.querySelector('#domain'),f=document.querySelector('#fail');
function filterRows(){for(const r of document.querySelectorAll('tbody tr')){
r.hidden=(d.value&&r.dataset.domain!==d.value)||(f.checked&&!r.querySelector('.bad'))||
!(r.dataset.task+' '+r.cells[0].textContent).toLowerCase().includes(q.value.trim().toLowerCase());}}
for(const el of [q,d,f])el.addEventListener('input',filterRows);
</script></html>''')
    (out / "index.html").write_text("".join(html), encoding="utf-8")
    return totals


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--tasks", nargs="+", choices=catalog())
    parser.add_argument("--robots", nargs="+", choices=available())
    parser.add_argument("--seeds", type=int, nargs="+", default=[0])
    parser.add_argument("--commands", choices=COMMANDS, nargs="+", default=["joint"])
    args = parser.parse_args()
    if any(not 0 <= s < 2**32 for s in args.seeds):
        parser.error("seeds must be uint32")
    work = list(jobs(args.tasks, args.robots, args.seeds, args.commands))
    if not work or len(work) != len(set(work)):
        parser.error("empty or repeated probes")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    meta = dict(utc=datetime.now(timezone.utc).isoformat(timespec="seconds"), seeds=args.seeds,
                commands=args.commands, protocol=VERSION, rules=digest(), mujoco=mujoco.__version__,
                platform=platform.platform(), release=milli.sha(milli.HERE / "inventory.json"))
    rows, refs = [], {}
    with (out / "probes.jsonl").open("x", encoding="utf-8") as stream:
        for i, (task, robot, seed, command) in enumerate(work, 1):
            gc.collect()
            start = time.perf_counter()
            error = None
            try:
                probe(task, robot, command, seed, refs)
            except Exception:
                error = traceback.format_exc()
            row = dict(task=task, domain=catalog()[task]["domain"], robot=robot, seed=seed,
                       command=command, seconds=round(time.perf_counter()-start, 4), error=error)
            rows.append(row)
            print(json.dumps(row, ensure_ascii=False), file=stream, flush=True)
            if i % 25 == 0 or error:
                print(i, "/", len(work), task, robot, command, "ERROR" if error else "ok", flush=True)
    totals = report(rows, meta, out)
    print(totals)
    if totals["failed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
