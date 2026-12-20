"""Paired action replay to check that adjacent difficulty levels separate."""
import hashlib
import json

from . import LEVELS, VERSION, environment
from .reference import plan

# Two probes per mechanism. First aims to pass easy only, second easy and nominal.
PROBES = dict(select=[dict(stroke_mm=2.4), dict(stroke_mm=2.9)],
              hold=[dict(dwell_s=.4), dict(dwell_s=.7)],
              slide=[dict(undershoot_mm=3.), dict(undershoot_mm=1.5)],
              interlock=[dict(lag_s=.2, dwell_s=.55), dict(lag_s=.1, dwell_s=.55)])


def paired(task, seed, settings):
    # Generate one command tape. The other levels receive exactly the same input
    # until termination; the reference cannot adapt to changed physics or rules.
    with environment(task) as env:
        env.reset(seed=seed)
        actions = plan(env, **settings)
    results = {}
    for level in LEVELS:
        with environment(task, difficulty=level) as env:
            env.reset(seed=seed)
            for action in actions:
                _, _, done, timeout, _ = env.step(action)
                if done or timeout:
                    break
            report = env.report()
            results[level] = dict(report=report, model_sha=env.manifest["model_sha"],
                                  executed=env.idx)
    return dict(task=task, seed=seed, settings=settings, results=results,
                planned=len(actions), action_sha256=hashlib.sha256(actions.tobytes()).hexdigest())


def compare(seeds, out):
    scores = {level: 0 for level in LEVELS}
    count = matched = 0
    with (out/"pairs.jsonl").open("w", encoding="utf-8") as file:
        for seed in dict.fromkeys(seeds):
            for task, probes in PROBES.items():
                for index, settings in enumerate(probes):
                    row = paired(task, seed, settings)
                    reports = [result["report"] for result in row["results"].values()]
                    valid = all(r["geometry"]["valid"] and not r["fault"] for r in reports)
                    outcomes = [r["success"] for r in reports]
                    row["matched"] = valid and outcomes == [True, index == 1, False]
                    for level, success in zip(LEVELS, outcomes):
                        scores[level] += int(success)
                    count += 1
                    matched += int(row["matched"])
                    print(json.dumps(row, allow_nan=False), file=file, flush=True)
                    print(seed, task, settings, outcomes, flush=True)
    summary = dict(version=VERSION, pairs=count, matched=matched, successes=scores)
    (out/"summary.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf-8")
    return int(matched != count)
