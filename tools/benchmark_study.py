"""Generate controlled MILLI plans. All jobs run through the standard evaluation CLI."""
import argparse
from collections import Counter
import json
from pathlib import Path

from engine.industrial_difficulty import FITS, LEVELS
from engine.milli_robots import available
from engine.milli_robots.protocol import OBSERVATIONS
from milli_eval.cli import identify
from milli_eval.protocol_v2 import catalog


def plan(suite, seeds, robots=None, tasks=None, *, agent="hold", frames=2, observation="proprio"):
    if not seeds or len(set(seeds)) != len(seeds) or any(type(i) is not int or not 0 <= i < 2**32 for i in seeds):
        raise ValueError("expected distinct uint32 seeds")
    if not agent or frames < 0 or (agent in ("hold", "route") and (not frames or observation == "rgb")):
        raise ValueError("hold and route require a positive diagnostic budget and proprioception")
    if suite not in ("fit", "language", "coverage", "transfer"):
        raise ValueError("unknown study")
    if tasks is not None and (not tasks or len(set(tasks)) != len(tasks)):
        raise ValueError("expected a nonempty list of distinct tasks")
    robots = list(robots or (available() if suite == "transfer" else ["ac"]))
    if len(set(robots)) != len(robots) or set(robots) - set(available()):
        raise ValueError("unknown or repeated robot")
    if suite == "transfer" and len(robots) < 2:
        raise ValueError("transfer requires at least two robots")
    cases = []
    selected = set()
    for name, contract in catalog().items():
        native = contract["native_id"]
        if tasks and name not in tasks:
            continue
        if suite == "fit" and native not in FITS:
            continue
        supported = [r for r in robots if r in contract["robots"]]
        if suite == "transfer" and supported != robots:
            continue
        for robot in supported:
            selected.add(name)
            for seed in seeds:
                row = dict(arm=robot, seed=seed)
                if isinstance(native, int):
                    row.update(track="random", number=native)
                else:
                    row.update(track="life", task=native)
                if identify(row["track"], row)[0] != name:
                    raise ValueError(f"task routing mismatch for {name}")
                if suite == "fit":
                    cases.extend(dict(row, difficulty=level) for level in LEVELS)
                elif suite == "language":
                    cases.extend(dict(row, language=lang, variant=lang) for lang in ("zh", "en"))
                else:
                    cases.append(row)
    omitted = set(tasks or ()) - selected
    unused = set(robots) - {row["arm"] for row in cases}
    if not cases or omitted or unused:
        raise ValueError(f"unavailable selection: tasks {sorted(omitted)}, robots {sorted(unused)}")
    defaults = dict(agent=agent, observation=observation)
    if frames:
        defaults["frames"] = frames
    return dict(name="milli-study-" + suite, defaults=defaults, cases=cases)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("suite", choices=("fit", "language", "coverage", "transfer"))
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--seeds", type=int, nargs="+", default=[0])
    p.add_argument("--robots", nargs="+", choices=available())
    p.add_argument("--tasks", nargs="+", choices=catalog())
    p.add_argument("--agent", default="hold")
    p.add_argument("--frames", type=int, default=2, help="0 for a full policy episode")
    p.add_argument("--observation", choices=OBSERVATIONS, default="proprio")
    a = p.parse_args()
    doc = plan(a.suite, a.seeds, a.robots, a.tasks, agent=a.agent,
               frames=a.frames, observation=a.observation)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with a.out.open("x", encoding="utf-8") as stream:
        json.dump(doc, stream, indent=2)
        stream.write("\n")
    print(a.out, len(doc["cases"]), "episodes", dict(Counter(c["arm"] for c in doc["cases"])))


if __name__ == "__main__":
    main()
