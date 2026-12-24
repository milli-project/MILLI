"""Run and inspect Scientific workcells separately from the 63-task Protocol v2 scorecard."""

import sys
import argparse
import json
from milli_eval import domains


def main():
    if len(sys.argv) > 1 and sys.argv[1] in ("cells", "run", "inspect", "certify", "diagnose"):
        from .workcells.cli import main as workcells

        return workcells()
    p = argparse.ArgumentParser(
        description=__doc__,
        epilog="Engineering: cells | run S01 --out DIR | inspect DIR | certify DIR --out AUDIT",
    )
    p.add_argument("operation", choices=["list", "show", "check", "plan"])
    p.add_argument("key", nargs="?", help="S01 through S30, or scientific/<slug>")
    args = p.parse_args()
    if args.operation == "check":
        data = domains.listing()
    elif args.operation == "show":
        if not args.key:
            p.error("expected a task ID")
        data = domains.design(args.key)
    elif args.operation == "plan":
        data = [
            dict(task=r["task"], robot=k, state="engineering" if k in r["robots"] else "pending", spec_sha256=r["spec_sha256"])
            for r in domains.scientific().values()
            for k in r["candidates"]
        ]
    else:
        data = [
            dict(
                id=f"S{r['spec']['id']:02}",
                name=r["zh"],
                drawing=r["spec"]["drawing"],
                tier=r["spec"]["tier"],
                status=r["status"],
                robots=r["robots"],
                task=r["task"],
            )
            for r in domains.scientific().values()
        ]
    print(json.dumps(data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
