"""Inspect design status separately from the playable 63-task scorecard."""

import argparse
import json
from milli_eval import domains


def main():
    p = argparse.ArgumentParser(description=__doc__)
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
            dict(task=r["task"], robot=k, state="pending", spec_sha256=r["spec_sha256"])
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
                task=r["task"],
            )
            for r in domains.scientific().values()
        ]
    print(json.dumps(data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
