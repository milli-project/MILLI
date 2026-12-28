"""Engineering workcells available independently of the competitive scorecard."""

import argparse
import importlib
import json
from pathlib import Path
from milli_eval import domains

from .registry import ROBOTS


def cells():
    rows = domains.scientific()
    by_id = {f"S{r['spec']['id']:02}": r for r in rows.values()}
    for key, arm in ROBOTS.items():
        record = by_id[key]
        if arm not in record["candidates"]:
            raise ValueError("incompatible platform")
        yield dict(
            id=key,
            task=record["task"],
            name=record["zh"],
            robot=arm,
            supported=record["robots"],
            primary=record["spec"]["primary"],
            mode="engineering",
            control_hz=50,
            physics_hz=2000,
        )


def look_up(name):
    for r in cells():
        if name in (r["id"], r["task"]):
            return r["id"]
    raise ValueError("available engineering cells: " + ", ".join(ROBOTS))


def existing(path):
    from .assurance import capture_checks, read, same, ensure
    from .benchtest import WORK
    from .grading import load
    from .measurement import measured
    from .verification import check_evaluation, verify_pack
    from .skin import reopen
    from engine.milli_robots.signals import plain

    path = Path(path)
    ep = verify_pack(path)
    key = ep["key"]
    b, _ = reopen(path)
    same(ep["identity"], plain(b.identity), "physical model changed")
    from .recording import verify_record
    options = ep.get("setup_options", {})
    ensure(options.get("robot", ROBOTS[key]) == b.scene.robot, "arm")
    module = importlib.import_module("." + WORK[key][0], __package__)
    trace = load(path / "measure.npz")
    grade = plain(module.score(trace, b.scene))
    check_evaluation(ep, grade)
    exposures = capture_checks(path, ep) if ep["captures"] else dict(frames=0)
    if (path / "live.json").exists():
        import hashlib
        from PIL import Image

        report = read(path / "live.json")
        same(report["state"], ep["state_hash"], "different session")
        same(report["action"], ep["action_hash"], "different commands")
        hashes = []
        for item in ep["captures"]:
            with Image.open(path / item["file"]) as im:
                hashes.append(hashlib.sha256(im.tobytes()).hexdigest())
        same(hashes, report["pixels_sha256"], "observation differs from transmitted pixels")
    return dict(
        key=key,
        model=b.identity["compiled"],
        robot=b.scene.robot,
        seed=ep["seed"],
        setup_options=options,
        recording=verify_record(path, b),
        positions=ep["state_hash"],
        action=ep["action_hash"],
        steps=ep["geometry"]["steps"],
        observations=exposures,
        # Keep the stored representation paired with its engineering ledger.
        # Also surface corrected S15 durations for legacy archives.
        evaluation=ep["evaluation"],
        **({"current_evaluation": grade} if grade != ep["evaluation"] else {}),
        measurement=measured(key, grade, trace),
    )


def certify(path, out):
    """Re-integrate independently, write to a separate directory only."""
    from .assurance import ensure
    from .benchtest import dump
    from .verification import exact_replay
    from .skin import verify

    out = Path(out)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError("use an empty audit folder")
    report = existing(path)
    out.mkdir(exist_ok=True, parents=True)
    fresh = exact_replay(path, out / "replay")
    audit = verify(path, 2000, False, 0.1, out / "surfaces-2000-0.1.json")
    for r in audit.values():
        ensure(
            r["valid"] and r["frames"] == report["steps"] + 1 and not r["open_crossings"],
            "surface violation",
        )
    report.update(recording=fresh["recording"], mesh_hz=2000, exact_fields=len(fresh["checks"]), coherent=True)
    dump(out / "certification.json", report)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__, prog="milli scientific")
    sub = p.add_subparsers(dest="op", required=True)
    sub.add_parser("cells", help="list runnable engineering workcells")
    run = sub.add_parser("run", help="native policy or transferred joint demonstration, new folder per run")
    run.add_argument("key", help="S01 to S30, or scientific/<slug>")
    run.add_argument("--out", required=True, type=Path)
    run.add_argument("--seed", type=int, default=0)
    run.add_argument("--variant", type=json.loads)
    run.add_argument("--robot", help="one of the supported platform IDs")
    run.add_argument("--paired", action="store_true", help="two independent single-arm units")
    layout_args = run.add_mutually_exclusive_group()
    layout_args.add_argument("--fine-layout", dest="spatial", action="store_const", const="fine",
                             help="fixture adjustment range (10%% of the free envelope)")
    layout_args.add_argument("--spatial", action=argparse.BooleanOptionalAction, default=None,
                     help="sample physical XY and yaw (default on for nonzero seeds)")
    diag = sub.add_parser("diagnose", help="measure head and wrist views and return motion")
    diag.add_argument("path", type=Path)
    diag.add_argument("--main", choices=("left","right"))
    diag.add_argument("--target")
    run.add_argument(
        "--cycles", type=int, default=0, help="samples per RGB observation. S05 uses its profilers"
    )
    run.add_argument(
        "--inline", action="store_true", help="use the public interface in this process"
    )
    for name, desc in [
        ("inspect", "read and regrade an episode"),
        ("certify", "integrate and verify every 0.5 ms pose"),
    ]:
        test = sub.add_parser(name, help=desc)
        test.add_argument("path", type=Path)
        if name == "certify":
            test.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    if args.op == "cells":
        result = list(cells())
    elif args.op == "diagnose":
        from .diagnostics import diagnose
        result = diagnose(args.path, main=args.main, target=args.target)
    elif args.op == "inspect":
        result = existing(args.path)
    elif args.op == "certify":
        result = certify(args.path, args.out)
    else:
        try:
            key = look_up(args.key)
        except ValueError as e:
            p.error(str(e))
        if args.variant is not None and not isinstance(args.variant, dict):
            p.error("variant must be an object")
        options = dict(robot=args.robot, paired=args.paired, spatial=args.spatial)
        if args.inline:
            from .session import Session
            from .policy import control
            from .benchtest import dump

            with Session(
                key, args.out, seed=args.seed, variant=args.variant, cycles=args.cycles, **options
            ) as session:
                controller = control(session)
                verdict = session.finish()
            dump(args.out / "controller.json", dict(controller=controller, state=verdict["state"]))
            if not verdict["success"]:
                raise SystemExit("failed")
        else:
            from .live import workcell

            workcell(key, args.out, seed=args.seed, variant=args.variant, samples=args.cycles, **options)
        result = existing(args.out)
    print(json.dumps(result, ensure_ascii=False, indent=2))
