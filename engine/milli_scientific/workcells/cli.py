"""Engineering workcells available independently of the competitive scorecard."""

import argparse
import importlib
import json
from pathlib import Path
from milli_eval import domains

ROBOTS = {"S01": "panda", "S05": "panda", "S11": "dual_piper", "S26": "piper"}


from .expanded import hardware, registered

ROBOTS.update({k: hardware(k) for k in registered()})


def cells():
    for key, arm in ROBOTS.items():
        record = domains.design(key)
        if arm not in record["candidates"]:
            raise ValueError("incompatible platform")
        yield dict(
            id=key,
            task=record["task"],
            name=record["zh"],
            robot=arm,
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
    from .verification import verify_pack
    from .skin import reopen
    from engine.milli_robots.signals import plain

    path = Path(path)
    ep = verify_pack(path)
    key = ep["key"]
    b, _ = reopen(path)
    same(ep["identity"], plain(b.identity), "physical model changed")
    ensure(ROBOTS[key] == b.scene.robot, "arm")
    module = importlib.import_module("." + WORK[key][0], __package__)
    trace = load(path / "measure.npz")
    grade = plain(module.score(trace, b.scene))
    same(grade, ep["evaluation"], "stored score differs")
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
        positions=ep["state_hash"],
        action=ep["action_hash"],
        steps=ep["geometry"]["steps"],
        observations=exposures,
        evaluation=grade,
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
    report.update(mesh_hz=2000, exact_fields=len(fresh["checks"]), coherent=True)
    dump(out / "certification.json", report)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__, prog="milli scientific")
    sub = p.add_subparsers(dest="op", required=True)
    sub.add_parser("cells", help="list runnable engineering workcells")
    run = sub.add_parser("run", help="closed-loop reference, new folder per run")
    run.add_argument("key", help="S01 to S30, or scientific/<slug>")
    run.add_argument("--out", required=True, type=Path)
    run.add_argument("--seed", type=int, default=0)
    run.add_argument("--variant", type=json.loads)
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
        if args.inline:
            from .session import Session
            from .policy import control
            from .benchtest import dump

            with Session(
                key, args.out, seed=args.seed, variant=args.variant, cycles=args.cycles
            ) as session:
                controller = control(session)
                verdict = session.finish()
            dump(args.out / "controller.json", dict(controller=controller, state=verdict["state"]))
            if not verdict["success"]:
                raise SystemExit("failed")
        else:
            from .live import workcell

            workcell(key, args.out, seed=args.seed, variant=args.variant, samples=args.cycles)
        result = existing(args.out)
    print(json.dumps(result, ensure_ascii=False, indent=2))
