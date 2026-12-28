"""Resume a matched Cycles survey and its physics probes, one workcell at a time."""
import argparse
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
import traceback

from tools.realism import catalog, read, verify
from tools.realism_physics import compare
from tools.realism_review import PASSES, validate_mechanics
from tools.realism_state import matched_reset
from tools.scientific_survey import capture
from tools.visual_survey import reset_view


def render(row, profile, root, args):
    """Publish only complete sets of calibrated images. Do not replace old files."""
    scientific = row["domain"] == "scientific"
    folder = root if scientific else root / row["domain"]
    cell = row["id"]
    target = folder / cell / profile
    if target.exists():
        return verify(row, folder, profile, args)
    target.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".capture-", dir=target.parent) as temp:
        stage = Path(temp)
        if scientific:
            capture(stage, cell, profile, args.lab_samples, args.threads)
        else:
            reset_view(cell, profile, args, stage)
        record = verify(row, stage, profile, args)
        matched_reset([record], required=True)
        (stage / cell / profile).rename(target)
    return record


def mechanics(row, root, args):
    """A probe is separate from a render and never uses imagery as policy input."""
    target = root / "physics" / (row["id"] + ".json")
    if not target.exists():
        target.parent.mkdir(parents=True, exist_ok=True)
        result = compare(row, args.offset, args.seed)
        result["command_offset_rad"] = args.offset
        with TemporaryDirectory(prefix=".probe-", dir=target.parent) as temp:
            stage = Path(temp) / target.name
            stage.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n", encoding="utf-8")
            target.hardlink_to(stage)
    return read(target)


def run(row, args):
    start = time.monotonic()
    cards = []
    for profile in args.profiles:
        frame = render(row, profile, args.out, args)
        if cards and any(frame.get(k) != cards[0].get(k) for k in ("state_sha256", "seed", "lens", "robot")):
            raise ValueError("Inconsistent camera, observation or layout")
        cards.append(frame)
    if not args.skip_physics:
        report = mechanics(row, args.out, args)
        validate_mechanics(row, report, cards[0]["seed"], args.offset)
        cards.append(report)
    matched_reset(cards, required=True)
    print("verified", row["id"], " ".join(args.profiles), round(time.monotonic()-start, 2), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--domain", choices=("industrial", "everyday", "scientific"))
    p.add_argument("--cells", nargs="+")
    p.add_argument("--profiles", nargs="+", choices=PASSES, default=PASSES)
    p.add_argument("--samples", type=int, default=4)
    p.add_argument("--lab-samples", type=int, default=3)
    p.add_argument("--width", type=int, default=384)
    p.add_argument("--threads", type=int, default=4)
    p.add_argument("--seed", type=int, default=4, help="Everyday layout seed")
    p.add_argument("--offset", type=float, default=.0003)
    p.add_argument("--skip-physics", action="store_true")
    args = p.parse_args()
    if (min(args.width, args.samples, args.lab_samples, args.threads) < 1 or args.width % 4
            or not 0 < args.offset < float("inf") or len(args.profiles) != len(set(args.profiles))):
        p.error("Expected positive budgets, a 4:3 frame, unique profiles and a positive finite offset")
    args.out = args.out.resolve()
    rows = [r for r in catalog() if args.domain in (None, r["domain"])]
    if args.cells:
        unknown = set(args.cells) - {r["id"] for r in rows}
        if unknown:
            p.error(f"Unknown station(s) in selection {sorted(unknown)}")
        rows = [r for r in rows if r["id"] in args.cells]
    failed = []
    for row in rows:
        try:
            run(row, args)
        except Exception:
            traceback.print_exc()
            failed.append(row["id"])
    if failed:
        print("Failed stations:", " ".join(failed), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
