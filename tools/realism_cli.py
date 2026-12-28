"""Reproduce a MILLI camera and contact comparison, or inspect individual stages."""
import argparse
from importlib import import_module
from pathlib import Path
import sys
from tempfile import TemporaryDirectory


STAGES = {
    "catalog": ("realism", "Build an offline catalogue of real-world evidence"),
    "capture": ("realism_batch", "Render or resume selected profiles and probes"),
    "visibility": ("check_workpiece_views", "Check calibrated first-hit visibility"),
    "fingerprint": ("physics_fingerprint", "Record or compare physics, solver and sensor settings"),
    "sweep": ("check_robot_sweep", "Exercise registered task and robot pairs"),
    "shutter": ("study_shutter", "Replay a measured 3D exposure from S28 or S29"),
    "exposure": ("scientific_exposure", "Measure optical motion at saved Scientific RGB requests"),
    "campaign": ("check_scientific_campaign", "Audit paired Scientific episodes"),
    "paired": ("run_scientific_pair", "Run and audit native and Cycles Scientific controllers together"),
    "review": ("realism_review", "Publish a review of existing captures"),
    "check": ("realism_archive", "Verify a review ZIP without launching the simulator"),
    "m3": ("check_m3_process", "Reintegrate and instrument the M3 fixture"),
    "bores": ("study_m3_aperture", "Compare five M3 guide apertures at one wrist pose"),
    "entry": ("study_guide_entry", "Audit M3 entry contacts, free fall and energy across step sizes"),
    "loads": ("m3_loads", "Create an offline M3 motion and load dashboard"),
}


def run(args):
    from tools.check_workpiece_views import sample
    from tools.realism import catalog
    from tools.realism_archive import verify
    from tools.realism_batch import run as collect
    from tools.realism_review import PASSES, build
    import json

    parser = argparse.ArgumentParser(prog="milli realism run",
        description="Capture three render profiles, check mechanical reset and visibility, then verify the ZIP.")
    parser.add_argument("out", type=Path, help="New directory, or a matching partial run to resume")
    parser.add_argument("--cells", nargs="+", help="Workcell IDs, such as 04 keycap S26. Default: all 75")
    parser.add_argument("--quality", choices=("preview", "full"), default="preview")
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--seed", type=int, default=4, help="Everyday seed only")
    opts = parser.parse_args(args)
    if not 1 <= opts.threads <= 64 or not 0 <= opts.seed < 2**32:
        parser.error("Expected 1 to 64 threads and a uint32 seed")
    rows = catalog()
    if opts.cells:
        unknown = set(opts.cells) - {row["id"] for row in rows}
        if unknown or len(opts.cells) != len(set(opts.cells)):
            parser.error(f"Use distinct registered IDs. Unknown: {sorted(unknown)}")
        rows = [row for row in rows if row["id"] in opts.cells]
    opts.out = opts.out.resolve()
    opts.out.mkdir(parents=True, exist_ok=True)
    full = opts.quality == "full"
    opts.width, opts.samples, opts.lab_samples = (800, 12, 16) if full else (384, 4, 3)
    opts.profiles, opts.offset, opts.skip_physics = PASSES, .0003, False
    opts.archive, opts.controllers, opts.require_physical_reset = True, False, True
    with TemporaryDirectory(dir=opts.out) as tmp:
        opts.visibility = Path(tmp)/"visibility.jsonl"
        with opts.visibility.open("x", encoding="utf-8") as file:
            for row in rows:
                collect(row, opts)
                sight = sample(row, 640 if full else 320, opts.seed)
                print(json.dumps(sight, allow_nan=False), file=file)
        build(opts.out, opts)
    print(verify(opts.out/"review.zip"))
    print(opts.out/"review.html")


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if not args or args[0] in ("--help", "-h"):
        print(__doc__)
        print("Usage: milli realism run DIR [--cells 04 keycap S26] [--quality full]")
        print("       milli realism COMMAND --help\n")
        print("  run          Resume a matched survey and verify the portable review")
        for name, (_, help_text) in STAGES.items():
            print(f"  {name:12} {help_text}")
        return 0
    operation = args.pop(0)
    if operation == "run":
        return run(args)
    if operation not in STAGES:
        raise SystemExit(f"Unknown operation {operation}. Run milli realism --help")
    module, _ = STAGES[operation]
    if operation == "catalog":
        args.append("--catalog-only")
    original = sys.argv
    try:
        sys.argv = [f"milli realism {operation}", *args]
        return import_module("tools."+module).main()
    finally:
        sys.argv = original


if __name__ == "__main__":
    raise SystemExit(main())
