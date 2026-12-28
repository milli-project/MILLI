"""Offline Cycles survey of registered Scientific head poses, including the S05 profiler rig."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import time
import traceback

from engine.milli_scientific.workcells.frames import geometry
from engine.milli_scientific.workcells.live_optics import rows
from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.sensor import check_exposure, studio_appearance
from tools.realism_state import reset_identity

ROOT = Path(__file__).resolve().parents[1]
LAB = ROOT / "engine/milli_scientific/workcells"


def capture(root, cell, profile, samples, threads):
    start = time.monotonic()
    dest = root / cell / profile
    dest.mkdir(exist_ok=False, parents=True)
    packet = dest / "packet"
    packet.mkdir()
    _, trial = build(cell, 0, None)
    identity = reset_identity(trial.m, trial.d)
    ids = list(geometry(trial, packet))
    lens = next(l for l in trial.rig.poses(trial.d) if l["name"] == "head")
    trial.studio_appearance = studio_appearance(cell, profile)
    signature = rows(trial, ids, packet, lens)
    info = json.loads((packet / "frames.json").read_bytes())
    python = os.getenv("MILLI_STUDIO_PYTHON", str(ROOT / "engine/optics/cpu/bin/python"))
    env = dict(os.environ, PYTHONPATH=str(LAB), THREADS=str(threads),
               OMP_NUM_THREADS=str(threads), OPENIMAGEIO_THREADS=str(threads))
    if "MILLI_STUDIO_LIB" in env:
        env["LD_LIBRARY_PATH"] = env["MILLI_STUDIO_LIB"] + ":" + env.get("LD_LIBRARY_PATH", "")
    with (dest / "cycles.log").open("wb") as log:
        subprocess.run([python, "-m", "studio.observer", str(packet), str(dest), str(samples),
                        "--events", "head=0"], env=env, stdout=log, stderr=subprocess.STDOUT, check=True)
    image = dest / "head.png"
    (dest / "head=0.png").rename(image)
    report = json.loads((dest / "head=0.json").read_bytes())
    check_exposure(report, image, 0, lens, samples, trial.studio_appearance)
    if reset_identity(trial.m, trial.d) != identity:
        raise RuntimeError(f"Scene changed during initial exposure of {cell}")
    record = dict(key=cell, seed=0, robot=info["robot"], profile=profile, width=640, height=480,
                  samples=samples, threads=threads, state_sha256=signature["poses_sha256"],
                  physical_reset_sha256=identity, cameras={"head": report["sha256"]}, lens=report["lens"],
                  visual_revision=report.get("visual_profile", "studio"),
                  max_projection_error_px=report["max_projection_error_px"])
    (dest / "metadata.json").write_text(json.dumps(record, indent=2)+"\n")
    print(cell, profile, round(time.monotonic()-start, 2), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--profiles", nargs="+", choices=["realistic", "reference-r1", "reference"], default=["realistic"])
    cells = [f"S{i:02}" for i in range(1, 31)]
    p.add_argument("--cells", nargs="+", choices=cells, default=cells)
    p.add_argument("--samples", type=int, default=3)
    p.add_argument("--threads", type=int, default=4)
    args = p.parse_args()
    if min(args.samples, args.threads) < 1:
        p.error("Samples and threads must be positive")
    failed = []
    for profile in args.profiles:
        for cell in args.cells:
            try:
                capture(args.out.resolve(), cell, profile, args.samples, args.threads)
            except Exception:
                traceback.print_exc()
                failed.append((cell, profile))
    if failed:
        raise SystemExit(str(failed))


if __name__ == "__main__":
    main()
