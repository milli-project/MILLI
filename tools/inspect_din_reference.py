"""DIN inspection from the original head mount. No action, pose override or lens adjustment."""
import argparse
from contextlib import closing
from hashlib import sha256
import json
import math
import os
from pathlib import Path

import numpy as np
from PIL import Image

import milli_sim
from tools.visual_survey import state_digest

CASE = "base/12-ac-n00"
WIDTH = 1536
SAMPLING = 4
THREADS = 2
# 4x the 384-wide survey resolution. Crop is fixed in camera pixel space.
BOX = (352, 552, 1200, 1152)


def clearances():
    """Read the actual cross-sections consumed by the Cycles mesh builder."""
    from engine.railmount.appearance import terminal_sections

    def bottom(section):
        return section[0] - .5*section[2]

    well, clamp = terminal_sections(False)
    initial = well[3]-clamp[1]
    well, clamp, face = terminal_sections(True)
    minimum = well[3]*math.cos(math.pi/well[4])-max(clamp[1], face[1])
    floor = 31.-.7-2.56
    axial_errors = [bottom(well)-floor, bottom(clamp)-floor,
                    bottom(face)-bottom(clamp)-clamp[2]]
    if not initial < 0 < minimum or max(map(abs, axial_errors)) > 1.e-10:
        raise ValueError("Floating or intersecting terminal assembly")
    print(f"Former radial clearance {initial:.3f} mm. "
          f"New minimum polygonal clearance {minimum:.6f} mm.")


def observe(directory, profile):
    os.environ["MILLI_VISUAL_PROFILE"] = profile
    with milli_sim.environment(CASE, observation="proprio", command="joint", horizon=1,
                               hz=20) as (case, env):
        obs, _ = env.reset(seed=case.seed)
        # This is the same camera constructor as Coordinated._capture(). Skip
        # the two wrists. Neither their poses nor the robot state is modified.
        x = env.a
        before = x.d.qpos.copy()
        with closing(env.view(x, WIDTH, SAMPLING, THREADS)) as camera:
            rgb = camera.get("head")
        if not np.array_equal(before, x.d.qpos) or rgb.shape != (1152, 1536, 3):
            raise RuntimeError("Unexpected state or image size")
        destination = directory / profile
        destination.mkdir(parents=True, exist_ok=False)
        frame = Image.fromarray(rgb)
        frame.save(destination / "head.png")
        frame.crop(BOX).save(destination / "detail.png")
        files = {p.name: sha256(p.read_bytes()).hexdigest() for p in sorted(destination.glob("*.png"))}
        meta = dict(key=CASE, seed=case.seed, profile=profile, state_sha256=state_digest(obs),
                    width=WIDTH, samples=SAMPLING, threads=THREADS, box=BOX, files=files)
        (destination / "metadata.json").write_text(json.dumps(meta, indent=2)+"\n")
        print(profile, meta["state_sha256"], flush=True)
        return meta, rgb


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    clearances()
    previous = os.environ.get("MILLI_VISUAL_PROFILE")
    try:
        dest = args.out.resolve()
        a, first = observe(dest, "reference-r1")
        b, second = observe(dest, "reference")
        if a["state_sha256"] != b["state_sha256"]:
            raise RuntimeError("Different reset states")
        x, y, right, bottom = BOX
        delta = np.abs(first.astype(np.int16)-second)
        mask = delta.max(axis=2) > 4
        print("Changed pixels, frame and crop", int(mask.sum()), int(mask[y:bottom,x:right].sum()))
    finally:
        if previous is None:
            os.environ.pop("MILLI_VISUAL_PROFILE", None)
        else:
            os.environ["MILLI_VISUAL_PROFILE"] = previous


if __name__ == "__main__":
    main()
