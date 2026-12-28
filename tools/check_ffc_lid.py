"""Check moving FFC actuator details against the fixture and the stage tool."""
import argparse
from collections import Counter
from contextlib import closing
from itertools import product
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim


def corners(center, size, pitch):
    local = np.array(list(product((-1., 1.), repeat=3))) * np.array(size)/2
    return Rotation.from_euler("y", pitch).apply(local) + center


def assembly():
    from flexlock.bench import Survey, design
    from flexlock.solids import solids
    from flexlock.lever_trim import trim

    parts = solids(Survey(design()))
    clips = {s["n"]: s for s in parts if s["part"] == "lever"}
    strips = list(trim(parts))
    # Check against the compiled collision prisms by interpolation along
    # their upper edges. Unlike the optics helper this uses no face normals.
    def top_end():
        prism = clips["top"]
        m = np.array(prism["coord"])
        pts = np.array(prism["v"]) @ m[:3, :3].T + m[:3, 3]
        x = max(pts[:, 0])
        return [x, max(pts[np.abs(pts[:, 0]-x) < 1.e-5, 2])]

    handle = clips["handle"]
    mat = np.array(handle["coord"])
    v = np.array(handle["v"]) @ mat[:3, :3].T + mat[:3, 3]
    roof = [*sorted(v[(v[:, 1] > 0) & (v[:, 2] > 0), :][:, [0, 2]].tolist()),
            top_end()]

    def heights(vertices):
        x, z = np.array(roof).T
        return vertices[:, 2] - np.interp(vertices[:, 0], x, z)

    before = heights(corners((-1.35, 0., .494), (.914, .146, .043), .17))
    attached = []
    minimum_web_overlap = np.inf
    for name, center, size, _, pitch in strips:
        points = corners(center, size, pitch)
        if name in ("Thumb surface", "Mould rib"):
            h = heights(points)
            if not min(h) < 0 < max(h) or max(abs(h)) > .020:
                raise ValueError(f"Strip unsupported or too high: {name} {h}")
            attached.append([min(h), max(h)])
            continue
        index = "0" if center[1] < 0 else "1"
        low, high = points.min(axis=0), points.max(axis=0)
        cheek = clips["rib"+index]
        p, half = np.asarray(cheek["coord"])[:3, 3], np.asarray(cheek["half"])
        overlap = min(np.minimum(high, p+half) - np.maximum(low, p-half))
        if name == "Journal web":
            pin = clips["journal"+index]
            r, length = pin["half"][:2]
            # Across the entire web thickness, the web ends inside the pin.
            py = pin["coord"][1][3]
            if np.max(abs(points[:, 1] - py)) >= length:
                raise ValueError("Web extends into pin cap")
            overlap = min(overlap, np.sqrt(r*r - max(abs(points[:, 2]))**2) + high[0])
        else:
            overlap = min(overlap, 3.3-min(abs(points[:, 1])))
        if not overlap > .04:
            raise ValueError(f"Detached support {name}")
        minimum_web_overlap = min(minimum_web_overlap, overlap)

    return strips, dict(parts=dict(Counter(s[0] for s in strips)),
                        old_highest_rib_corner_mm=float(max(before)),
                        new_vertical_offsets_mm=[float(np.min(attached)), float(np.max(attached))],
                        min_web_overlap_mm=float(minimum_web_overlap))


def sweep(strips, step_us):
    from flexlock.stage import Spec, sequence, stage

    spec = Spec(step=step_us)
    m = stage(spec)
    d = mj.MjData(m)
    tool = m.geom("edge")
    radius, half_length = 1000 * tool.size[:2]
    local = []
    angles = []
    for phase, target, dwell in sequence(spec):
        d.ctrl[:] = target
        mj.mj_step(m, d, nstep=dwell)
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise ValueError(f"Dynamics warning at {phase}")
        # The moving blade is a capsule parallel to the hinge. Reduce the
        # distance to an oriented box to three independent interval gaps.
        lever = d.body("lever")
        rot = lever.xmat.reshape(3, 3)
        blade = d.geom(tool.id)
        if abs(rot[:, 1] @ blade.xmat.reshape(3, 3)[:, 2]) < .999999:
            raise ValueError("Unexpected blade axis")
        local.append((blade.xpos - lever.xpos) @ rot * 1000)
        angles.append(np.degrees(np.arctan2(rot[0, 2], rot[0, 0])))
    distances = {}
    full_span = np.inf
    for name, center, size, bevel, pitch in strips:
        points = Rotation.from_euler("y", -pitch).apply(np.array(local) - center)
        gap = np.abs(points) - np.array(size) / 2
        gap[:, 1] -= half_length
        lower_bound = np.linalg.norm(gap.clip(min=0), axis=1) - radius
        distances[name] = min(distances.get(name, np.inf), float(min(lower_bound)))
        if name == "Thumb surface":
            # The discarded full-width moulding intersects the blade's Y
            # interval. Even a narrower core with the edge bevel excluded
            # retains the flat top, giving an upper bound on that clearance.
            core = gap[:, [0, 2]].copy()
            core[:, 0] += bevel
            full_span = min(full_span, float(min(np.linalg.norm(core.clip(min=0), axis=1) - radius)))
    if min(distances.values()) <= 0 or max(angles) < 90 or abs(angles[-1]) > 1:
        raise ValueError("Check blade interference or stage travel")
    return dict(step_us=step_us, sample_us=300, samples=len(local),
                max_open_deg=float(max(angles)), end_deg=float(angles[-1]),
                rejected_full_width_gap_upper_bound_mm=full_span,
                tool_gap_lower_bound_mm=distances)


def handoff(destination):
    """Use the registered left wrist after the arm prefix, outside scoring."""
    from PIL import Image
    from precisionbench import FFC, ProtocolSpec, make
    from tools.realism_physics import visual
    from tools.visual_survey import state_digest

    destination.mkdir(parents=True, exist_ok=False)
    spec = ProtocolSpec(start="handoff", cameras=("left_wrist",), width=1200,
                        samples=8, render_threads=3, hz=20, horizon=1)
    records = []
    for profile in ("reference-r1", "reference"):
        with visual(profile), closing(make(FFC, spec, variant="nominal")) as env:
            obs, _ = env.reset(seed=6)
            records.append((state_digest(obs), env.presteps))
            Image.fromarray(obs["images"]["left_wrist"]).save(destination / (profile + ".png"))
    if records[0] != records[1]:
        raise ValueError("Different handoff pose")
    return dict(state_sha256=records[0][0], presteps=records[0][1], seed=6, samples=8)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--handoff", type=Path, help="Optional directory for paired Cycles wrist frames")
    args = p.parse_args()
    destination = args.handoff.resolve() if args.handoff else None
    with milli_sim.session():
        strips, result = assembly()
        result["motion"] = [sweep(strips, step) for step in (20, 10, 5)]
        if destination:
            result["handoff"] = handoff(destination)
    with args.output.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    main()
