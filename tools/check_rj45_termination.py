"""Geometric clearance certificate for the moving 8P8C plug. Units are mm."""
import argparse
from contextlib import closing
from itertools import combinations
import json
from pathlib import Path

import numpy as np
from scipy.spatial.distance import cdist

from engine.ethernet.spec import DEFAULT
from engine.ethernet.termination import CORE, EXIT, PAIRS, RADIUS, jacket, paths


def segment_lower(a, b):
    """Conservative distance bound between two unions of straight segments.

    A point on AB at parameter t is the mean of an endpoint picked with
    probabilities 1-t and t. Its variance is t(1-t)|AB|^2. For independent
    choices on the two segments the expected squared distance is at least
    the smallest squared endpoint distance. Subtract both maximum variances.
    """
    def max_squared(p):
        return np.max(np.sum(np.diff(p, axis=0)**2, axis=1))
    variance = .25*(max_squared(a)+max_squared(b))
    return float(np.sqrt(max(0., cdist(a, b, metric="sqeuclidean").min()-variance)))


def radius_estimate(q):
    # Circumcircles of neighbouring triples. This is a sampled bend diagnostic.
    a, b = np.diff(q, axis=0)[:-1], np.diff(q, axis=0)[1:]
    norm = lambda v: np.linalg.norm(v, axis=1)
    k = 2*norm(np.cross(a, b))/(norm(a)*norm(b)*norm(a+b))
    return float(1./k.max()) if k.max() else None


def inspect():
    family = paths()
    bounds = []
    for a, b in combinations(range(8), 2):
        gap = segment_lower(family[a], family[b])-2*RADIUS
        bounds.append(dict(blades=[a, b], lower_gap_um=gap*1000))
    # Each triangulated jacket vertex is within R of its station on the
    # centreline. Thus the triangles lie inside the segment capsules, too.
    bends, envelope = [], []
    for j, route in enumerate(family):
        vs, _ = jacket(route)
        centres = route.repeat(24, axis=0)
        np.testing.assert_allclose(np.linalg.norm(vs[:-24]-centres, axis=1), RADIUS, atol=1e-11)
        np.testing.assert_allclose(np.linalg.norm(vs[-24:]-route[-1], axis=1), CORE, atol=1e-11)
        np.testing.assert_allclose(route[route[:, 0] > -6.42, 2], DEFAULT.pins[j], atol=1e-12)
        bends.append(radius_estimate(route))
        back = route[route[:, 0] <= EXIT]
        envelope.append(float(np.linalg.norm(back[:, 1:], axis=1).max()+RADIUS))
    return dict(contacts=len(family), pairs=[j for j, *_ in PAIRS],
                old_entry_pitch_mm=.35*1.02, old_diameter_mm=2*.381,
                old_entry_overlap_mm=2*.381-.35*1.02, diameter_mm=2*RADIUS,
                jacket_envelope_mm=max(envelope), outer_radius_mm=2.925,
                min_sampled_bend_radius_mm=min(bends),
                min_gap_bound_um=min(c["lower_gap_um"] for c in bounds), clearances=bounds)


def wrist(folder, width=1600, samples=24, threads=3):
    """Two uncropped Cycles frames at one pose and one calibrated field of view."""
    from milli_sim import environment
    from tools.realism_physics import visual
    from tools.realism_state import reset_identity
    from engine.visual_profile import stamp

    folder = folder.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    with environment("base/01-ac-n00", observation="proprio", command="joint", horizon=1, hz=20) as (case, env):
        from ethernet.export import Frame
        env.reset(seed=case.seed)
        m, d = env.a.m, env.a.d
        before = reset_identity(m, d)
        captures = []
        for profile in ("reference-r1", "reference"):
            with visual(profile), closing(Frame(env.a, width, samples, threads)) as worker:
                record = worker.capture(d.qpos, "left_wrist", folder/(profile+".png"))
                record["revision"] = stamp(cell="01")
                captures.append(record)
        if (before != reset_identity(m, d)
                or any(captures[0][k] != captures[1][k] for k in ("camera", "mount", "K", "spp", "parent"))
                or captures[0]["sha256"] == captures[1]["sha256"]):
            raise ValueError("Unmatched pose or unchanged pair")
        return dict(seed=int(case.seed), physical_reset_sha256=before, width=width,
                    samples=samples, threads=threads, captures=captures)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--wrist", type=Path, help="Optionally render two registered wrist images in a new folder")
    args = p.parse_args()
    result = inspect()
    if result["min_gap_bound_um"] <= 0 or result["jacket_envelope_mm"] >= result["outer_radius_mm"]:
        raise ValueError("Terminations overlap or lie outside the jacket")
    if args.wrist:
        result["wrist"] = wrist(args.wrist)
    with args.out.open("x") as f:
        print(json.dumps(result, indent=2, allow_nan=False), file=f)
    print({k: val for k, val in result.items() if k != "clearances"})


if __name__ == "__main__":
    main()
