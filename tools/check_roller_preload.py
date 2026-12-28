"""S04 diagnostic. Compare the preloaded roller before, during and after lift-off."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_scientific.workcells.placement import build

JOINT = "roller/0/travel"


def pulse(model, initial, steps, peak):
    """Apply a 10 ms half-cosine pulse, then unload for 20 ms on a private copy."""
    d = mj.MjData(model)
    mj.mj_copyData(d, model, initial)
    j = model.joint(JOINT)
    q, v = j.qposadr[0], j.dofadr[0]
    base = d.qfrc_applied[v]
    start = d.qpos[q]
    roller = model.geom("roller/0").id
    rims = {i for i in range(model.ngeom) if model.geom(i).name.startswith("rim/")}
    dt = model.opt.timestep
    axis = np.linspace(0, 1, 20*steps+1)
    force = peak * 20*steps * np.diff(axis/2 - np.sin(2*np.pi*axis)/(4*np.pi))
    free = []
    offset = []
    for i in range(60*steps):
        d.qfrc_applied[v] = base + (force[i] if i < len(force) else 0.)
        mj.mj_step(model, d)
        # mj_step reports the contact manifold at the start of the interval.
        free.append(not any(roller in c.geom and (c.geom[0] in rims or c.geom[1] in rims)
                            and c.efc_address >= 0 for c in d.contact))
        offset.append((d.qpos[q] - start)*1e6)
    if not rims or free[0] or d.warning.number.any() or not np.isfinite(offset).all():
        raise ValueError("Invalid roller contact or dynamics")
    # Ignore isolated samples when reporting the longest loss of contact.
    edges = np.flatnonzero(np.diff([False, *free, False])).reshape((-1, 2))
    durations = edges[:, 1] - edges[:, 0]
    a, b = edges[durations.argmax()] if len(edges) else (0, 0)
    return dict(peak_N=peak, contact_loss_count=len(edges),
                longest_loss_ms=float((b-a)*dt*1000), contact_at_end=not free[-1],
                peak_outward_um=float(max(offset)), residual_um=float(offset[-1]))


def sweep(seed):
    _, trial = build("S04", seed, None)
    m, d = trial.m, trial.d
    joint = m.joint(JOINT)
    preload = float(-d.qfrc_spring[joint.dofadr[0]])
    old_dt = m.opt.timestep
    if not np.isclose(old_dt, .0005) or preload <= 0:
        raise ValueError("Unexpected baseline")
    samples = {}
    try:
        for steps in (1, 8, 16, 32):
            m.opt.timestep = old_dt / steps
            samples[f"{1e6*m.opt.timestep:g}"] = [
                pulse(m, d, steps, load) for load in (0., .09, preload, 1.5*preload, 2*preload)]
    finally:
        m.opt.timestep = old_dt
    return dict(spring_preload_N=preload, at_timestep_us=samples)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    rows = {seed: sweep(seed) for seed in (0, 7)}
    with args.output.open("x") as out:
        json.dump(rows, out, indent=2, allow_nan=False)
        out.write("\n")
