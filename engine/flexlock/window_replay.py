"""Per-step side-rail metrology for an exact replay of a fit-window trial."""
from hashlib import sha256

import mujoco as mj
import numpy as np

from .audit import Observer
from .fit_window import build
from .fixture import CABLE, Spec
from .stage import sequence


def replay_rails(case, result):
    """Record only rail/ribbon pairs, then compare the full original observer trace.

    Contact distances and forces are from the dynamics solve. In MuJoCo they
    describe the pre-integration state, so read the slide before stepping too.
    """
    spec = Spec(**case["spec"])
    m = build(spec, case["floating"])
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    observer = Observer(m, spec)
    history = np.zeros((result["steps"], 52))
    rail = np.zeros(m.ngeom, dtype=bool)
    for side in (0, 1):
        rail[m.geom(f"guide{side}").id] = True
    slide = d.joint("float_y").qpos if case["floating"] else None
    force = np.empty(6)
    peak = overlap = insert_peak = sampled = impulse = stroke = before_rail = 0.
    first_rail_x_mm = None
    active = j = 0
    for phase, target, n in sequence(spec, **case["motion"]):
        d.ctrl[:] = target
        for i in range(n):
            if slide is not None:
                stroke = max(stroke, abs(float(slide[0])))
                if first_rail_x_mm is None:
                    before_rail = stroke
            observer.advance(d, history[j:j+1])
            j += 1
            normal = 0.
            if d.ncon:
                pairs = d.contact.geom
                for k in np.flatnonzero(rail[pairs].any(axis=1)):
                    a, b = pairs[k]
                    if not m.geom_contype[b if rail[a] else a] & CABLE:
                        continue
                    contact = d.contact[k]
                    if contact.efc_address < 0:
                        continue
                    mj.mj_contactForce(m, d, k, force)
                    normal += force[0]
                    overlap = max(overlap, -contact.dist)
            peak = max(peak, normal)
            if normal > 0 and first_rail_x_mm is None:
                first_rail_x_mm = float(history[j-1, 1]*1000)
            impulse += normal * m.opt.timestep
            active += int(normal > 0)
            if phase in ("insert", "rest"):
                insert_peak = max(insert_peak, normal)
                if i == n - 1:
                    sampled = max(sampled, normal)

    if (j != len(history) or sha256(memoryview(history)).hexdigest() != result["trace_sha256"]
            or sampled != result["guide_sample_peak_N"]):
        raise ValueError("Replay differs from the archived trace or sampled forces")
    return dict(rail_peak_N=float(peak), insert_rail_peak_N=float(insert_peak),
                rail_impulse_mNs=float(1000*impulse), rail_overlap_um=float(1e6*overlap),
                rail_active_ms=active*spec.step*.001, first_rail_x_mm=first_rail_x_mm,
                stroke_um=stroke*1.e6, before_rail_um=before_rail*1.e6,
                end_stroke_um=abs(float(slide[0]))*1.e6 if slide is not None else 0.)
