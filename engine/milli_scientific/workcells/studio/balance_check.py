"""Read the instrument itself on reopen, independent of the numeric camera texture."""

import numpy as np

names = ("hundred", "ten", "fine")
capacity = np.array((500.0, 100.0, 10.0))


def plan(s):
    items = [x for x in s.objects if "balance_index" in x]
    by = {x["balance_index"]: x for x in items}
    targets = {p + a for p in ("base_", "index_", "end_") for a in names} | {"tip", "datum"}
    assert len(items) == len(targets) and set(by) == targets
    assert all(not o.hide_render and not o.hide_viewport for o in items)
    (pan,) = [o for o in s.objects if "plate_outer_mm" in o]
    v = np.empty(len(pan.data.vertices) * 3, dtype=np.float32)
    pan.data.vertices.foreach_get("co", v)
    diam = float(np.linalg.norm(v.reshape(-1, 3)[:, :2], axis=1).max()) * 20.0
    assert abs(diam - 152.4) < 1e-4 and pan["active_mm"] == 112
    return by, dict(
        max_mark_mm=0.0,
        max_value_g=0.0,
        max_pointer_mm=0.0,
        rim_diameter_mm=diam,
        flat_contact_mm=112.0,
    )


def check(plan, tick, d):
    by, stats = plan

    def loc(n):
        return np.asarray(by[n].matrix_world.translation) * 10.0

    a = np.array([loc("base_" + n) for n in names])
    b = np.array([loc("end_" + n) for n in names])
    p = np.array([loc("index_" + n) for n in names])
    r = b - a
    assert np.max(abs(np.linalg.norm(r, axis=1) - 180.0)) < 0.0003
    # The direction comes from the two engraved limits, including beam rotation.
    frac = ((p - a) * r).sum(1) / (r * r).sum(1)
    err = float(np.max(abs(frac * 180.0 - [d[k] for k in "uvw"])))
    eg = abs(float(frac @ capacity) - d["reading"])
    tip = abs(float(loc("tip")[2] - loc("datum")[2]) - d["pointer"])
    if max(err, tip) > 0.0005 or eg > 0.0015:
        raise ValueError(("engraved balance", tick, err, eg, tip))
    for k, a in zip(("max_mark_mm", "max_value_g", "max_pointer_mm"), (err, eg, tip)):
        stats[k] = max(stats[k], a)
