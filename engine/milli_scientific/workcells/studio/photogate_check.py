"""Inspect the photogate as mechanical and indicator geometry on a fresh reopen."""

import numpy as np
from hashlib import sha256


def plan(s, ids, geo):
    (obj,) = [o for o in s.objects if "photogate_source" in o]
    assert obj["nested_component"] == "Body008.Shape.brp"
    assert (
        obj["photogate_source"]
        == "938b20e44d5d80f683e5cae9fa1b58045956e01fe7b57cf6e83a7be2a96f0276"
    )
    assert (
        obj["milli_surface_sha256"]
        == "ccff34d02dd635502f9de12e468051304d4d74c9594187992a040f0bc91298ef"
    )
    assert not obj.hide_render and not len(obj.modifiers)
    assert obj["licence"] == "CERN-OHL-W-2.0"
    m = obj.data
    v = np.empty(len(m.vertices) * 3, dtype="<f4")
    f = np.empty(len(m.loops), dtype="<i4")
    m.vertices.foreach_get("co", v)
    m.loops.foreach_get("vertex_index", f)
    assert (
        sha256(v.tobytes()).hexdigest()
        == "6c151efbcd02b05339f23490f6a452dd6cf1e514e9260b536a1fc50d94ec7540"
    )
    assert (
        sha256(f.tobytes()).hexdigest()
        == "fadd4486e0396d6b18809a7304d192ff32c2eef73f00965ed52a6eac0c0c9823"
    )
    R = np.asarray(obj.matrix_world)[:3, :3]
    assert np.max(abs(R.T @ R - np.eye(3))) < 1.0e-5
    eyes = {o["aperture_mark"]: o for o in s.objects if "aperture_mark" in o}
    assert set(eyes) == {-1, 1}
    lamps = [o for o in s.objects if "ir_condition" in o]
    assert len(lamps) == 4 and sorted(int(o["ir_condition"]) for o in lamps) == [0, 0, 1, 1]
    unit = next(i for i, g in enumerate(ids) if geo[str(g)]["name"] == "bob")
    return (
        eyes,
        lamps,
        unit,
        dict(
            mesh=obj["milli_surface_sha256"],
            gate_mm=101.0,
            max_lens_mm=0.0,
            max_center_mm=0.0,
            bob_samples=0,
            other_occlusions=0,
            clear_samples=0,
        ),
    )


def check(plan, t, d, poses, basis):
    eyes, lamps, unit, stats = plan
    for o in lamps:
        expected = o["ir_condition"] != int(d["beam"] or d["spurious"])
        assert o.hide_render == o.hide_viewport == expected, ("gate lamp", t, o.name)
    stats[
        "other_occlusions" if d["spurious"] else "bob_samples" if d["beam"] else "clear_samples"
    ] += 1
    p = []
    for j in (-1, 1):
        M = np.asarray(eyes[j].matrix_world)
        xyz = 10 * M[:3, 3] @ basis
        axis = M[:3, 2] @ basis
        assert abs(float(axis[0]) + j) < 0.00001
        err = float(np.linalg.norm(xyz - [417.0 + 50.5 * j, 48.0, d["z"]]))
        assert err < 0.001, ("aperture", t, j, xyz, d["z"])
        p.append(xyz)
        stats["max_lens_mm"] = max(stats["max_lens_mm"], err)
    # Transverse projection in the saved scene, using the measured eye line.
    a, b = p
    r = poses[t, unit, :3] - a
    delta = np.linalg.norm(np.cross(b - a, r)) / np.linalg.norm(b - a)
    e = abs(float(delta) - d["centre"])
    if e >= 0.001:
        raise ValueError(("beam to centre", t, delta, d["centre"]))
    stats["max_center_mm"] = max(stats["max_center_mm"], e)
