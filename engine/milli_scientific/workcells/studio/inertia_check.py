"""Independent readings from a packed S29 scene. Do not import the builder."""

from math import atan2, degrees, radians, sin, cos
import numpy as np


def plan(s, geo):
    marks = {
        a: {o["rotor_" + a]: o for o in s.objects if "rotor_" + a in o}
        for a in ("body", "band", "target", "pointer", "key")
    }
    for values in marks.values():
        assert set(values) == {-1, 1}
        assert not any(o.hide_render for o in values.values())
    objs = {geo[str(o["milli_geom"])]["name"]: o for o in s.objects if "milli_geom" in o}
    display = [o for o in s.objects if "rotor_digit" in o]
    assert len(display) >= 19
    for side in (-1, 1):
        metal = marks["body"][side]
        # Both sides of each flat and chamfer survive the file round trip.
        v = np.array([v.co[:] for v in metal.data.vertices]) * 10
        assert v.shape == (144, 3)
        for i in range(17):
            a = radians(126 + 18 * i)
            flat = np.array([cos(a), sin(a), 0.0])
            ri = v[[i * 8, i * 8 + 8, i * 8 + 7, i * 8 + 15]] @ flat
            ro = v[[i * 8 + 3, i * 8 + 11, i * 8 + 4, i * 8 + 12]] @ flat
            assert abs(ri - 4.30).max() < 0.00001 and abs(ro - 14.0).max() < 0.00001
        n = ("north" if side > 0 else "south") + "/"
        assert all(
            objs[n + f"collar{i:02}"].hide_render for i in range(20) if i not in (14, 15, 16)
        )
        assert not any(objs[n + i].hide_render for i in ("piston", "bridge", "key", "shoe"))
    return (
        marks,
        objs,
        display,
        dict(
            ticks=0,
            elements=19,
            flats=34,
            bore_radius_mm=4.30,
            rod_inradius_mm=4 * cos(radians(2.8125)),
            min_shoe_clearance_mm=10.0,
            max_shoe_clearance_mm=-10.0,
            max_radius_mm=0.0,
            max_key_deg=0.0,
            max_piston_mm=0.0,
            max_pivot_mm=0.0,
            max_preload_mm=0.0,
            max_pointer_deg=0.0,
            max_band_mm=0.0,
        ),
    )


def check(plan, t, d, basis):
    marks, objs, display, stats = plan

    def xyz(o):
        return 10 * np.asarray(o.matrix_world)[:3, 3] @ basis

    def heading(v):
        return degrees(atan2(-v[0], v[1]))

    def diff(a, b):
        return abs((a - b + 180.0) % 360.0 - 180.0)

    def compare(field, error, limit=0.001):
        if error >= limit:
            raise ValueError((field, error, t))
        stats[field] = max(stats[field], float(error))

    stats["ticks"] += 1
    assert all(o.hide_render == o.hide_viewport for o in display)
    a = sorted((o["rotor_digit"], o.data.body) for o in display if not o.hide_render)
    theta = round(float(d["theta"]), 3) % 360.0
    values = [format(theta, "07.3f")] + [
        format(round(20 * d[n + "/r"]) * 0.05, "06.2f") for n in ("north", "south")
    ]
    assert a == [(10 * i + k, c) for i, x in enumerate(values) for k, c in enumerate(x)], (
        t,
        values,
        a,
    )
    # Measure radii from the fixed stator. Track motion-roundoff of the rotating mesh separately.
    P = xyz(objs["encoder"]) + [0, 0, 35.5]
    assert np.linalg.norm(P - [328.0, 0.0, 65.0]) < 0.0001, (t, P)
    compare("max_pivot_mm", np.linalg.norm(xyz(objs["rod"]) - P), 0.0001)
    for j in (1, -1):
        n = ("north" if j > 0 else "south") + "/"
        zero = xyz(marks["target"][j])
        assert abs(zero[1] + j * d["target"]) < 0.0001 and abs(zero[0] - 415.36) < 0.0001
        arm = (xyz(marks["pointer"][-j]) - P) * j
        compare("max_pointer_deg", diff(heading(arm), d["theta"]))
        R = xyz(marks["band"][j]) - P
        compare("max_radius_mm", abs(np.linalg.norm(R[:2]) - d[n + "r"]))
        compare("max_pointer_deg", diff(heading(j * R), d["theta"]))
        compare(
            "max_band_mm",
            np.linalg.norm(xyz(marks["body"][j]) - xyz(objs[n + "bridge"]) + [0, 0, 14.95]),
        )
        key = xyz(marks["key"][j]) - xyz(objs[n + "key"])
        compare(
            "max_key_deg", diff(degrees(atan2(-key[1], -key[0])), d["theta"] + d[n + "turn"]), 0.002
        )
        piston = xyz(objs[n + "piston"])[2] - P[2]
        compare("max_piston_mm", abs(11.1 - piston - d[n + "advance"] * 0.001))
        shoe = xyz(objs[n + "shoe"])[2] - P[2]
        compare("max_preload_mm", abs(shoe + 5.02 - piston - d[n + "gap"] * 0.001))
        opening = float(shoe - 2.0 - stats["rod_inradius_mm"])
        stats["min_shoe_clearance_mm"] = min(stats["min_shoe_clearance_mm"], opening)
        stats["max_shoe_clearance_mm"] = max(stats["max_shoe_clearance_mm"], opening)
        if d[n + "pressure"] > 0.35 and opening > 0.001:
            raise ValueError(("unloaded shoe", n, t, opening))
