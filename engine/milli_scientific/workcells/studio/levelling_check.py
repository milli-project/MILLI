"""Physical and image-space checks on the saved levelling balance."""

from hashlib import sha256
from io import BytesIO
from math import asin, atan2, degrees
import numpy as np


def optics(packed, meta):
    from PIL import Image

    with Image.open(BytesIO(packed)) as im:
        a = np.array(im)
    nx, ny = meta["atlas"]
    assert a.shape == (ny * 244, nx * 244) and a.dtype == np.uint8
    centres = []
    for j, h in enumerate(meta["raw"]):
        u = 244 * (j % nx) + 2
        v = 244 * (j // nx) + 2
        image = a[v : v + 240, u : u + 240]
        assert sha256(image.tobytes()).hexdigest() == h
        # First recover what the controller saw (thresholded bright area).
        y, x = np.nonzero(image > 207)
        observed = np.array([x.mean() - 119.5, 119.5 - y.mean()]) / 17.0
        # Independent least-squares circle using only dark meniscus pixels.
        # Work in solver XY. Do not use a reference centre or known bubble radius.
        y, x = np.nonzero(image == 79)
        p = np.column_stack((x - 119.5, 119.5 - y)) / 17.0
        assert len(p) > 180
        cx, cy, k = np.linalg.lstsq(np.c_[2 * p, np.ones(len(p))], (p * p).sum(1), rcond=None)[0]
        size = np.sqrt(k + cx * cx + cy * cy)
        centres.append([*observed, cx, cy, size])
    return np.array(centres)[meta["frame"]]


def plan(s, geo, ports):
    marks = {}
    for name in ("spirit_air", "spirit_centre", "weighing_surface", "supply_tail"):
        (marks[name],) = [o for o in s.objects if name in o]
        assert not marks[name].hide_render
    feet = {o["foot_mark"]: o for o in s.objects if "foot_mark" in o}
    assert set(feet) == {0, 1}
    objects = {geo[str(o["milli_geom"])]["name"]: o for o in s.objects if "milli_geom" in o}
    pan = marks["weighing_surface"]
    n = int(pan["face_vertices"])
    assert n == 360 and not len(pan.modifiers)
    vertices = 10.0 * np.array([v.co[:] for v in pan.data.vertices][-n:])
    lines = np.roll(vertices[:, :2], -1, axis=0) - vertices[:, :2]
    radius = np.abs(lines[:, 0] * vertices[:, 1] - lines[:, 1] * vertices[:, 0]) / np.linalg.norm(
        lines, axis=1
    )
    assert np.all(abs(vertices[:, 2] - 98.0) < 0.00005)
    assert abs(radius.min() - 40.0) < 0.0001 and abs(radius.max() - 48.4) < 0.0001
    assert len(np.where(abs(radius - 40.0) < 0.0001)[0]) == 3
    obs = ports["vial"][1]
    import bpy as b

    (im,) = [
        t.image
        for mat in b.data.materials
        if mat.node_tree and mat.node_tree.get("milli_port") == "vial"
        for t in mat.node_tree.nodes
        if t.type == "TEX_IMAGE"
    ]
    readings = optics(im.packed_file.data, obs)
    assert len(readings) == s.frame_end
    return (
        marks,
        feet,
        objects,
        readings,
        dict(
            frames=0,
            inscribed_mm=float(2 * radius.min()),
            sampled_pan_edges=n,
            unique_fields=obs["unique"],
            max_air_mm=0.0,
            max_tilt_deg=0.0,
            max_rim_deg=0.0,
            max_leg_mm=0.0,
            max_chamber_mm=0.0,
            max_observation_mm=0.0,
            max_fit_mm=0.0,
            max_radial_mm=0.0,
            max_radius_error_mm=0.0,
            max_feed_offset_mm=0.0,
            observations=[],
        ),
    )


def check(plan, t, d, basis):
    marks, feet, objects, readings, stats = plan

    def xyz(o):
        return 10 * np.asarray(o.matrix_world)[:3, 3] @ basis

    def axes(o):
        return basis.T @ np.asarray(o.matrix_world)[:3, :3]

    def compare(name, err, limit=0.001):
        if not 0 <= err < limit:
            raise ValueError((name, t, err))
        stats[name] = max(stats[name], float(err))

    a = objects["balance"]
    R = axes(a)
    P = xyz(a) - R @ np.array([168.0, 0.0, 47.0])
    corr = R.T @ (xyz(marks["spirit_air"]) - xyz(marks["spirit_centre"]))
    compare("max_air_mm", np.linalg.norm(corr[:2] - [d["x"], d["y"]]))
    compare("max_radial_mm", abs(np.linalg.norm(corr[:2]) - d["radial"]))
    compare(
        "max_tilt_deg",
        max(abs(degrees(asin(R[2, j])) - d["ax" if j == 0 else "ay"]) for j in range(2)),
        0.0001,
    )
    plane = xyz(marks["weighing_surface"]) + axes(marks["weighing_surface"])[:, 2] * 98.0
    ceiling = xyz(objects["top"]) - R[:, 2] * 5.0
    compare("max_chamber_mm", abs((ceiling - plane) @ R[:, 2] - 232.0))
    air = readings[t]
    compare("max_observation_mm", np.linalg.norm(air[:2] - corr[:2]), 1 / 17.0)
    compare("max_fit_mm", np.linalg.norm(air[2:4] - corr[:2]), 0.25 / 17.0)
    compare("max_radius_error_mm", abs(air[4] - 2.2), 0.25 / 17.0)
    # DC strain relief encloses the cable even at the most tilted position.
    b = marks["supply_tail"]
    tail = xyz(b) + axes(b) @ np.array(b.data.splines[0].bezier_points[0].co) * 10.0
    diff = R.T @ (tail - P) - np.array([331.02, 26.21, 52.622])
    compare("max_feed_offset_mm", np.linalg.norm(diff), 1.3)
    for i, name in enumerate(("left", "right")):
        f = objects[name + "/toe"]
        ext = 6.0 - (R.T @ (xyz(f) - P))[2]
        compare("max_leg_mm", abs(ext - d[name]))
        v = R.T @ (xyz(feet[i]) - xyz(objects[name + "/handle"]))
        angle = degrees(atan2(-v[1], -v[0]))
        compare("max_rim_deg", abs((angle - d["turn" + str(i)] + 180.0) % 360.0 - 180.0), 0.002)
    stats["frames"] += 1
    if t in (0, 46, 416, 738, 1060, 1379, len(readings) - 1):
        stats["observations"].append(
            dict(
                tick=t,
                geometry_mm=corr[:2].tolist(),
                controller_mm=air[:2].tolist(),
                circle_mm=air[2:4].tolist(),
                radius_mm=float(air[4]),
            )
        )
