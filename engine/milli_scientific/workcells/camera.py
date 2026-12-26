"""RGB on the actual robot. No segmentation IDs, depth buffer, or movable cameras."""

import os
from pathlib import Path
import warnings
import numpy as np
import mujoco as mj
from PIL import Image


def project(lens, xyz_mm):
    fx, fy, u0, v0 = lens["K"]
    p = (0.001 * np.asarray(xyz_mm) - lens["xyz"]) @ np.asarray(lens["R"])
    if np.any(p[..., 2] >= 0):
        raise ValueError("behind camera")
    return p[..., :2] * [-fx, fy] / p[..., 2:] + [u0, v0]


def render(m, d, cameras, shape=(640, 480), *, lit=None):
    filename = os.environ.get("MILLI_RANDOMIZATION_FILE")
    if filename:
        from engine.rendering.preview import PreviewRenderer, load_visual
        visual = load_visual(filename)
    w, h = shape
    opts = mj.MjvOption()
    opts.geomgroup[3:] = False
    opts.sitegroup[:] = False
    opts.flags[mj.mjtVisFlag.mjVIS_JOINT] = False
    opts.flags[mj.mjtVisFlag.mjVIS_TENDON] = False
    oldw, oldh = m.vis.global_.offwidth, m.vis.global_.offheight
    try:
        m.vis.global_.offwidth = max(oldw, w)
        m.vis.global_.offheight = max(oldh, h)
        with mj.Renderer(m, h, w, max_geom=max(5000, m.ngeom * 2)) as viewer:
            ans = {}
            if filename:
                preview = PreviewRenderer.from_viewer(viewer)
            for name in cameras:
                viewer.update_scene(d, camera=name, scene_option=opts)
                if filename:
                    for issue in preview.apply_randomization(visual):
                        warnings.warn(issue, stacklevel=2)
                if "instrument/jointpos/z" in (m.sensor(k).name for k in range(m.nsensor)):
                    from .studio.lcd import segments

                    active = segments(-4.0e7 * d.sensor("instrument/jointpos/z").data[0] / 9.81)
                    # Paint only the temporary render scene. Never change the compiled model.
                    for g in viewer.scene.geoms[: viewer.scene.ngeom]:
                        if g.objtype != int(mj.mjtObj.mjOBJ_GEOM):
                            continue
                        tag = m.geom(g.objid).name
                        if tag.startswith("LCD/"):
                            g.rgba[:] = (0.034, 0.072, 0.064, 1.0 if tag in active else 0.0)
                if lit is not None:
                    for g in viewer.scene.geoms[: viewer.scene.ngeom]:
                        if g.objtype == int(mj.mjtObj.mjOBJ_GEOM):
                            key=m.geom(g.objid).name
                            if key.startswith("segment/"):
                                g.rgba[:] = (0.024, 0.041, 0.032, float(key in lit))
                            elif key == "meter/decimal" and "blank/meter/decimal" in lit:
                                g.rgba[3] = 0.0
                ans[name] = viewer.render().copy()
        return ans
    finally:
        m.vis.global_.offwidth = oldw
        m.vis.global_.offheight = oldh


def capture(trial, cam="head", label="measurement"):
    lens = next(x for x in trial.rig.poses(trial.d) if x["name"] == cam)
    rgb = (
        trial.acquire(lens, label)
        if hasattr(trial, "acquire")
        else render(trial.m, trial.d, [cam], lit=(trial.scene.active(trial.m,trial.d) if hasattr(trial.scene,"active") else None))[cam]
    )
    trial.captures.append((len(trial.actions), label, lens, rgb.copy()))
    return rgb, lens


def save(path, captures):
    path = Path(path)
    saved = []
    for tick, label, lens, rgb in captures:
        out = f"{tick:05d}-{lens['name']}-{label}.png"
        Image.fromarray(rgb).save(path / out)
        saved.append(dict(label=label, tick=tick, file=out, lens=lens))
    return saved
