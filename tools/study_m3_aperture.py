"""Inspect five real M3 guide meshes in the same calibrated AC-One wrist view."""
import argparse
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image

from engine.visual_profile import light_seed, profile, stamp
import milli_sim


def aperture(lens, center, axes, radius, width, *, legacy=False):
    """Project the first full guide section, 50 µm below the top of the plate."""
    if legacy:
        theta = np.arange(128)*(2*np.pi/128)
    else:
        # Radius is measured across the flats. Project the actual vertices,
        # at the intersections of the 64 guide planes.
        theta = (np.arange(64) + .5)*(2*np.pi/64)
        radius = radius / np.cos(np.pi/64)
    local = np.column_stack((np.cos(theta)*radius, np.sin(theta)*radius, np.full(len(theta), -.05)))
    ring = np.asarray(center) + (local*.001) @ np.asarray(axes).T
    x, y, z = ((ring - np.asarray(lens["xyz"])) @ np.asarray(lens["R"])).T
    fx, fy, cx, cy = lens["K"]
    if np.any(z >= -.005):
        raise ValueError("Guide is behind or too close to the wrist")
    u = ((cx+.5) - fx*x/z)*width/640.-.5
    v = ((cy+.5) + fy*y/z)*width/640.-.5
    if u.min() < 0 or u.max() >= width or v.min() < 0 or v.max() >= width*3/4:
        raise ValueError("The guide must fit inside the sensor")
    return dict(bounds_px=[float(u.min()), float(v.min()), float(u.max()), float(v.max())],
                extent_px=[float(np.ptp(u)), float(np.ptp(v))])


def aperture_response(dataset, frames):
    """Measure local contrast on one common sensor grid. Never align or rescale the pixels."""
    records = dataset["records"]
    bounds = np.array([item["aperture"]["bounds_px"] for item in records])
    # Outward rounding plus two pixels on all sides for the edge filter.
    width = dataset["width"]
    height = width * 3 // 4
    lower = np.maximum(0, np.floor(bounds[:, :2].min(axis=0)).astype(int) - 2)
    upper = np.minimum([width, height], np.ceil(bounds[:, 2:].max(axis=0)).astype(int) + 3)
    box = [*lower.tolist(), *upper.tolist()]
    crops = []
    for _, image in zip(records, frames, strict=True):
        if image.size != (width, height) or image.mode != "RGB":
            raise ValueError("Mismatched wrist sensor grid")
        crops.append(np.asarray(image.crop(box), dtype=np.int16))
    pairs = []
    for i, j in combinations(range(len(records)), 2):
        change = np.max(np.abs(crops[i] - crops[j]), axis=2)
        a, b = (records[k]["aperture"]["extent_px"][0] for k in (i, j))
        pairs.append({
            "indices": [i, j],
            "width_delta_px": round(b - a, 6),
            "pixels_changed": int(np.count_nonzero(change)),
            "pixels_over_5": int(np.count_nonzero(change > 5)),
            "max_channel_delta": int(change.max()),
        })
    return {"box_xyxy_exclusive": box, "pairs": pairs}


def specimen(key, seed):
    from fastener.capture import cams, guide_clearance
    from fastener.guide import ALLOW, certify, compile_bore, standard
    from fastener.pocket import construct, design
    from fastener.sensing import state
    model, data = compile_bore(key)
    proof = certify(model, standard(), ALLOW[key])
    construct(design(seed, "fixture"), (model, data))
    mj.mj_forward(model, data)
    radius = 1.5 + guide_clearance(model)
    if abs(2*radius-proof["diameter_mm"]) > 4e-6:
        raise ValueError("Collision/render guide dimensions disagree")
    camera, block = data.camera("right_wrist"), data.body("fixture")
    lens = dict(K=cams["right_wrist"]["K"], xyz=camera.xpos.tolist(),
                R=camera.xmat.reshape(3, 3).tolist())
    geometry = dict(center=block.xpos.tolist(), axes=block.xmat.reshape(3, 3).tolist())
    return model, data, dict(variant=key, physical=proof, render_radius_mm=radius, lens=lens,
                            fixture=geometry, state=sha256(state(data).tobytes()).hexdigest())


def inspect(out, seed, width, samples, threads):
    from fastener.capture import View
    from fastener.guide import ALLOW
    if profile() != "reference" or light_seed() is not None:
        raise ValueError("Set MILLI_VISUAL_PROFILE=reference and unset MILLI_VISUAL_SEED")
    out.mkdir(exist_ok=False, parents=True)
    records = []
    for key in ALLOW:
        m, d, item = specimen(key, seed)
        if records and any(item[k] != records[0][k] for k in ("state", "fixture", "lens")):
            raise RuntimeError("Guide comparison requires identical free parts, arm and camera")
        item["aperture"] = aperture(item["lens"], **item["fixture"], radius=item["render_radius_mm"], width=width)
        view = View(m, width, samples, threads)
        try:
            rgb, error = view.expose(d, "right_wrist")
            image = out/(key+".png")
            Image.fromarray(rgb).save(image)
            item.update(file=image.name, pixels=sha256(rgb.tobytes()).hexdigest(),
                        projection_error_px=view.e.last["projection"], arm_error=error)
            records.append(item)
            print(key, item["physical"]["diameter_mm"], item["aperture"]["extent_px"], flush=True)
        finally:
            view.close()
    report = dict(cell="04", seed=seed, layout="fixture", visual_profile=stamp(cell="04"),
                  camera="right_wrist", width=width, samples=samples, records=records)
    (out/"apertures.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seed", type=int, default=36700)
    p.add_argument("--width", type=int, default=1600)
    p.add_argument("--samples", type=int, default=16)
    p.add_argument("--threads", type=int, default=2)
    args = p.parse_args()
    if not (0 <= args.seed < 2**32 and 128 <= args.width <= 4096 and args.width%4 == 0
            and 1 <= args.samples <= 512 and 1 <= args.threads <= 64):
        p.error("Use a valid seed, 4:3 sensor, sample count and thread count")
    args.out = args.out.resolve()
    with milli_sim.session():
        inspect(**vars(args))


if __name__ == "__main__":
    main()
