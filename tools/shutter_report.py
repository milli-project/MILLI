"""Bind separate 3D shutter studies to the exact instant that triggered them."""
from hashlib import sha256
import json
from shutil import copyfile

import numpy as np
from PIL import Image

from tools.scientific_revisions import compare_rgb


MODES = {"instant": 0, "static": 20, "short": 5, "long": 20}


def validate(row, records):
    if records.keys() != MODES.keys() or "campaign" not in row:
        raise ValueError("A shutter study needs all four modes plus the audited campaign")
    base = records["instant"]
    tick = base["tick"]
    entry = row["campaign"]["cycles"]
    shots = [r for r in row["campaign"]["requests"]
             if r["rgb"] and r["tick"] == tick and r["sensor"] == "head" and "cycles" in r["images"]]
    if len(shots) != 1:
        raise ValueError("Missing or ambiguous head camera request")
    image = shots[0]["images"]["cycles"]
    common = ("tick", "lens", "samples", "motion_steps", "model", "reset", "engine",
              "geometry", "original_sha256", "q_sha256", "window_sha256", "state",
              "threads", "render_seed", "denoising", "animated_geoms")
    for mode, rec in records.items():
        if (rec["cell"] != row["id"] or rec["mode"] != mode or rec["tick"] <= 0
                or rec["shutter_ms"] != MODES[mode] or rec["position"] != "END"
                or rec["hz"] != 2000 or rec["poses"] != 41 or rec["animated_geoms"] <= 0
                or rec["camera"] != "head" or rec["lens"]["name"] != "head"
                or rec["model"] != entry["model"] or rec["reset"] != entry["reset"]
                or rec["state"] != entry["states"] or rec["source_spp"] != entry["samples"]
                or rec.get("visual_profile") != entry["visual_profile"]
                or rec["adaptive"] is not False or rec["samples"] < 1
                or not 0 <= rec["max_translation_mm"] <= .0002
                or not 0 <= rec["max_rotation_element"] <= 2e-6
                or not 0 <= rec["max_projection_error_px"] <= .002
                or any(rec[k] != base[k] for k in common)):
            raise ValueError(f"Inconsistent shutter settings or geometry for {mode}")
        if rec["original_pixels_sha256"] != image["pixels"]:
            raise ValueError("Shutter trial belongs to another source image")
    return image


def include(root, rows, folders):
    indexed = {r["id"]: r for r in rows}
    paths = []
    for folder in folders:
        records = {key: json.loads((folder/(key+".json")).read_bytes()) for key in MODES}
        cell = records["instant"]["cell"]
        if cell not in indexed or "shutter" in indexed[cell]:
            raise ValueError("Select an unambiguous shutter study per workcell")
        row = indexed[cell]
        image = validate(row, records)
        source = root/image["file"]
        with Image.open(source) as im:
            if sha256(im.tobytes()).hexdigest() != image["pixels"]:
                raise ValueError("Different controller image")
        target = root/"shutter"/cell
        target.mkdir(parents=True, exist_ok=True)
        frames = {}
        for key, rec in records.items():
            for suffix in (".png", ".json"):
                src = folder/(key+suffix)
                dst = target/src.name
                if not dst.exists() or not dst.samefile(src):
                    copyfile(src, dst)
                paths.append(dst)
            png = target/(key+".png")
            if sha256(png.read_bytes()).hexdigest() != rec["sha256"]:
                raise ValueError("Damaged shutter frame")
            with Image.open(png) as im:
                if im.mode != "RGB" or im.format != "PNG" or list(im.size) != image["size"]:
                    raise ValueError("Wrong exposure dimensions or colors")
                frames[key] = np.asarray(im)
        row["shutter"] = dict(records=records, differences={
            key: compare_rgb(frames["static"], frame) for key, frame in frames.items() if key != "static"})
    return paths


def check(files, row):
    records = row["shutter"]["records"]
    original = validate(row, records)
    # Different PNG encoders may serialize identical RGB arrays differently.
    files.image(original["file"], pixels=original["pixels"], size=original["size"], rgb=True)
    for key, record in records.items():
        base = f"shutter/{row['id']}/{key}"
        if files.json(base+".json") != record:
            raise ValueError("Different shutter record")
        files.image(base+".png", digest=record["sha256"], size=original["size"], rgb=True)
