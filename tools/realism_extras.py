"""Optional dynamic studies for the portable review, separate from reset comparisons."""
import json
import re
from hashlib import sha256
from shutil import copyfile

import numpy as np
from PIL import Image

from engine.visual_profile import revision


def include_loads(root, row):
    from tools.m3_exposures import grip_events
    from tools.m3_loads import run_name
    dest = root/"m3"
    paths = [dest/name for name in ("index.html", "loads.json", "summary.json")]
    blob = paths[1].read_text().strip()
    html = paths[0].read_text(encoding="utf-8")
    if blob.replace("<", "\\u003c") not in html:
        raise ValueError("Different M3 table and interactive dashboard")
    items = json.loads(blob)["runs"]
    compact = [{k: v for k, v in item.items() if k != "windows"} for item in items]
    if not items or compact != json.loads(paths[2].read_bytes()):
        raise ValueError("Incomplete M3 bundle")
    entries = []
    for run in items:
        r = run["record"]
        name = run_name(r)
        if (type(r["trial"]) is not int or r["mode"] not in ("drive", "undo", "store")
                or not r["complete"] or r["commands"] != r["total_ms"]
                or r["decision"]["passed"] != (not r["decision"]["failed"])):
            raise ValueError(f"Inconsistent M3 recording {name}")
        entries.append(dict(name=name, mode=r["mode"], trial=r["trial"],
                            variant=r.get("variant", "base"), seconds=r["commands"]/1000.,
                            passed=r["decision"]["passed"], failed=r["decision"]["failed"],
                            peak_speed=run["physics"]["speed"]["peak_ratio"],
                            pitch_mm=run["physics"]["pitch_mm"],
                            peak_mNm=run["physics"]["peak_abs_torque_mNm"]))
        if "exposures" not in run:
            continue
        shots = run["exposures"]
        grip_events(shots, r)
        meta = dest/"frames"/name/"frames.json"
        if (shots["archive"] != name or shots != json.loads(meta.read_bytes())
                or shots["raw_sha256"] != r["raw_sha256"]):
            raise ValueError("Wrong M3 frames")
        paths.append(meta)
        for event in shots["frames"]:
            if set(event["cameras"]) != {"head", "right_wrist"}:
                raise ValueError("Missing paired cameras")
            for k, image in event["cameras"].items():
                filename = f'{event["step"]:07d}-{k}.png'
                if image["file"] != filename:
                    raise ValueError("M3 image filename mismatch")
                path = meta.parent/filename
                with Image.open(path) as im:
                    if sha256(im.tobytes()).hexdigest() != image["rgb_sha256"]:
                        raise ValueError(f"Changed M3 image {path}")
                paths.append(path)
    row["loads"] = entries
    return paths


def include_opening(root, source, row):
    from tools.furniture_report import COMPARISONS, validate
    name = row["id"]
    seed, cases = COMPARISONS[name]
    dataset = json.loads((source/"camera"/(name+".json")).read_bytes())
    if (dataset["cell"] != name or dataset["seed"] != seed or len(dataset["frames"]) != 8
            or dataset["profile"] != revision("reference", None, cell=name)):
        raise ValueError(f"Incorrect opening study {name}")
    dest = root/"opening"
    dest.mkdir(exist_ok=True)
    paths = []
    data = []
    for i, key in enumerate(cases):
        report, trace, q = validate(source/key)
        if (report["cell"], report["seed"]) != (name, seed):
            raise ValueError(f"Mismatched opening trial for {key}")
        pictures = []
        for t, e in zip((0., 1.75, 2.75, 3.55), dataset["frames"][i*4:i*4+4], strict=True):
            step = round(t/report["step_s"])
            if (e["case"] != i or e["seconds"] != t or e["archive"] != key or e["step"] != step
                    or e["q_sha256"] != sha256(q[step].data).hexdigest()
                    or e["opening_deg"] != float(np.rad2deg(trace[step, 2]))
                    or e["file"] != f"{name}-{i}-{step}.png"):
                raise ValueError(f"Wrong opening frame for {key}")
            origin = source/"camera"/e["file"]
            with Image.open(origin) as im:
                if (im.size != (dataset["width"], dataset["width"]*3//4) or im.mode != "RGB"
                        or sha256(im.tobytes()).hexdigest() != e["rgb_sha256"]):
                    raise ValueError(f"Incorrect image {origin}")
            path = dest/origin.name
            copyfile(origin, path)
            paths.append(path)
            pictures.append(dict(file=path.relative_to(root).as_posix(), time=t, pixels=e["rgb_sha256"],
                                 angle=e["opening_deg"], moment_Nm=float(trace[step, 4])))
        data.append(dict(pictures=pictures, metrics=report["metrics"], sha256=report["trace_sha256"],
                         reset=report["initial"]))
    if (data[0]["reset"] != data[1]["reset"]
            or data[0]["pictures"][0]["pixels"] != data[1]["pictures"][0]["pixels"]):
        raise ValueError("Mismatched starting conditions")
    row["opening"] = dict(seed=seed, samples=dataset["samples"], cases=data)
    return paths


def validate_apertures(dataset, *, archived=False):
    from tools.study_m3_aperture import aperture
    radial = [30, 45, 70, 100, 150]
    records = dataset["records"]
    legacy = archived and dataset["visual_profile"] == "visual-v3-reference"
    if (dataset["cell"] != "04" or dataset["layout"] != "fixture" or dataset["camera"] != "right_wrist"
            or (not legacy and dataset["visual_profile"] != revision("reference", None, cell="04"))
            or dataset["width"] % 4 or dataset["width"] <= 0 or dataset["samples"] <= 0
            or len(records) != len(radial)
            or not all(re.fullmatch("[0-9a-f]{64}", item[key]) for item in records for key in ("state", "pixels"))
            or len({item["pixels"] for item in records}) != len(records)):
        raise ValueError("Invalid M3 bore comparison")
    for item, um in zip(records, radial, strict=True):
        tag = "nominal" if um == 70 else f"bore_{um:03d}"
        measurement = item["physical"]
        radius = 1.5 + .001*um
        if (item["variant"] != tag or item["file"] != tag+".png" or measurement["radial_um"] != um
                or measurement["walls"] != 64 or not 0 <= item["projection_error_px"] < .004
                or not 0 <= item["arm_error"] < 1e-8
                or any(item[k] != records[0][k] for k in ("fixture", "lens", "state"))
                or item["render_radius_mm"] != radius
                or not abs(measurement["diameter_mm"]-2*radius) <= 4e-6):
            raise ValueError(f"Different bore, fixture, reset or camera for {tag}")
        size = aperture(item["lens"], **item["fixture"], radius=radius, width=dataset["width"], legacy=legacy)
        for key, values in size.items():
            if not np.allclose(values, item["aperture"][key], rtol=0., atol=1e-7):
                raise ValueError("Incorrect projected aperture")
    return [dataset["width"], dataset["width"]*3//4]


def include_apertures(root, source, row):
    from tools.study_m3_aperture import aperture_response

    dataset = json.loads((source/"apertures.json").read_bytes())
    size = validate_apertures(dataset)
    dest = root/"bores"
    dest.mkdir(exist_ok=True)
    paths = []
    def frames():
        for item in dataset["records"]:
            with Image.open(source/item["file"]) as im:
                if (list(im.size) != size or im.mode != "RGB" or im.format != "PNG"
                        or sha256(im.tobytes()).hexdigest() != item["pixels"]):
                    raise ValueError("Modified wrist frame")
                yield im

    row["bore_response"] = aperture_response(dataset, frames())
    for name in ["apertures.json", *(item["file"] for item in dataset["records"])]:
        if not (dest/name).exists() or not (dest/name).samefile(source/name):
            copyfile(source/name, dest/name)
        paths.append(dest/name)
    row["bores"] = dataset
    return paths


def add_studies(root, rows, args):
    paths = []
    if getattr(args, "fingerprint", None):
        from tools.physics_fingerprint import read
        source = read(args.fingerprint)
        subset = {}
        for row in rows:
            cell = row["id"]
            match = source["cells"][cell]
            case = match["case"]
            if (case["key"] != row["key"] or case["seed"] != row["seed"]
                    or case["domain"] != row["domain"] or case["arm"] != row["robot"]
                    or match["physical_reset_sha256"] != row["motion"].get("physical_reset_sha256")):
                raise ValueError(f"Different model audit reset for {cell}")
            subset[cell] = match
            row["fingerprint"] = dict(mujoco=source["mujoco"], mechanics=match["mechanics"]["sha256"],
                                      observations=match["observations"]["sha256"])
        output = root/"model-fingerprint.json"
        if output.exists() and output.samefile(args.fingerprint):
            if subset.keys() != source["cells"].keys():
                raise ValueError("Cannot overwrite a complete fingerprint with a subset")
        else:
            output.write_text(json.dumps(dict(source, cells=subset), sort_keys=True, indent=2)+"\n")
        paths.append(output)
    if getattr(args, "bores", None):
        match = next((r for r in rows if r["id"] == "04"), None)
        if match is None:
            raise ValueError("Select the M3 workcell 04 to include guide apertures")
        paths.extend(include_apertures(root, args.bores, match))
    skew = getattr(args, "entry_skew", None)
    if skew and not getattr(args, "entry", None):
        raise ValueError("--entry-skew requires --entry")
    if getattr(args, "entry", None):
        from tools.guide_entry_report import include
        match = next((r for r in rows if r["id"] == "04"), None)
        if match is None:
            raise ValueError("Select M3 station 04 to include entry data")
        paths.extend(include(root, [*args.entry, *(skew or [])], match))
    for row in rows:
        if row["id"] == "01" and getattr(args, "termination", None):
            folder = args.termination
            proof = json.loads((folder/"wrist.json").read_bytes())["wrist"]
            if (proof["physical_reset_sha256"] != row["motion"].get("physical_reset_sha256")
                    or proof["seed"] != row["seed"] or proof["width"] != 1600 or proof["samples"] != 24):
                raise ValueError("Incompatible RJ45 wrist exposure")
            photos = []
            for p, receipt in zip(("reference-r1", "reference"), proof["captures"], strict=True):
                origin = folder/"wrist"/(p+".png")
                if (sha256(origin.read_bytes()).hexdigest() != receipt["sha256"]
                        or receipt["camera"] != "left_wrist" or receipt["spp"] != proof["samples"]
                        or receipt["revision"] != revision(p, None, cell="01")):
                    raise ValueError(f"Changed wrist capture {p}")
                with Image.open(origin) as im:
                    if im.size != (1600, 1200):
                        raise ValueError("Incorrect RJ45 wrist frame size")
                copyfile(origin, root/("rj45-"+origin.name))
                photos.append("rj45-"+origin.name)
                paths.append(root/photos[-1])
            row["inspection"] = dict(photos=photos, evidence=proof,
                                     caption="注册初态的左腕视角，1600 × 1200，24 spp。点击查看八条绝缘线在护套中的排布。")
        if row["id"] == "04" and getattr(args, "m3", False):
            paths.extend(include_loads(root, row))
        if row["id"] in ("cabinet-stocked", "chest-stocked") and getattr(args, "opening", None):
            paths.extend(include_opening(root, args.opening, row))
    return paths
