"""Package and verify the portable MILLI review without executing its HTML.

The manifest detects omissions and accidental edits. It is not a signature.
All checks read ZIP entries directly and do not extract files.
"""

import argparse
import io
import json
import math
from collections import Counter
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZIP_STORED, BadZipFile, ZipFile

from PIL import Image

SCHEMA = "milli.realism-review/1"
MANIFEST = "manifest.json"


def write(root, files):
    """Replace a previous verified archive only after the entire new set passes."""
    members = {}
    for p in files:
        name = p.relative_to(root).as_posix()
        if name in members or name == MANIFEST:
            raise ValueError(f"Duplicate archive entry {name}")
        members[name] = p
    with TemporaryDirectory(dir=root) as tmp:
        pending = Path(tmp) / "review.zip"
        entries = {}
        with ZipFile(pending, "w", compression=ZIP_DEFLATED, compresslevel=4) as archive:
            for name, path in sorted(members.items()):
                blob = path.read_bytes()
                entries[name] = {"bytes": len(blob), "sha256": sha256(blob).hexdigest()}
                archive.writestr(
                    name, blob, compress_type=ZIP_STORED if name.endswith(".png") else ZIP_DEFLATED
                )
            archive.writestr(MANIFEST, json.dumps({"schema": SCHEMA, "files": entries}, indent=2) + "\n")
        verify(pending)
        pending.replace(root / "review.zip")


def check_manifest(bundle, *, check_contents=True):
    names = bundle.namelist()
    if (
        len(names) != len(set(names))
        or MANIFEST not in names
        or any(":" in s or "\\" in s or {"", ".", ".."}.intersection(s.split("/")) for s in names)
    ):
        raise ValueError("Invalid or duplicate member name")
    manifest = json.loads(bundle.read(MANIFEST))
    if manifest.get("schema") != SCHEMA or set(names) != set(manifest["files"]) | {MANIFEST}:
        raise ValueError("Manifest and archive members differ")
    entries = manifest["files"]
    if check_contents:
        for name, record in entries.items():
            checked_member(bundle, name, record)
    return entries


def checked_member(bundle, name, record):
    blob = bundle.read(name)
    if record != {"bytes": len(blob), "sha256": sha256(blob).hexdigest()}:
        raise ValueError(f"Damaged entry {name}")
    return blob


class Evidence:
    """Track the files the page actually needs, independently of the ZIP manifest."""

    def __init__(self, bundle):
        self.bundle = bundle
        # Check each member as it is used to avoid reading the entire image
        # archive twice. An unreferenced entry fails the final inventory check.
        self.entries = check_manifest(bundle, check_contents=False)
        self.remaining = set(self.entries)

    def read(self, name):
        if name not in self.entries:
            raise ValueError(f"Missing review member {name}")
        self.remaining.discard(name)
        return checked_member(self.bundle, name, self.entries[name])

    def json(self, name):
        return json.loads(self.read(name))

    def image(self, name, *, digest=None, pixels=None, size=None, rgb=False, sensor_mode=None):
        blob = self.read(name)
        if digest is not None and self.entries[name]["sha256"] != digest:
            raise ValueError(f"Image mismatch {name}")
        with Image.open(io.BytesIO(blob)) as img:
            if (
                img.format != "PNG"
                or (rgb and img.mode != "RGB")
                or (sensor_mode and (img.mode != sensor_mode or img.n_frames != 1 or "transparency" in img.info))
                or (size is not None and list(img.size) != size)
                or (pixels is not None and sha256(img.tobytes()).hexdigest() != pixels)
            ):
                raise ValueError(f"Capture receipt mismatch for {name}")
            if pixels is None:
                img.verify()


def check_station(files, row, profiles):
    from tools.realism_review import validate_mechanics
    from tools.realism_state import matched_reset

    cell, motion = row["id"], row["motion"]
    physics = files.json(f"physics/{cell}.json")
    key = "physical_reset_sha256"
    if physics.get(key) != motion.get(key):
        raise ValueError(f"Inconsistent reset {cell}")
    expected = validate_mechanics(
        row, physics, row["seed"], motion.get("command_offset_rad", physics["command_offset_rad"])
    )
    if any(motion[k] != v for k, v in expected.items()):
        raise ValueError(f"Different mechanical summary for {cell}")
    if key in motion and motion.get("command_offset_rad") != physics["command_offset_rad"]:
        raise ValueError(f"Different mechanical probe offset for {cell}")
    if "visibility" in row:
        audit = row["visibility"]
        if (
            not physics.get(key)
            or physics[key] != audit[key]
            or audit["id"] != cell
            or audit["seed"] != row["seed"]
        ):
            raise ValueError(f"Incorrect visibility audit {cell}")

    science = row["domain"] == "scientific"
    sensors = {"head"} if science else {"head", "left_wrist", "right_wrist"}
    if row["path"] != (cell if science else row["domain"] + "/" + cell) or set(row["changes"]) != sensors:
        raise ValueError(f"Wrong station path or camera inventory for {cell}")
    metadata = []
    for profile, cameras, threads in zip(profiles, row["hashes"], row["threads"], strict=True):
        prefix = f"{row['path']}/{profile}/"
        meta = files.json(prefix + "metadata.json")
        width = meta["width"]
        size = [width, 3 * width // 4]
        if (
            meta["profile"] != profile
            or meta["key"] != row["key"]
            or meta["seed"] != row["seed"]
            or meta["state_sha256"] != row["state"]
            or meta.get("robot", "ac") != row["robot"]
            or meta["samples"] != row["samples"]
            or meta["threads"] != threads
            or meta.get("height", size[1]) != size[1]
            or meta["cameras"] != cameras
            or set(cameras) != sensors
            or (metadata and any(meta.get(k) != metadata[0].get(k) for k in ("lens", "width")))
        ):
            raise ValueError(f"Different record at {prefix}")
        for cam, digest in cameras.items():
            files.image(prefix + cam + ".png", digest=digest, size=size, rgb=True)
        metadata.append(meta)
    matched_reset([*metadata, physics, motion])
    return len(sensors) * len(profiles)


def check_models(files, rows):
    selected = {r["id"]: r for r in rows if "fingerprint" in r}
    if not selected:
        return
    # Check the recorded groups, never rebuild a station in the current checkout.
    from tools.physics_fingerprint import validate

    source = validate(files.json("model-fingerprint.json"))
    if selected.keys() != source["cells"].keys():
        raise ValueError("Different station set in model audit")
    for cell, row in selected.items():
        model = source["cells"][cell]
        case = {k: row[k] for k in ("key", "seed", "domain")}
        case.update(arm=row["robot"], hz=row["motion"]["hz"])
        identity = {
            "mujoco": source["mujoco"],
            "mechanics": model["mechanics"]["sha256"],
            "observations": model["observations"]["sha256"],
        }
        if (
            model["case"] != case
            or model["physical_reset_sha256"] != row["motion"].get("physical_reset_sha256")
            or identity != row["fingerprint"]
        ):
            raise ValueError(f"Different model audit for {cell}")


def check_recording(row, side, samples, spatial):
    """Check both complete pairs and a surviving side when the other runner failed."""
    from tools.check_scientific_campaign import camera_mode

    cell = row["id"]
    record = row["campaign"][side]
    if "cameras" not in record:
        if not spatial or record["status"] not in ("failed", "unsupported") or not record.get("failure"):
            raise ValueError(f"Missing controller evidence for {cell}/{side}")
        return False
    backend = "profiler" if cell == "S05" else "cycles" if side == "cycles" else "mujoco"
    mount = record.get("installation")
    spec = record["cameras"]
    if (
        record["status"] not in ("passed", "failed", "unsupported")
        or record["robot"] != row["robot"]
        or record["seed"] != row["seed"]
        or record["backend"] != backend
        or record.get("samples") != (samples if backend == "cycles" else None)
        or record["control_steps"] <= 0
        or record["control_steps"] * 40 != record["physical_steps"]
        or not spec["schedule"]
        or spec["mode"] != camera_mode(cell, backend, spec["rgb"])
        or not set(spec["instruments"]).isdisjoint(spec["rgb"])
        or len(spec["rgb_sha256"]) != sum(spec["rgb"].values())
        or Counter(sensor for _, sensor in spec["schedule"]) != {**spec["rgb"], **spec["instruments"]}
    ):
        raise ValueError(f"Incorrect controller protocol for {cell}/{side}")
    if spatial and (
        not mount or mount["robot"] != row["robot"] or mount["spatial"] is not True or mount["paired"] is not False
    ):
        raise ValueError(f"Incorrect sampled installation for {cell}/{side}")
    return True


def check_requests(files, row, counts, samples, prefix="observations"):
    from tools.check_scientific_campaign import compare

    cell = row["id"]
    campaign = row["campaign"]
    a, b = campaign["native"], campaign["cycles"]
    sides = ("native", "cycles")
    recorded = [check_recording(row, side, samples, prefix == "spatial") for side in sides]
    if campaign["cell"] != cell:
        raise ValueError(f"Different controller setup for {cell}")
    if not all(recorded):
        if "requests" in campaign or campaign.get("comparison") != compare(cell, b, a):
            raise ValueError(f"Spatial comparison without two recordings for {cell}")
        return False
    comparison = compare(cell, b, a)
    if comparison["status"] in ("mismatch", "unavailable"):
        raise ValueError(f"Different controller setup for {cell}")
    if (
        campaign.get("comparison") != comparison
        or any(type(campaign["comparison"][k]) is not type(v) for k, v in comparison.items())
    ):
        raise ValueError(f"Incorrect sensor comparison for {cell}")
    if "controller" in row:
        native = row["controller"]
        if (
            any(native[k] != a[k] for k in ("backend", "seed", "actions", "measurement"))
            or any(native[k] != a[k] for k in ("model", "reset", "engineering_sha256") if k in native)
            or native["strict"] != (a["status"] == "passed")
            or native["ticks"] != a["physical_steps"]
            or native["frames"] != len(a["cameras"]["schedule"])
            or native["state"] != a["state_hash"]
            or native["mesh_valid"] != a["mesh_valid"]
        ):
            raise ValueError(f"Different native controller for {cell}")
    slots = {}
    for slot in campaign["requests"]:
        key = (slot["tick"], slot["sensor"], slot["repeat"])
        if (
            key in slots
            or type(slot["tick"]) is not int
            or type(slot["repeat"]) is not int
            or not slot["images"]
            or set(slot["images"]).difference(sides)
            or type(slot["rgb"]) is not bool
        ):
            raise ValueError(f"Invalid or duplicate request for {cell}")
        slots[key] = slot
        counts["matching_requests" if len(slot["images"]) == 2 else "single_requests"] += 1
    # Rebuild each side in its own exposure order. Sorted UI slots may have
    # interleaved instruments or repeated reads from the same lens at one tick.
    for side in sides:
        record = campaign[side]
        spec = record["cameras"]
        occurrences, rgb, devices = Counter(), Counter(), Counter()
        receipts, mounted = [], []
        for index, (tick, sensor) in enumerate(spec["schedule"]):
            key = tick, sensor, occurrences[tick, sensor]
            occurrences[tick, sensor] += 1
            slot = slots.get(key)
            ref = slot["images"].get(side) if slot else None
            expected = f"{prefix}/{cell}/{side}/{index:04d}.png"
            if (
                not ref
                or type(ref["index"]) is not int
                or ref["index"] != index
                or ref["file"] != expected
                or ref["rgb"] is not slot["rgb"]
                or not isinstance(ref["pixels"], str)
                or ref["size"] != ([640, 480] if slot["rgb"] else [240, 240])
                or type(tick) is not int
                or not 0 <= tick <= record["control_steps"]
                or (index and tick < spec["schedule"][index - 1][0])
            ):
                raise ValueError(f"Missing or mixed request {cell}/{side}/{index}")
            files.image(expected, pixels=ref["pixels"], size=ref["size"], sensor_mode="RGB" if slot["rgb"] else "L")
            if "optical_motion" in ref:
                from tools.scientific_exposure import check_motion
                if not slot["rgb"]:
                    raise ValueError("Instrument incorrectly marked as mounted RGB")
                check_motion(ref["optical_motion"], slot, ref, cell, campaign[side]["states"])
            receipts.append(ref["pixels"])
            if slot["rgb"]:
                rgb[sensor] += 1
                mounted.append(ref["pixels"])
            else:
                devices[sensor] += 1
        if (
            len(receipts) != sum(side in slot["images"] for slot in slots.values())
            or dict(rgb) != spec["rgb"]
            or dict(devices) != spec["instruments"]
            or mounted != spec["rgb_sha256"]
            or ("capture_receipts" in spec and spec["capture_receipts"] != receipts)
        ):
            raise ValueError(f"Different audited sensor requests for {cell}/{side}")
        counts["mounted"] += len(mounted)
        counts["instruments"] += len(receipts) - len(mounted)
    return True


def check_campaigns(files, data):
    from tools.check_scientific_campaign import summarize

    counts = {"mounted": 0, "instruments": 0, "matching_requests": 0, "single_requests": 0}
    if "spatial" in data and "campaign" not in data:
        raise ValueError("Spatial study without fixed reference")
    for key in ("campaign", "spatial"):
        if any((key in row) != (key in data and row["domain"] == "scientific") for row in data["rows"]):
            raise ValueError(f"Incomplete {key} inventory")
        if key not in data:
            continue
        study = data[key]
        spatial = key == "spatial"
        rows = [r for r in data["rows"] if key in r]
        if not rows or study["samples"] <= 0 or study["samples"] != data["campaign"]["samples"]:
            raise ValueError(f"Invalid {key} sample budget")
        if spatial and study["seed"] <= 0:
            raise ValueError("Invalid spatial seed")
        exposures = dict.fromkeys(counts, 0) if spatial else counts
        complete = 0
        for row in rows:
            if row["seed"] != 0:
                raise ValueError("Expected fixed seed 0 for controller comparison")
            case = dict(id=row["id"], seed=study["seed"], robot=row["robot"], campaign=row[key]) if spatial else row
            complete += check_requests(files, case, exposures, study["samples"], "spatial" if spatial else "observations")
        if study.get("exposures") != exposures or (spatial and study["complete_pairs"] != complete):
            raise ValueError(f"Incorrect {key} exposure totals")
        summary = summarize((row[key] for row in rows), ("native", "cycles"))
        if any(study.get(field) != expected for field, expected in summary.items()):
            raise ValueError(f"Incorrect {key} controller totals")
    return counts


def check_grip_events(packet, physics):
    """Keep the full-rate peak and per-finger contact sums bound to the photos."""
    peak = physics["grip"]
    frames = packet["frames"]
    selected = [frame for frame in frames if "grip_overlap" in frame["labels"]]
    if peak["peak_um"] > 0 and (
        len(selected) != 1
        or selected[0]["step"] != peak["peak_step"]
        or selected[0]["grip_overlap_um"] != peak["peak_um"]
    ):
        raise ValueError("Different M3 peak grip exposure")
    for frame in frames:
        force = [0.0, 0.0]
        for point in frame["contacts"]:
            if point["finger"] not in (1, 2) or not 0 <= point["overlap_um"] <= frame["grip_overlap_um"] + 1e-8:
                raise ValueError("Invalid M3 grip contact")
            force[point["finger"] - 1] += point["normal_N"]
        if not all(
            math.isclose(a, b, rel_tol=0, abs_tol=1e-8) for a, b in zip(force, frame["finger_key_N"], strict=True)
        ):
            raise ValueError("Different M3 grip force")


def check_loads(files, entries):
    blob = files.read("m3/loads.json").decode("utf-8").strip()
    runs = json.loads(blob)["runs"]
    compact = [{k: v for k, v in run.items() if k != "windows"} for run in runs]
    if (
        not runs
        or compact != files.json("m3/summary.json")
        or blob.replace("<", "\\u003c") not in files.read("m3/index.html").decode("utf-8")
    ):
        raise ValueError("Different M3 dashboard and summary")
    for item, run in zip(entries, runs, strict=True):
        r, p = run["record"], run["physics"]
        variant = r.get("variant", "base")
        if variant not in ("base", "smooth", "relieved") or (variant == "relieved" and r["mode"] != "undo"):
            raise ValueError("Unknown M3 command stream")
        name = f"{r['trial']}-{r['mode']}" + ("" if variant == "base" else "-" + variant)
        if item != {
            "name": name,
            "trial": r["trial"],
            "mode": r["mode"],
            "variant": variant,
            "seconds": r["commands"] / 1000.0,
            "passed": r["decision"]["passed"],
            "failed": r["decision"]["failed"],
            "peak_speed": p["speed"]["peak_ratio"],
            "pitch_mm": p["pitch_mm"],
            "peak_mNm": p["peak_abs_torque_mNm"],
        }:
            raise ValueError(f"Different M3 record {name}")
        if "exposures" not in run:
            continue
        packet = run["exposures"]
        prefix = f"m3/frames/{name}/"
        if (
            packet["archive"] != name
            or packet["raw_sha256"] != r["raw_sha256"]
            or packet != files.json(prefix + "frames.json")
        ):
            raise ValueError(f"Different M3 frames {name}")
        if r["mode"] == "undo" and packet.get("event_schema") == "m3.grip/2":
            check_grip_events(packet, p)
        for frame in packet["frames"]:
            if set(frame["cameras"]) != {"head", "right_wrist"}:
                raise ValueError(f"Incomplete M3 views {name}")
            for camera, ref in frame["cameras"].items():
                if ref["file"] != f"{frame['step']:07d}-{camera}.png":
                    raise ValueError(f"Wrong M3 frame {name}")
                width = packet["width"]
                files.image(
                    prefix + ref["file"], pixels=ref["rgb_sha256"], size=[width, 3 * width // 4], rgb=True
                )


def check_extras(files, row):
    if "entry" in row:
        from tools.guide_entry_report import check as check_entry
        check_entry(files, row)
    if "shutter" in row:
        from tools.shutter_report import check
        check(files, row)
    if "inspection" in row:
        inspection = row["inspection"]
        if len(set(inspection["photos"])) != 2:
            raise ValueError("Expected two distinct inspection images")
        proof = inspection.get("evidence")
        if proof and (
            proof["physical_reset_sha256"] != row["motion"].get("physical_reset_sha256")
            or proof["seed"] != row["seed"]
        ):
            raise ValueError("Incorrect wrist reset")
        for name, ref in zip(inspection["photos"], proof["captures"] if proof else [None, None], strict=True):
            files.image(name, digest=ref["sha256"] if ref else None)
    if "bores" in row:
        from tools.realism_extras import validate_apertures
        from tools.study_m3_aperture import aperture_response
        data = files.json("bores/apertures.json")
        if data != row["bores"] or row["id"] != "04":
            raise ValueError("Different aperture comparison")
        size = validate_apertures(data, archived=True)
        for item in data["records"]:
            files.image("bores/"+item["file"], pixels=item["pixels"], size=size, rgb=True)
        if "bore_response" in row:
            def frames():
                for item in data["records"]:
                    with Image.open(io.BytesIO(files.read("bores/" + item["file"]))) as im:
                        yield im

            if row["bore_response"] != aperture_response(data, frames()):
                raise ValueError("Different local contrast at the M3 opening")
    elif "bore_response" in row:
        raise ValueError("No M3 frames for local contrast")
    if "loads" in row:
        check_loads(files, row["loads"])
    if "opening" in row:
        cases = row["opening"]["cases"]
        if (
            len(cases) != 2
            or cases[0]["reset"] != cases[1]["reset"]
            or cases[0]["pictures"][0]["pixels"] != cases[1]["pictures"][0]["pixels"]
        ):
            raise ValueError("Different opening resets")
        for i, case in enumerate(cases):
            for shot, t in zip(case["pictures"], (0.0, 1.75, 2.75, 3.55), strict=True):
                if shot["time"] != t or not shot["file"].startswith(f"opening/{row['id']}-{i}-"):
                    raise ValueError("Different opening trial")
                files.image(shot["file"], pixels=shot["pixels"], rgb=True)


def verify(path):
    with ZipFile(path) as bundle:
        files = Evidence(bundle)
        data = files.json("review.json")
        encoded = json.dumps(data, ensure_ascii=False, separators=(",", ":"), allow_nan=False).replace(
            "<", "\\u003c"
        )
        if "const data=" + encoded + ";" not in files.read("review.html").decode("utf-8"):
            raise ValueError("HTML does not embed the published review")
        totals = {"cells": 0, "tasks": 0, "registered_pairs": 0, "frames": 0}
        if data["profiles"] != ["realistic", "reference-r1", "reference"] or not data["rows"]:
            raise ValueError("Unexpected profiles or empty review")
        check_models(files, data["rows"])
        seen = set()
        for row in data["rows"]:
            cell = row["id"]
            if cell in seen:
                raise ValueError(f"Duplicate station {cell}")
            seen.add(cell)
            totals["cells"] += 1
            totals["tasks"] += len(row["tasks"])
            totals["registered_pairs"] += sum(len(t["robots"]) for t in row["tasks"])
            totals["frames"] += check_station(files, row, data["profiles"])
            check_extras(files, row)
        counts = check_campaigns(files, data)
        if any(data["counts"][k] != v for k, v in totals.items()) or data["counts"]["max_depth_mm"] != max(
            r["motion"]["max_depth_mm"] for r in data["rows"]
        ):
            raise ValueError("Incorrect archive totals")
        if files.remaining:
            raise ValueError(f"Unreferenced archive files {sorted(files.remaining)[:5]}")
        return dict(**totals, requests=counts["mounted"] + counts["instruments"], files=len(files.entries))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    args = p.parse_args()
    try:
        print(json.dumps(verify(args.archive)))
    except (BadZipFile, OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        p.error(f"{args.archive}: {exc}")


if __name__ == "__main__":
    main()
