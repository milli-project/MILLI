"""Bundle only the images that the Scientific controller actually requested.

A comparison is keyed by control tick, sensor identity, and, for repeated
reads, occurrence within that tick. Different histories keep separate slots.
"""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re

from PIL import Image


def requested(path, audited, cell):
    ep = json.loads((path/"episode.json").read_bytes())
    if (ep["key"] != cell or path.name != audited["episode"]
            or ep["action_hash"] != audited["actions"]
            or ep["recording"]["engineering_sha256"] != audited["engineering_sha256"]
            or ep["observation_backend"] != audited["backend"]):
        raise ValueError(f"Not the audited {cell} episode")
    cameras = audited["cameras"]
    expected = cameras["schedule"]
    receipts = cameras.get("capture_receipts")
    if receipts is None:
        # Old audits list only mounted receipts. Recover instrument receipts
        # from the unchanged engineering ledger, never from episode.json alone.
        ledger = (path/"engineering.json").read_bytes()
        if sha256(ledger).hexdigest() != audited["engineering_sha256"]:
            raise ValueError(f"Changed engineering ledger for {cell}")
        receipts = json.loads(ledger)["capture_receipts"]
    mounted = [r for f, r in zip(ep["captures"], receipts, strict=True) if "K" in f["lens"]]
    if ep["capture_receipts"] != receipts or mounted != cameras["rgb_sha256"]:
        raise ValueError(f"Changed sensor receipts for {cell}")
    used = Counter()
    for idx, (sample, receipt, item) in enumerate(zip(
            ep["captures"], ep["capture_receipts"], expected, strict=True)):
        lens = sample["lens"]["name"]
        tick = sample["tick"]
        if not 0 <= tick <= audited["control_steps"] or item != [tick, lens]:
            raise ValueError(f"Wrong sensor or tick for {cell}")
        filename = sample["file"]
        if not re.fullmatch(r"[a-zA-Z0-9_-]+\.png", filename):
            raise ValueError(f"Invalid frame filename {filename!r}")
        key = (tick, lens, used[tick, lens])
        used[tick, lens] += 1
        file = path/filename
        rgb = "K" in sample["lens"]
        # A paletted PNG has the same raw sample bytes as a monochrome image
        # with those indices, but a browser displays the palette's colours.
        mode, size = ("RGB", (640, 480)) if rgb else ("L", (240, 240))
        with Image.open(file) as im:
            if (im.format != "PNG" or im.mode != mode or im.size != size or im.n_frames != 1
                    or "transparency" in im.info or sha256(im.tobytes()).hexdigest() != receipt):
                raise ValueError(f"Corrupt frame {file}")
            yield key, dict(index=idx, pixels=receipt, size=list(im.size), rgb=rgb), file


def align(directories, item, prefix="observations"):
    slots = {}
    sources = {}
    cell = item["id"]
    for side in ("native", "cycles"):
        entry = item["campaign"][side]
        path = directories[side]/cell/entry["episode"]
        for key, record, file in requested(path, entry, cell):
            tick, lens, sequence = key
            slot = slots.setdefault(key, dict(tick=tick, sensor=lens, repeat=sequence,
                                               rgb=record["rgb"], images={}))
            if slot["rgb"] != record["rgb"]:
                raise ValueError("Sensor type changed across two runs")
            rel = f'{prefix}/{cell}/{side}/{record["index"]:04d}.png'
            slot["images"][side] = dict(**record, file=rel)
            sources[rel] = file
    return [slots[k] for k in sorted(slots)], sources


def attach_request_images(root, results, cycles, *, native=None, prefix="observations"):
    files = []
    counts = dict(mounted=0, instruments=0, matching_requests=0, single_requests=0)
    directories = dict(native=native or root/"controllers", cycles=cycles)
    for item in results:
        if "campaign" not in item:
            continue
        slots, sources = align(directories, item, prefix)
        for slot in slots:
            number = len(slot["images"])
            counts["mounted" if slot["rgb"] else "instruments"] += number
            counts["matching_requests" if number == 2 else "single_requests"] += 1
        for name, source in sources.items():
            dest = root/Path(name)
            dest.parent.mkdir(exist_ok=True, parents=True)
            dest.write_bytes(source.read_bytes())
            files.append(dest)
        item["campaign"]["requests"] = slots
    return counts, files


def attach_spatial(root, results, source, seed, samples):
    """Keep a new installation and its input histories separate from the fixed comparison."""
    from tools.check_scientific_campaign import campaign
    selected = {r["id"]: r for r in results if r["domain"] == "scientific"}
    if not selected or seed <= 0:
        raise ValueError("Select Scientific workcells and a positive spatial seed")
    evidence = campaign(source/"cycles", source/"native", cells=list(selected), seed=seed, samples=samples)
    verified = []
    for pair in evidence["rows"]:
        name = pair["cell"]
        sides = [pair[key] for key in ("native", "cycles")]
        if any(entry["status"] not in ("passed", "failed", "unsupported") for entry in sides):
            raise ValueError(f"Missing or invalid spatial evidence for {name}")
        selected[name]["spatial"] = pair
        # Do not manufacture an image pair when e.g. IK failed during an
        # approach. Keep the runner failure and the surviving side's report.
        if any("cameras" not in entry for entry in sides):
            continue
        a, b = sides
        if (a["installation"] != b["installation"] or not a["installation"]
                or any(a[key] != b[key] for key in ("model", "reset", "seed", "robot"))
                or a["robot"] != selected[name]["robot"] or pair["comparison"]["status"] == "mismatch"):
            raise ValueError(f"Incompatible spatial evidence for {name}")
        verified.append(dict(id=name, campaign=pair))
    counts, files = attach_request_images(root, verified, source/"cycles",
                                          native=source/"native", prefix="spatial")
    return dict(seed=seed, counts=evidence["counts"], samples=samples, totals=evidence["totals"],
                exposures=counts, complete_pairs=len(verified)), files
