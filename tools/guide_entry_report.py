"""Pair the original and revised M3 gravity releases, including held-out orientations."""

import json
import math
import re
from collections import Counter
from pathlib import Path

from tools.study_guide_entry import (
    CASES,
    DURATION_MS,
    GATE_MM,
    HEIGHT_MM,
    LOAD_N,
    OFF_AXIS,
    SEED,
    SKEW_SEED,
    STEPS_US,
    STOP_MM,
    SUPPORT_FRACTION,
    TAIL_MS,
    skew_cases,
)

RADII = [30, 45, 70, 100, 150]
FIELDS = ("radial_um", "offset_um", "tilt_deg", "phase_deg", "azimuth_deg", "step_us")
READINGS = ("status", "end_mm", "normal_peak_N", "tangential_normal_peak_N", "energy_excess_uJ", "overlap_um")
FILES = ("axial-original", "axial-revised", "azimuth-original", "azimuth-revised")
SKEW = ("skew-original", "skew-revised")


def consistent_outcome(row):
    """Recheck the recorded crossing and tail. Allow for rounded summary lengths at the boundary."""
    gate = row["gate_ms"]
    dt = row["step_us"] / 1000
    depth = row["end_mm"]
    span = row["tail_axial_um"]
    loaded = row["tail_loaded_ms"]
    status = row["status"]
    if not (math.isfinite(span) and span >= 0 and 0 <= loaded <= TAIL_MS and (loaded/dt).is_integer()):
        return False
    if gate is not None:
        if not (0 < gate <= DURATION_MS and (gate/dt).is_integer()):
            return False
        return ((status == "entered" and depth >= GATE_MM)
                or (status == "returned" and depth <= GATE_MM and gate < DURATION_MS))
    if depth > GATE_MM:
        return False
    bearing = loaded >= SUPPORT_FRACTION * TAIL_MS
    return ((status == "supported" and bearing and span <= STOP_MM * 1000)
            or (status == "unresolved" and (not bearing or span >= STOP_MM * 1000)))


def index(data, *, revised, off_axis, skew=False):
    orientation = "skew" if skew else "azimuth" if off_axis else "positive-x"
    if data["schema"] == "m3-guide-entry/1":
        if revised or off_axis or skew:
            raise ValueError("Legacy entry data only cover original +X trials")
    elif (data["schema"] != "m3-guide-entry/2"
          or data["orientation"] != orientation
          or data.get("sampling_seed") != (SKEW_SEED if skew else None)
          or not math.isclose(data["extension_um"], 300 if revised else 0)):
        raise ValueError("Wrong M3 entry surface or sweep")
    wall = data["contacts"]["wall0"]
    if (wall["solimp"] != [.90 if revised else .995, .999, .0001, .5, 2.]
            or data["fixture_seed"] != SEED or data["duration_ms"] != DURATION_MS or data["gate_mm"] != GATE_MM
            or data["height_mm"] != HEIGHT_MM or data["tail_ms"] != TAIL_MS or data["load_N"] != LOAD_N
            or data["support_fraction"] != SUPPORT_FRACTION or data["stop_mm"] != STOP_MM
            or not re.fullmatch("[0-9a-f]{64}", data["initial_sha256"])
            or not math.isclose(data["major_mm"], 3, abs_tol=1e-6)):
        raise ValueError("Wrong screw, timing or upper guide")
    cases = OFF_AXIS if off_axis else tuple((*pose, 0) for pose in CASES)
    if skew:
        cases = skew_cases()
    expected = {(r, *pose, step) for r in RADII for pose in cases for step in STEPS_US}
    traces = data["trace_sha256"]
    variants = {r: "nominal" if r == 70 else f"bore_{r:03d}" for r in RADII}
    if (set(traces) != set(variants.values()) or len(set(traces.values())) != len(RADII)
            or not all(re.fullmatch("[0-9a-f]{64}", value) for value in traces.values())):
        raise ValueError("Missing or duplicate entry trace")
    result = {}
    for row in data["rows"]:
        if (("azimuth_deg" in row) != (off_axis or skew)
                or ("tilt_azimuth_deg" in row) != skew):
            raise ValueError("Missing or unexpected release bearing")
        key = tuple(row.get(f, 0) if f == "azimuth_deg" else row[f] for f in FIELDS)
        if skew:
            key = (*key[:-1], row["tilt_azimuth_deg"], key[-1])
        radial = key[0]
        if (key in result or key not in expected or row["variant"] != variants[radial]
                or abs(row["diameter_mm"] - 3 - .002*radial) > 4e-6
                or row["surface"] != ("land" if key[1] == 5000 else "wall")
                or not consistent_outcome(row)
                or not all(math.isfinite(row[name]) for name in READINGS[1:])
                or any(row[name] < 0 for name in READINGS[2:])
                or row["tangential_normal_peak_N"] > row["normal_peak_N"] + 1e-7):
            raise ValueError(f"Unmatched or invalid trial {key}")
        result[key] = row
    if result.keys() != expected:
        raise ValueError("Incomplete M3 entry matrix")
    return result


def inventory(rows):
    return {"count": len(rows), "outcomes": dict(Counter(r["status"] for r in rows)),
                "excess": sum(r["energy_excess_uJ"] > 0 for r in rows),
                "seams": sum(r["tangential_normal_peak_N"] > .001 for r in rows),
                "maxima": {k: max(r[k] for r in rows) for k in READINGS[2:]}}


def paired(datasets, bores=None):
    """Carry summaries from the evidence files into the view without re-scoring tasks."""
    extra = bool(set(datasets).intersection(SKEW))
    if set(datasets) != set(FILES + (SKEW if extra else ())):
        raise ValueError("Expected complete pairs of entry sweeps")
    if bores is not None:
        base = datasets["axial-original"]
        if (bores["seed"] != base["fixture_seed"]
                or any(r["state"] != base["initial_sha256"] for r in bores["records"])):
            raise ValueError("Different fixture reset for wrist images and release bench")
    groups = []
    shared = None
    digests = set()
    for label in (("axial", "azimuth", "skew") if extra else ("axial", "azimuth")):
        sides = []
        for suffix in ("original", "revised"):
            data = datasets[f"{label}-{suffix}"]
            current = index(data, revised=suffix == "revised", off_axis=label == "azimuth", skew=label == "skew")
            snapshot = {k: v for k, v in data.items()
                        if k not in ("schema", "orientation", "extension_um", "rows", "trace_sha256",
                                     "contacts", "sampling_seed")}
            snapshot["contacts"] = {k: v for k, v in data["contacts"].items() if k != "wall0"}
            snapshot["wall"] = {k: v for k, v in data["contacts"]["wall0"].items() if k != "solimp"}
            if shared is not None and shared != snapshot:
                raise ValueError("Mismatched M3 entry conditions")
            shared = snapshot
            for value in data["trace_sha256"].values():
                if value in digests:
                    raise ValueError("Reused M3 entry data")
                digests.add(value)
            sides.append(current)
        rows = []
        for key, previous in sides[0].items():
            after = sides[1][key]
            old, new = previous["prediction_mm"], after["prediction_mm"]
            if (old is None) != (new is None) or old is not None and not math.isclose(old, new, abs_tol=1e-5):
                raise ValueError(f"First-contact geometry changed for {key}")
            # The first two studies use signed tilt about the offset bearing.
            coords = (*key[:-1], None, key[-1]) if extra and label != "skew" else key
            rows.append([*coords, *[previous[k] for k in READINGS], *[after[k] for k in READINGS]])
        groups.append({"orientation": label, "before": inventory(sides[0].values()),
                           "after": inventory(sides[1].values()), "rows": rows})
    fields = (*FIELDS[:-1], "tilt_azimuth_deg", FIELDS[-1]) if extra else FIELDS
    return {"fields": [*fields, *["before_"+k for k in READINGS], *["after_"+k for k in READINGS]],
                "groups": groups}


def include(root, sources, row):
    """Bundle the per-run readings, not local solver caches."""
    originals = {}
    names = FILES if len(sources) == len(FILES) else FILES + SKEW
    for name, source in zip(names, sources, strict=True):
        path = Path(source)
        if path.is_dir():
            path /= "guide-entry.json"
        originals[name] = path.read_bytes()
    data = paired({k: json.loads(v) for k, v in originals.items()}, row.get("bores"))
    folder = root/"guide"
    folder.mkdir(exist_ok=True)
    paths = []
    for name, content in originals.items():
        dest = folder/(name+".json")
        dest.write_bytes(content)
        paths.append(dest)
    row["entry"] = data
    return paths


def check(files, row):
    names = FILES + SKEW if any(g["orientation"] == "skew" for g in row["entry"]["groups"]) else FILES
    datasets = {name: files.json(f"guide/{name}.json") for name in names}
    if row["id"] != "04" or row["entry"] != paired(datasets, row.get("bores")):
        raise ValueError("Different entry measurements in review")
