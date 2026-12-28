"""Compare two archived Scientific campaigns without replaying an old model on current code.

Keep acquisition times, stations, instruments and robot identities separate.
Only compare pixels with matching sensor, tick, pose sequence and model.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from PIL import Image

from tools.scientific_frames import requested


def compare_rgb(first, second):
    if first.shape != second.shape or first.ndim != 3 or first.shape[-1] != 3:
        raise ValueError("Expected matched RGB captures")
    delta = np.abs(first.astype(np.int16) - second.astype(np.int16))
    return dict(shape=list(first.shape), changed_pixels=int(np.any(delta > 0, axis=-1).sum()),
                changed_channels=int(np.count_nonzero(delta)), peak=int(delta.max()),
                abs_sum=int(delta.sum()))


def unpack(report):
    value = json.loads(report.read_bytes())
    rows = {r["cell"]: r["cycles"] for r in value["rows"]}
    if not rows or len(rows) != len(value["rows"]):
        raise ValueError("Empty campaign or duplicate workcell")
    return rows, {k: value[k] for k in ("seed", "samples", "profile")}


def compare(first, second):
    runs = [unpack(files[0]) for files in (first, second)]
    (before, settings), (after, new) = runs
    if settings != new or before.keys() != after.keys():
        raise ValueError("Different campaigns or settings")
    counters = Counter()
    result = []
    for cell in sorted(before):
        a, b = before[cell], after[cell]
        for k in ("robot", "seed", "backend", "samples", "visual_profile"):
            if a[k] != b[k]:
                raise ValueError(f"{cell}: changed {k}")
        if any(item["status"] not in ("passed", "failed") for item in (a, b)):
            raise ValueError(f"{cell}: incomplete recording")
        if any(a["measurement"][k] != b["measurement"][k] for k in ("label", "unit", "upper_inclusive")):
            raise ValueError(f"{cell}: different units or criteria")
        same = {k: a[k] == b[k] for k in ("model", "reset", "actions", "states")}
        same["schedule"] = a["cameras"]["schedule"] == b["cameras"]["schedule"]
        comparable = all(same[k] for k in ("model", "reset", "states"))
        item = dict(cell=cell, same=same, old=a["measurement"]["value"], new=b["measurement"]["value"],
                    unit=a["measurement"]["unit"], status=[a["status"], b["status"]], images=[])
        snapshots = []
        for path, entry in ((first[1], a), (second[1], b)):
            archive = path/cell/entry["episode"]
            frames = list(requested(archive, entry, cell))
            snapshots.append({key: f for key, record, f in frames if record["rgb"]})
        if comparable:
            counters["matching_paths"] += 1
            left, right = snapshots
            for key in sorted(left.keys() & right.keys()):
                with Image.open(left[key]) as im, Image.open(right[key]) as other:
                    stats = compare_rgb(np.asarray(im), np.asarray(other))
                counters["paired_rgb"] += 1
                counters["changed_rgb"] += int(stats["peak"] != 0)
                counters["abs_sum"] += stats["abs_sum"]
                item["images"].append(dict(tick=key[0], lens=key[1], repeat=key[2], **stats))
        counters["skipped_rgb_before"] += len(snapshots[0]) - len(item["images"])
        counters["skipped_rgb_after"] += len(snapshots[1]) - len(item["images"])
        result.append(item)
    return dict(settings=settings, summary=dict(counters), cells=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    for k in ("before", "after"):
        parser.add_argument("--"+k, nargs=2, metavar=("AUDIT", "EPISODES"), required=True, type=Path)
    args = parser.parse_args()
    data = compare(args.before, args.after)
    with args.out.open("x", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False, allow_nan=False)
        f.write("\n")
    print(data["summary"])


if __name__ == "__main__":
    main()
