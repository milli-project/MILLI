"""Verify three Cycles passes and mechanical probes before publishing a local review."""
import argparse
import json
import math
import re
from collections import Counter
from pathlib import Path
from shutil import copyfile

import numpy as np
from PIL import Image

from milli_eval import domains, protocol_v2
from tools.realism import SOURCES, catalog, read, verify, web_link
from tools.realism_state import matched_reset

PASSES = ("realistic", "reference-r1", "reference")
VIEWS = (("realistic", "reference-r1"), ("reference-r1", "reference"), ("realistic", "reference"))
INSPECTIONS = {
    "shirt-button": ("Piper 种子 41 的额外检查位。左图先展边再穿扣，右图直接按压。未提供给控制器。",
                     "shirt-example.png", "shirt-press.png"),
    "10": ("左腕机载相机，抓持开盖后，种子 6，1200 × 900，8 spp。该补拍与上方重置帧时刻不同",
           "ffc-open-r1.png", "ffc-open-final.png"),
    "12": ("原装头部相机，1536 × 1152 渲染后截取端子排，4 spp", "din-r1.png", "din-final.png"),
    "S13": ("独立检查镜头，640 × 480，16 spp。未用于控制或评分", "s13-grip-v1.png", "s13-grip-v2.png"),
}


def task_index(rows):
    """Join every station with the registered protocols without copying scoring logic."""
    registry = domains.catalog(include_designs=True)
    seen = set()
    indexed = {}
    for row in rows:
        tasks = []
        science = row["domain"] == "scientific"
        for slug in row["tasks"]:
            key = "scientific/" + slug if science else slug
            source = registry.get(key)
            if (key in seen or not source or source["domain"] != row["domain"]
                    or (science and source["workcell"] != row["id"])):
                raise ValueError(f"Invalid or repeated task mapping {row['id']} / {key}")
            seen.add(key)
            task = dict(key=key, title=source["zh"], robots=source["robots"])
            if science:
                spec = source["spec"]
                task.update(protocol=source["score_protocol"], axes=spec["axes"],
                            primary=spec["primary"], success=spec["success"], reject=spec["reject"])
            else:
                task.update(protocol=protocol_v2.VERSION, axes=list(source["criteria"]),
                            rules=[dict(rule) for rule in source["rules"]])
            tasks.append(task)
        indexed[row["id"]] = tasks
    if seen != registry.keys():
        raise ValueError(f"Missing registered tasks: {registry.keys() - seen}")
    return indexed


def notes():
    """Use the same descriptions as the station reports, with four separate studies."""
    result = {
        "04": ["按支脚留孔，加宽底板，五盏灯固定在工装坐标系",
               "重建带凹槽的台面与 4.4 mm 方口，导向孔沿 64 个实际接触面展开，裁去台阶处重合的内牙端面",
               "待测衬套材料、螺纹摩擦与扭矩随深度的变化"],
        "10": ["局部照明固定在夹具名义位置", "按弹片位置重建触点，补齐翻盖轴颈与侧翼，防滑纹避开工具接触区",
               "欠插也可能接通全部触点，需对照插入深度和夹持力"],
        "keycap": ["按轴体和键盘外壳区分材料色层", "重建外壳拼缝、稳定器孔和回车键轮廓",
                   "偏心压装与卸载台架不能代替机器人的完整操作"],
        "S26": ["按开源打印秤区分盘面、中框和底壳，添加层纹", "降低盘面高光，重建砝码肩部与颈部的车削细节，保留黄铜顶冠",
                "实测载荷偏差和同机照明待核对"],
    }
    for domain in ("industrial", "everyday", "scientific"):
        for line in (SOURCES / (domain + ".zh-CN.md")).read_text(encoding="utf-8").splitlines():
            if not line.startswith("| "):
                continue
            fields = [s.strip() for s in line.strip("|").split("|")]
            if domain == "industrial" and re.match(r"^\d\d ", fields[0]):
                result[fields[0][:2]] = fields[2:4] + ["实物配合间隙和接触载荷待测"]
            elif domain == "everyday" and (match := re.search(r"`([a-z0-9-]+)`$", fields[0])):
                result[match[1]] = fields[1:3] + [
                    f"侧推 {fields[3].strip(chr(96))}，两种布局下最大位移差分别为 {fields[4]} mm"]
            elif domain == "scientific" and (match := re.match(r"^\[(S\d\d) ", fields[0])):
                result[match[1]] = fields[2:4] + ["待测" + fields[4]]
    return result


def photograph(path):
    with Image.open(path) as im:
        return np.asarray(im, dtype=np.int16)


def differences(folder, cameras):
    changes = {}
    for name in cameras:
        frames = {p: photograph(folder / p / (name + ".png")) for p in PASSES}
        changes[name] = []
        for a, b in VIEWS:
            delta = np.abs(frames[a] - frames[b]).max(axis=-1)
            changes[name].append([int(np.count_nonzero(delta)), int(np.count_nonzero(delta > 5))])
    return changes


def validate_mechanics(row, report, seed, offset=.0003):
    hz = 50 if row["domain"] == "scientific" else 20
    samples = report["samples"]
    if (report["key"] != row["key"] or report["seed"] != seed or report["hz"] != hz
            or report["strict"] is not False or report["fault"] or len(samples) != 4
            or not re.fullmatch("[0-9a-f]{64}", report["trace"])
            or report["command_offset_rad"] != offset or not 0 < offset < math.inf
            or not 0 < report["peak_joint_excursion_rad"] < math.inf
            or not all(math.isclose(s["time_s"] - samples[0]["time_s"], i / hz, abs_tol=1e-7)
                       and all(0 <= s[k] < math.inf for k in ("contacts", "peak_normal_N", "deepest_mm"))
                       for i, s in enumerate(samples))):
        raise ValueError(f"Invalid mechanical probe for {row['id']}")
    return dict(trace=report["trace"], hz=hz,
                max_depth_mm=max(s["deepest_mm"] for s in samples),
                max_normal_N=max(s["peak_normal_N"] for s in samples))


def station(root, row, args):
    cell = row["id"]
    folder = root if row["domain"] == "scientific" else root / row["domain"]
    frames = [verify(row, folder, p, args) for p in PASSES]
    first = frames[0]
    for meta in frames[1:]:
        for key in ("state_sha256", "lens", "robot", "seed"):
            if meta.get(key) != first.get(key):
                raise ValueError(f"Different {key} for {cell}")
    folder = folder / cell
    changes = differences(folder, first["cameras"])
    # Re-aiming lights can be below 5 levels once the image has converged.
    # Require distinct decoded frames for every pair and a visible end-to-end delta.
    if (not all(any(c[i][0] for c in changes.values()) for i in range(3))
            or not any(c[2][1] for c in changes.values())):
        raise ValueError(f"Unchanged image set for {cell}")
    report = read(root / "physics" / (cell + ".json"))
    motion = validate_mechanics(row, report, first["seed"], getattr(args, "offset", .0003))
    identity = matched_reset([*frames, report], required=getattr(args, "require_physical_reset", False))
    if identity:
        motion["physical_reset_sha256"] = identity
        motion["command_offset_rad"] = report["command_offset_rad"]
    scene = [s for s in row["sources"] if s["kind"] == "scene"]
    if not scene or not all(web_link(s["url"]) for s in row["sources"]):
        raise ValueError(f"Missing or invalid references for {cell}")
    out = dict(id=cell, domain=row["domain"], path=folder.relative_to(root).as_posix(),
               robot=first.get("robot", "ac"), key=row["key"],
               seed=first["seed"], state=first["state_sha256"], samples=first["samples"],
               threads=[m["threads"] for m in frames], hashes=[m["cameras"] for m in frames],
               changes=changes, motion=motion)
    if "lens" in first:
        out["max_projection_error_px"] = max(m["max_projection_error_px"] for m in frames)
    return out


def controller(root, cell, native=None):
    """Use the same model, initial state and trace regrade as a paired review."""
    if native is None:
        from tools.check_scientific_campaign import verify as verify_episode
        files = list((root / "controllers" / cell).glob("*/episode.json"))
        if len(files) != 1:
            raise ValueError(f"Expected one native episode for {cell}")
        native = verify_episode(files[0].parent, cell, backend="mujoco", seed=0,
                                samples=12, profile="reference")
    return dict(backend=native["backend"], seed=native["seed"], ticks=native["physical_steps"],
                frames=len(native["cameras"]["schedule"]), strict=native["status"] == "passed",
                mesh_valid=native["mesh_valid"], measurement=native["measurement"],
                state=native["state_hash"], actions=native["actions"], model=native["model"],
                reset=native["reset"], engineering_sha256=native["engineering_sha256"])


def attach_campaign(results, cycles, native, samples):
    from tools.check_scientific_campaign import campaign
    selected = {r["id"]: r for r in results if r["domain"] == "scientific"}
    if not selected:
        raise ValueError("A Scientific campaign requires at least one selected instrument")
    evidence = campaign(cycles, native, cells=list(selected), samples=samples)
    for pair in evidence["rows"]:
        cell = pair["cell"]
        if (pair["comparison"]["status"] in ("mismatch", "unavailable")
                or any(pair[k]["status"] not in ("passed", "failed")
                       or pair[k].get("robot") != selected[cell]["robot"]
                       or not pair[k].get("measurement") for k in ("native", "cycles"))):
            raise ValueError(f"Check the two sensor campaigns for {cell}")
        selected[cell]["campaign"] = pair
    return dict(counts=evidence["counts"], samples=samples, totals=evidence["totals"])


def build(root, args):
    rows = catalog()
    registry = task_index(rows)
    descriptions = notes()
    if {r["id"] for r in rows} != descriptions.keys():
        raise ValueError(f"Unmatched station notes: {descriptions.keys() ^ {r['id'] for r in rows}}")
    if args.cells:
        unknown = set(args.cells) - descriptions.keys()
        if unknown:
            raise ValueError(f"Unknown stations: {sorted(unknown)}")
        rows = [r for r in rows if r["id"] in args.cells]
    results = [station(root, r, args) for r in rows]
    if getattr(args, "visibility", None):
        from tools.check_workpiece_views import attach_views
        attach_views(results, args.visibility)
    tasks = [task for r in rows for task in registry[r["id"]]]
    stats = dict(cells=len(rows), tasks=len(tasks),
                 registered_pairs=sum(len(task["robots"]) for task in tasks),
                 domains=dict(Counter(r["domain"] for r in rows)),
                 frames=sum(len(c) for item in results for c in item["hashes"]),
                 references=sum(len(r["sources"]) for r in rows),
                 urls=len({s["url"] for r in rows for s in r["sources"]}),
                 max_depth_mm=max(r["motion"]["max_depth_mm"] for r in results),
                 max_projection_error_px=max(r.get("max_projection_error_px", 0) for r in results))
    data = dict(counts=stats, profiles=PASSES, comparison_pairs=VIEWS,
                changes_units=["pixels_any", "pixels_max_abs_rgb_gt_5"], rows=results)
    if getattr(args, "visibility_compare", None):
        from tools.check_workpiece_views import sensitivity
        data["resolution"] = sensitivity(results, args.visibility_compare)
    if getattr(args, "robot_sweeps", None):
        from tools.robot_sweep_report import attach_sweeps
        data["sweeps"] = attach_sweeps(registry, args.robot_sweeps)
    extras = []
    if getattr(args, "campaign", None):
        from tools.scientific_frames import attach_request_images
        data["campaign"] = attach_campaign(results, args.campaign, root/"controllers", args.campaign_samples)
        frame_counts, files = attach_request_images(root, results, args.campaign)
        data["campaign"]["exposures"] = frame_counts
        extras.extend(files)
    if getattr(args, "spatial", None):
        from tools.scientific_frames import attach_spatial
        if not getattr(args, "campaign", None):
            raise ValueError("--spatial requires the fixed reference --campaign")
        data["spatial"], files = attach_spatial(root, results, args.spatial, args.spatial_seed,
                                                 args.campaign_samples)
        extras.extend(files)
    if getattr(args, "exposure", None):
        from tools.scientific_exposure import attach_motion
        if not getattr(args, "campaign", None):
            raise ValueError("--exposure requires a paired --campaign")
        data["campaign"]["optical_motion"] = attach_motion(results, args.exposure,
                                                            root/"controllers", args.campaign)
    if args.controllers:
        for row in results:
            if row["domain"] == "scientific":
                native = row.get("campaign", {}).get("native")
                row["controller"] = controller(root, row["id"], native)
    report = root / "review.json"
    from tools.realism_extras import add_studies
    extras.extend(add_studies(root, results, args))
    if getattr(args, "shutter", None):
        from tools.shutter_report import include
        extras.extend(include(root, results, args.shutter))
    for item, row in zip(results, rows, strict=True):
        item.update(title=row["title"], notes=descriptions[item["id"]], sources=row["sources"],
                    tasks=registry[item["id"]])
        if item["id"] in INSPECTIONS:
            caption, *photos = INSPECTIONS[item["id"]]
            item["inspection"] = dict(caption=caption, photos=photos)
            if item["id"] == "shirt-button":
                item["inspection"]["titles"] = ["展边后穿扣", "直接按压"]
            for name in photos:
                with Image.open(SOURCES / name) as im:
                    im.verify()
                copyfile(SOURCES / name, root / name)
                extras.append(root / name)
    report.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    template = Path(__file__).with_name("realism_review.html").read_text(encoding="utf-8")
    encoded = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    html = root / "review.html"
    html.write_text(template.replace("/*DATA*/", encoded), encoding="utf-8")
    if args.archive:
        from tools.realism_archive import write
        files = [report, html, *extras]
        for item in results:
            files.append(root/"physics"/(item["id"]+".json"))
            for profile, cameras in zip(PASSES, item["hashes"], strict=True):
                for file in ["metadata.json", *(cam+".png" for cam in cameras)]:
                    files.append(root/item["path"]/profile/file)
        write(root, files)
    print(json.dumps(stats))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--width", type=int, default=384)
    p.add_argument("--samples", type=int, default=4)
    p.add_argument("--lab-samples", type=int, default=3)
    p.add_argument("--seed", type=int, default=4)
    p.add_argument("--cells", nargs="+", help="Optional subset of the survey, e.g. 12 remote S04")
    p.add_argument("--offset", type=float, default=.0003, help="Expected joint probe offset in radians")
    p.add_argument("--require-physical-reset", action="store_true",
                   help="Require identical mechanical reset digests in the three renders and the probe")
    p.add_argument("--archive", action="store_true")
    p.add_argument("--bores", type=Path, help="Show the five M3 guide widths at a fixed feed pose")
    p.add_argument("--entry", type=Path, nargs=4,
                   metavar=("BASE", "REVISED", "OFF_AXIS_BASE", "OFF_AXIS_REVISED"),
                   help="Compare M3 releases measured with realism entry")
    p.add_argument("--entry-skew", type=Path, nargs=2, metavar=("SKEW_BASE", "SKEW_REVISED"),
                   help="Extend --entry with the two independent tilt-bearing sweeps")
    p.add_argument("--m3", action="store_true", help="Include the M3 load dashboard under OUT/m3")
    p.add_argument("--opening", type=Path, help="Directory of validated furniture trials and camera/ frames")
    p.add_argument("--termination", type=Path, help="Directory containing wrist.json and its two RJ45 captures")
    p.add_argument("--fingerprint", type=Path, help="Bind an independent model audit to the reset of each workcell")
    p.add_argument("--controllers", action="store_true", help="Check the 30 native Scientific episodes")
    p.add_argument("--visibility", type=Path, help="Matched offline first-hit JSONL from check_workpiece_views")
    p.add_argument("--visibility-compare", type=Path, nargs="+",
                   help="Check other ray resolutions at exactly the same workcell resets")
    p.add_argument("--robot-sweeps", nargs="+", type=Path, help="Complete fixed-target control JSONL files")
    p.add_argument("--campaign", type=Path, help="Audit 50 Hz Cycles controls against the local controllers folder")
    p.add_argument("--shutter", type=Path, nargs="+", help="Bind S28 or S29 Cycles shutter studies")
    p.add_argument("--exposure", type=Path, help="Inspect 2 kHz optical motion at actual paired RGB requests")
    p.add_argument("--spatial", type=Path, help="Additional nonzero-seed native/ and cycles/ trials")
    p.add_argument("--spatial-seed", type=int, default=13)
    p.add_argument("--campaign-samples", type=int, default=12, help="Live campaign budget, separate from reset views")
    args = p.parse_args()
    build(args.out, args)


if __name__ == "__main__":
    main()
