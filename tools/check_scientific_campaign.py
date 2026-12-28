"""Audit Scientific reference-controller campaigns without starting a renderer.

    bash milli python -m tools.check_scientific_campaign runs/continuous/lab-v2 \
        --native runs/continuous/quality/controllers --out runs/scientific-comparison.json

Requires the original episode directories, not a folder of exported pictures.
"""

import argparse
import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path

from engine.milli_scientific.workcells.cli import existing
from engine.milli_scientific.workcells.expanded import DESIGN
from engine.milli_scientific.workcells.registry import ROBOTS


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_bytes())


def phases(root):
    """A start without a terminal record means unconfirmed, even if files exist."""
    # Capture the directory inventory before reading the producer's journal.
    # A cell started while auditing another cell must wait for the next scan.
    found = {p.name.removesuffix(".log") for p in root.iterdir()}
    state = dict.fromkeys(ROBOTS.keys() - found, "not_run")
    timing = root / "timing"
    if not timing.exists():
        return state
    for line in timing.read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if len(parts) < 2 or parts[-2] not in ROBOTS or parts[-1] not in {"start", "complete", "failed"}:
            raise ValueError(f"unexpected timing entry in {timing}: {line!r}")
        state[parts[-2]] = parts[-1]
    return state


def runtime_failure(log):
    """Classify the terminal exception only. Keep an unclassified exit explicit."""
    # Read only the final diagnostics. Never parse the score printed by a runner.
    tail = ""
    if log.is_file():
        with log.open("rb") as f:
            f.seek(max(0, log.stat().st_size - 16384))
            tail = f.read().decode(errors="replace")
    matches = re.findall(
        r"^(?:[\w.]+(?:Error|Exception)|KeyboardInterrupt)(?:: .*)?$", tail, re.MULTILINE
    )
    if not matches:
        return None
    error = matches[-1]
    if error.startswith("NotImplementedError"):
        kind = "unsupported"
    elif "cycles" in error.lower() or "exposure does not match" in error.lower():
        kind = "renderer"
    elif "budget exhausted" in error.lower():
        kind = "horizon"
    elif re.search(
        r"contrast|occluded|unreadable|registration lost|no visible mark|outside camera",
        error,
        re.IGNORECASE,
    ):
        kind = "perception"
    else:
        kind = "runtime"
    return {
        "status": "unsupported" if kind == "unsupported" else "failed",
        "failure": kind,
        "detail": error[:300],
    }


def protocol(cell, ep, ledger, *, backend, seed, samples, profile):
    """Check the registered reference setup, not just the robot or scene label."""
    robot = ROBOTS[cell]
    task = "scientific/" + DESIGN[cell]["slug"]
    spec, interface = ledger["spec"], ledger["interface"]
    layout, proto = spec["random_layout"], spec["protocol"]
    require(
        ep["key"] == layout["registration"] == cell and ep["seed"] == layout["seed"] == seed,
        "wrong workcell or seed",
    )
    require(spec["task"] == interface["task_id"] == ledger["report"]["task"] == task, "wrong task")
    require(ep["identity"]["robot"] == spec["arm"] == interface["robot"] == robot, "wrong robot")
    require(
        ep.get("setup_options")
        == layout["setup_options"]
        == {"robot": robot, "spatial": seed != 0, "paired": False}
        and ep["setup_options"]["spatial"] is (seed != 0)
        and ep["setup_options"]["paired"] is False
        and layout["installation"] == ep["identity"]["layout"].get("installation")
        and ep["variant"] is None,
        "unexpected layout or variant",
    )
    if seed:
        mount = layout["installation"]
        require(mount and mount["robot"] == robot and mount["spatial"] is True and not mount["paired"],
                "missing sampled installation")
    require(
        proto["command"] == interface["action"] == "joint"
        and proto["observation"] == interface["profile"] == "proprio"
        and proto["hz"] == interface["hz"] == 50,
        "wrong command or observation protocol",
    )
    expected = "profiler" if cell == "S05" else backend
    require(ep["observation_backend"] == expected, "wrong observation backend")
    if expected == "cycles":
        # Offline archive comparisons only need the recorded camera summaries.
        from engine.milli_scientific.workcells.sensor import studio_appearance

        expected_profile = studio_appearance(cell, profile).get("visual_profile")
        require(ep.get("visual_profile") == expected_profile, "wrong Cycles profile")
        require(ep["samples"] == samples, "wrong Cycles sample budget")
    else:
        require("samples" not in ep and "visual_profile" not in ep, "unexpected Cycles metadata")


def camera_mode(cell, backend, mounted):
    """Use the actual sensor mix, including runs with no mounted RGB request."""
    if cell == "S05":
        require(not mounted, "unexpected RGB on electronic profiler")
        return "profiler"
    return backend + "_rgb" if mounted else "instrument_only"


def exposures(path, ep, audit, calls):
    """Count what the controller actually requested, independent of the backend flag."""
    rgb, devices, engines = Counter(), Counter(), set()
    schedule, receipts = [], []
    for frame, receipt in zip(ep["captures"], ep["capture_receipts"], strict=True):
        lens = frame["lens"]
        mounted = "K" in lens
        name = lens["name"]
        (rgb if mounted else devices)[name] += 1
        schedule.append([frame["tick"], name])
        if mounted:
            receipts.append(receipt)
        if mounted and ep["observation_backend"] == "cycles":
            raw = read((path / "optics" / frame["file"]).with_suffix(".json"))
            require(raw["engine"].startswith("Cycles "), "wrong renderer")
            engines.add(raw["engine"])
    require(schedule and schedule == sorted(schedule, key=lambda q: q[0]), "missing or unordered frames")
    require(len(engines) <= 1, "mixed renderer versions")
    require(
        audit["observations"]["frames"] == audit["recording"]["manual_frames"] == len(schedule)
        and audit["recording"]["manual_rerendered"] == sum(devices.values()),
        "exposure count",
    )
    if ep["key"] == "S05":
        # profile() lasts 116 controls with exposures at start + 29 and + 87.
        expected = [
            [event["tick"] - lead, name]
            for event in calls
            if event["op"] == "profile"
            for lead, name in ((87, "near_screen"), (29, "far_screen"))
        ]
        require(schedule == expected, "profiler exposure clocks")
    return {
        "mode": camera_mode(ep["key"], ep["observation_backend"], rgb),
        "rgb": dict(rgb),
        "instruments": dict(devices),
        "schedule": schedule,
        "rgb_sha256": receipts,
        "capture_receipts": ep["capture_receipts"],
        "engine": next(iter(engines), None),
        "max_projection_error_px": audit["observations"]["max_projection_error_px"],
    }


def verify(path, cell, **settings):
    ep = read(path / "episode.json")
    ledger = read(path / "engineering.json")
    protocol(cell, ep, ledger, **settings)
    # Existing engine audit reopens the model, checks all clocks and contacts,
    # converts public commands, verifies calibration and pixels, then regrades
    # the recorded 2 kHz trace. No integration or mounted RGB render is requested.
    audit = existing(path)
    recording = audit["recording"]
    require(
        recording["status"] == "verified"
        and recording["public_commands_verified"]
        and recording["automatic_frames"] == 0
        and recording["mode"] == "joint",
        "command ledger",
    )
    report = ledger["report"]
    steps = audit["steps"]
    require(
        report["finished"]
        and report["ticks"] == steps
        and steps > 0
        and steps % 40 == 0
        and report["dt"] == 0.0005
        and report["physics_hz"] == 2000
        and report["control_hz"] == report["mesh_hz"] == 50
        and math.isclose(ep["physics_s"], steps / 2000, rel_tol=0, abs_tol=1e-10)
        and math.isclose(report["elapsed_s"], steps / 2000, rel_tol=0, abs_tol=1e-10),
        "report clocks",
    )
    require(report["geometry"] == ep["geometry"] and report["mesh"] == ep["mesh"], "geometry ledger")
    measurement, score = audit["measurement"], audit["evaluation"]
    require(measurement == report["measurement"] and score == report["score"], "grade or measurement")
    passed = score["pass_task"] and measurement["within_bound"] is True
    require(
        report["strict"] is report["success"] is passed and report["task_complete"] is score["pass_task"],
        "engineering verdict",
    )
    result = {
        "status": "passed" if passed else "failed",
        "episode": path.name,
        "backend": ep["observation_backend"],
        "visual_profile": ep.get("visual_profile"),
        "samples": ep.get("samples"),
        "seed": ep["seed"],
        "robot": audit["robot"],
        "model": audit["model"],
        "installation": ep["identity"]["layout"].get("installation"),
        "reset": ep["identity"]["initial_sha256"],
        "engineering_sha256": ep["recording"]["engineering_sha256"],
        "actions": audit["action"],
        "states": audit["positions"],
        "state_hash": report["state"],
        "mesh_valid": report["mesh"]["valid"],
        "physical_steps": steps,
        "control_steps": steps // 40,
        "public_calls": recording["calls"],
        "seconds": ep["physics_s"],
        "cameras": exposures(path, ep, audit, ledger["public_calls"]),
        "measurement": measurement,
        "failures": score["failures"],
    }
    if not passed:
        result["failure"] = "task" if not score["pass_task"] else "measurement"
    return result


def inspect(root, cell, phase, **settings):
    """Avoid consuming a still-being-written episode or selecting the best of retries."""
    if phase == "start":
        return {"status": "pending"}
    if phase == "not_run":
        return {"status": "not_run"}
    target = root / cell
    log = root / (cell + ".log")
    folders = sorted(p for p in target.glob(cell + "-*") if p.is_dir())
    if len(folders) > 1:
        return {"status": "invalid", "failure": "ambiguous", "detail": "multiple episodes for this cell"}
    if not folders or not all((folders[0] / f).is_file() for f in ("episode.json", "engineering.json")):
        if phase == "complete":
            return {"status": "invalid", "failure": "missing_evidence"}
        error = runtime_failure(log)
        if error:
            return error
        if phase == "failed":
            return {"status": "failed", "failure": "process_exit"}
        if target.exists() or log.exists():
            return {"status": "incomplete", "failure": "no_terminal_record"}
        return {"status": "not_run"}
    try:
        row = verify(folders[0], cell, **settings)
        require(not (phase == "complete" and row["status"] != "passed"), "contradictory runner status")
        if phase == "failed" and row["status"] == "passed":
            row.update(runtime_failure(log) or {"status": "failed", "failure": "process_exit"})
        return row
    except Exception as exc:  # noqa: BLE001 - independent cells, nonzero exit on any invalid record
        # A broken packet is not a failed manipulation. Keep checking other cells.
        return {
            "status": "invalid",
            "failure": "evidence",
            "detail": f"{type(exc).__name__}: {exc}"[:300],
        }


def compare(cell, candidate, native):
    """No aggregate scores or cross-instrument deltas."""
    if not all(side.get("cameras", {}).get("schedule") for side in (candidate, native)):
        return {"status": "unavailable"}
    if any(candidate[k] != native[k] for k in ("robot", "seed", "model", "reset")):
        return {"status": "mismatch", "reason": "different initial conditions"}
    if candidate.get("installation") != native.get("installation"):
        return {"status": "mismatch", "reason": "different sampled mounts"}
    a, b = candidate["measurement"], native["measurement"]
    if any(a[k] != b[k] for k in ("field", "unit", "upper_inclusive")):
        return {"status": "mismatch", "reason": "different measurement"}
    if cell == "S05":
        return {"status": "unsupported", "reason": "electronic profiler"}
    modes = candidate["cameras"]["mode"], native["cameras"]["mode"]
    if modes == ("instrument_only", "instrument_only"):
        return {"status": "instrument_only"}
    if modes != ("cycles_rgb", "mujoco_rgb"):
        return {"status": "mismatch", "reason": "different sensor modalities"}
    pair = {
        "status": "paired",
        "same_joint_stream": candidate["actions"] == native["actions"],
        "same_positions": candidate["states"] == native["states"],
        "same_requests": candidate["cameras"]["schedule"] == native["cameras"]["schedule"],
    }
    if pair["same_positions"] and pair["same_requests"]:
        rgb = zip(candidate["cameras"]["rgb_sha256"], native["cameras"]["rgb_sha256"], strict=True)
        pair["different_rgb_frames"] = sum(x != y for x, y in rgb)
    if (
        candidate["status"] == native["status"] == "passed"
        and a["value"] is not None
        and b["value"] is not None
    ):
        pair.update(delta_cycles_minus_native=a["value"] - b["value"], unit=a["unit"])
    return pair


def summarize(rows, sides):
    """Rebuild totals from individual runs, keeping unverified attempts separate."""
    counts = {key: defaultdict(Counter) for key in sides}
    totals = {key: defaultdict(Counter) for key in sides}
    for row in rows:
        for key in counts:
            result = row[key]
            mode = result.get("cameras", {}).get("mode", "unverified")
            counts[key][mode][result["status"]] += 1
            if "cameras" in result:
                totals[key][mode].update(
                    control_steps=result["control_steps"],
                    physical_steps=result["physical_steps"],
                    rgb_frames=sum(result["cameras"]["rgb"].values()),
                    instrument_frames=sum(result["cameras"]["instruments"].values()),
                )
    return {"counts": counts, "totals": totals}


def campaign(cycles, native=None, *, cells=None, seed=0, samples=12, profile="reference"):
    if cells is None:
        cells = list(ROBOTS)
    require(
        cells and len(cells) == len(set(cells)) and set(cells) <= ROBOTS.keys(),
        "choose distinct registered cell IDs",
    )
    require(seed >= 0 and samples > 0, "choose a nonnegative seed and positive samples")
    require(profile in ("reference", "reference-r1", "realistic"), "unknown profile")
    roots = {"cycles": cycles}
    if native is not None:
        require(cycles.resolve() != native.resolve(), "choose separate Cycles and native roots")
        roots["native"] = native
    require(all(root.is_dir() for root in roots.values()), "campaign directory not found")
    phase = {key: phases(root) for key, root in roots.items()}
    rows = []
    for cell in cells:
        row = {"cell": cell, "name": DESIGN[cell]["name"]}
        for key, root in roots.items():
            result = inspect(
                root,
                cell,
                phase[key].get(cell),
                seed=seed,
                samples=samples,
                profile=profile,
                backend="cycles" if key == "cycles" else "mujoco",
            )
            row[key] = result
        if native is not None:
            row["comparison"] = compare(cell, row["cycles"], row["native"])
        rows.append(row)
    return {
        "seed": seed,
        "samples": samples,
        "profile": profile,
        **summarize(rows, roots),
        "rows": rows,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cycles", type=Path)
    parser.add_argument("--native", type=Path, help="Separate native reference campaign")
    parser.add_argument("--out", type=Path, help="New JSON file (default: stdout)")
    parser.add_argument("--cells", nargs="+", choices=ROBOTS)
    parser.add_argument(
        "--profile", choices=("realistic", "reference-r1", "reference"), default="reference"
    )
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--require-complete", action="store_true", help="Also reject unfinished cells")
    parser.add_argument(
        "--require-pass", action="store_true", help="Require all requested trials to pass"
    )
    args = parser.parse_args()
    try:
        data = campaign(
            args.cycles,
            args.native,
            cells=args.cells,
            seed=args.seed,
            samples=args.samples,
            profile=args.profile,
        )
        output = json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
        if args.out:
            with args.out.open("x", encoding="utf-8") as dest:
                dest.write(output)
            print(json.dumps(data["counts"], ensure_ascii=False))
        else:
            print(output, end="")
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    reject = {"invalid"}
    if args.require_complete or args.require_pass:
        reject.update(("not_run", "pending", "incomplete"))
    if args.require_pass:
        reject.update(("unsupported", "failed"))
    for row in data["rows"]:
        if any(row.get(key, {}).get("status") in reject for key in ("cycles", "native")):
            return 1
        if row.get("comparison", {}).get("status") == "mismatch":
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
