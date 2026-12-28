"""Read the 29 non-S15 reference trials or replay S20/S24 without mounted cameras."""

import argparse
import json
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from engine.milli_scientific.workcells.cli import existing
from engine.milli_scientific.workcells.expanded import compensation
from engine.milli_scientific.workcells.grading import Evidence, blocks, load
from engine.milli_scientific.workcells.policy import control
from engine.milli_scientific.workcells.registry import ROBOTS
from engine.milli_scientific.workcells.verification import digest
from examples.scientific import LabPolicyPort
from milli_sim import environment
from tools.check_scientific_campaign import inspect, phases, read, require

CELLS = sorted(ROBOTS.keys() - {"S15"})


def terminal_ms(mask, dt):
    """Sum the contiguous suffix of integrated intervals. Check the guard separately."""
    require(len(mask) == len(dt) + 1, "missing terminal guard")
    if not mask[-1]:
        return 0.0
    start = len(dt)
    while start and mask[start - 1]:
        start -= 1
    return int(dt[start:].sum()) / 1e6


def reference(root, cell, phase):
    row = inspect(root, cell, phase, backend="mujoco", seed=0, samples=12, profile="reference")
    require(row["status"] == "passed", f"expected a verified native reference in {cell}: {row}")
    return root / cell / row["episode"], row


def special_window(cell, trace, grade):
    """S26, S28 and S29 use a point series, clear interval and free angle respectively."""
    if cell == "S26":
        require(len(grade["points"]) == 5, "five landings")
        windows = []
        for point in grade["points"]:
            elapsed = int(trace.dt_ns[point["stable"] : point["end"]].sum()) / 1e6
            require(elapsed == point["hold_ms"] and elapsed >= 400, "S26 hold duration")
            windows.append(elapsed)
        return {"landing_ms": windows}
    values = {name: trace.samples[:, i] for name, i in trace.index.items()}
    if cell == "S28":
        released = np.flatnonzero(values["force/bob"] > 1e-6)[-1]
        spans = [(a, b) for a, b in blocks(values["beam"] > 0.5) if a > released]
        require(len(spans) >= 4, "S28 beam passes")
        start = spans[3][1]
        stop = spans[4][0] if len(spans) > 4 else len(trace.dt_ns)
        elapsed = int(trace.dt_ns[start:stop].sum()) / 1e6
        require(elapsed == grade["clear_ms"] and elapsed >= 100, "S28 clear duration")
        return {"clear_ms": elapsed}
    require(cell == "S29", f"unclassified timing check {cell}")
    hands = np.flatnonzero((values["pads"] > 0) | (values["wrong"] > 0))
    theta = values["theta"][hands[-1] + 1 :]
    arc = abs(float(trace.endpoint[trace.index["theta"]] - theta[0]))
    require(arc == grade["free_degrees"] and arc >= 180, "S29 free angle")
    return {"free_degrees": arc}


def scope(trace, amp, settle_s):
    """Compare samples with the exact square wave on an integer-nanosecond clock."""
    require(trace.units["output"] == "V" and trace.units["cycle"] == "count", "S20 units")
    time_ns = round(settle_s * 1e9) + np.cumsum(trace.dt_ns, dtype=np.int64)
    count, phase_ns = np.divmod(time_ns, 1_000_000)
    require(np.array_equal(count, trace.samples[:, trace.index["cycle"]]), "S20 cycle counter")
    residual = trace.samples[:, trace.index["residual"]]
    expected = compensation.voltage(phase_ns / 1e6, amp, residual)
    actual = trace.samples[:, trace.index["output"]]
    error = abs(expected - actual)
    flipped = (actual > amp / 2) != (expected > amp / 2)
    return {
        "samples": len(count),
        "wrong_half_cycles": int(flipped.sum()),
        "wrong_voltage_samples": int(np.count_nonzero(error > 1e-8)),
        "max_error_V": float(error.max()),
        "inverted_spans": blocks(flipped),
    }


def onset(trace, tick):
    """Find continuous above-threshold motion already visible when the controller declared onset."""
    require(trace.units["relative"] == "mm/s", "S24 velocity units")
    stop = tick * 40
    require(0 < stop <= len(trace.dt_ns), "onset outside the trajectory")
    valid = trace.samples[:stop, trace.index["relative"]] >= 2.0
    bad = np.flatnonzero(~valid)
    start = int(bad[-1] + 1) if len(bad) else 0
    duration = int(trace.dt_ns[start:stop].sum()) / 1e6
    return {
        "tick": tick,
        "threshold_mm_s": 2,
        "valid_samples": stop - start,
        "continuous_ms": duration,
        "qualified_at_declaration": duration >= 50,
    }


def audit(root, cells):
    phase = phases(root)
    result = []
    original = Evidence.terminal
    for cell in cells:
        checks = []

        def record(evidence, mask, limit, *, cell=cell, checks=checks):
            passed, duration = original(evidence, mask, limit)
            independent = terminal_ms(mask, evidence.trace.dt_ns)
            require(
                duration == independent and bool(passed) == bool(mask[-1] and independent >= limit),
                f"{cell} terminal mismatch",
            )
            checks.append({"minimum_ms": limit, "duration_ms": duration})
            return passed, duration

        # This process only. Delegate to the original method without changing its return.
        with patch.object(Evidence, "terminal", record):
            path, source = reference(root, cell, phase.get(cell))
        row = {
            "cell": cell,
            "states": source["states"],
            "steps": source["physical_steps"],
            "terminal": checks,
        }
        if not checks or cell == "S20":
            trace = load(path / "measure.npz")
            ep = read(path / "episode.json")
            if not checks:
                row.update(special_window(cell, trace, ep["evaluation"]))
            if cell == "S20":
                row["waveform"] = scope(
                    trace,
                    ep["identity"]["layout"]["assembly"]["amplitude"],
                    compensation.Instrument.settle_seconds,
                )
        result.append(row)
    return result


def run(root, cell, keep=None):
    root = root.resolve()
    keep = keep.resolve() if keep else None
    path, source = reference(root, cell, phases(root).get(cell))
    with (
        TemporaryDirectory() as tmp,
        environment(task_id=cell, command="joint", observation="proprio", hz=50, out=keep or tmp) as (
            _,
            env,
        ),
        redirect_stdout(StringIO()),
    ):
        obs, _ = env.reset(seed=0)
        require(env.specification()["random_layout"]["model_sha"] == source["model"], "wrong model")
        if cell == "S20":
            with np.load(path / "episode.npz", allow_pickle=False) as z:
                actions = z["actions"]
            require(digest(actions) == source["actions"], "wrong source actions")
            for action in actions:
                env.step(action)
        else:
            # The S24 drive ignores the two documentary photos. Make an unexpected
            # request fail rather than providing invented camera pixels.
            port = LabPolicyPort(env, obs)
            visits = []

            def skip(cam):
                visits.append((env.idx, cam))

            port.image = skip
            log = control(port)
            require(visits == [(0, "head"), (env.idx, "head")], "unexpected S24 exposure")
            (event,) = (e for e in log["events"] if e["event"] == "onset")
        result = env.finish()
        audit = existing(env.path)
        require(
            audit["evaluation"] == result["score"] and audit["recording"]["status"] == "verified",
            "replay evidence",
        )
        trace = load(env.path / "measure.npz")
        row = {
            "cell": cell,
            "source_actions": source["actions"],
            "actions": result["action_hash"],
            "same_actions": source["actions"] == result["action_hash"],
            "states": result["state"],
            "same_positions": source["states"] == result["state"],
            "strict": result["strict"],
            "failures": result["score"]["failures"],
            "steps": result["ticks"],
            "measurement": result["measurement"],
        }
        if cell == "S20":
            require(row["same_actions"] and row["same_positions"], "changed S20 mechanics")
            amp = read(path / "episode.json")["identity"]["layout"]["assembly"]["amplitude"]
            row["waveform"] = scope(trace, amp, compensation.Instrument.settle_seconds)
        else:
            row["onset"] = onset(trace, event["tick"])
            row["onset"]["indicated_deg"] = event["angle"]
            row["onset"]["physical_onset_deg"] = result["score"]["angle_deg"]
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Native seed-0 reference campaign")
    parser.add_argument("--cells", choices=CELLS, nargs="+")
    parser.add_argument(
        "--replay", action="store_true", help="Reintegrate S20 and run the S24 controller"
    )
    parser.add_argument("--keep", type=Path, help="New directory for independent replay trials")
    parser.add_argument("--out", type=Path, help="New report, default stdout")
    parser.add_argument("--require-consistent", action="store_true")
    args = parser.parse_args()
    try:
        cells = args.cells or (["S20", "S24"] if args.replay else CELLS)
        require(len(set(cells)) == len(cells), "duplicate cell")
        if args.out and args.out.exists():
            raise FileExistsError(args.out)
        if args.replay:
            require(set(cells) <= {"S20", "S24"}, "replay supports S20 and S24")
            if args.keep:
                args.keep.mkdir(parents=True, exist_ok=False)
            rows = [run(args.root, c, args.keep / c if args.keep else None) for c in cells]
        else:
            require(args.keep is None, "--keep requires --replay")
            rows = audit(args.root, cells)
        text = json.dumps(rows, ensure_ascii=False, allow_nan=False, indent=2) + "\n"
        if args.out:
            with args.out.open("x") as f:
                f.write(text)
        else:
            print(text, end="")
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    return int(
        args.require_consistent
        and any(
            not row.get("strict", True)
            or row.get("waveform", {}).get("wrong_voltage_samples", 0)
            or not row.get("onset", {}).get("qualified_at_declaration", True)
            for row in rows
        )
    )


if __name__ == "__main__":
    raise SystemExit(main())
