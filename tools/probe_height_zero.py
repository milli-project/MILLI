"""S15 button-timing experiment. Change public joint commands only, never a measurement."""

import argparse
import json
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from engine.milli_scientific.workcells.cli import existing
from engine.milli_scientific.workcells.grading import blocks, load
from engine.milli_scientific.workcells.verification import digest
from milli_sim import environment
from tools.check_scientific_campaign import inspect, phases, require

# The interval below is specific to this seed-0 reference command stream.
SOURCE_ACTIONS = "fbabdbd3ff35a0ff57359228a31dc953d6136b9a3209f959796d090c4fa5ee09"
DELAYS = {"original": 0, "short": 641, "edge": 640, "long": 639}


def shift_press(actions, delay):
    """Shift the arm's descent, retaining the gripper release at its original time."""
    require(actions.shape == (2353, 8) and 0 <= delay <= 641, "unsupported input")
    # A control tick comprises forty 0.5 ms physics intervals. Interpolation
    # changes the joint targets at 50 Hz, never the command or solver frequency.
    phase = delay / 40
    ticks = np.arange(498, 551)
    lower = np.maximum(497, ticks - int(phase))
    arm = actions[lower, :7]
    previous = actions[np.maximum(497, lower - 1), :7]
    result = actions.copy()
    result[ticks, :7] = arm + (phase - int(phase)) * (previous - arm)
    return result


def observations(trace):
    """Count elapsed stamp intervals and integrated samples separately."""
    require(np.all(trace.dt_ns == 500_000), "requires a 2 kHz recording")

    def col(name):
        return trace.samples[:, trace.index[name]]

    pressed = (col("zeroA") > 0.81) & (col("zeroB") > 0.81) & (col("up") > 0.05) & (col("down") > 0.05)
    spans = blocks(pressed)
    require(bool(spans), "did not reach the buttons")
    a, b = max(spans, key=lambda pair: pair[1] - pair[0])
    returned = (
        (col("land15") > 0.07)
        & (col("edge15") >= 0.30)
        & (col("deflection") > 0.045)
        & (abs(col("high") - 15.0) < 0.02)
        & (col("pads") == 0)
        & (abs(col("speed")) < 0.1)
    )
    seats = blocks(returned)
    require(seats and seats[-1][1] == len(returned), "missing final seating")
    return {
        "first_index": a,
        "exclusive_end": b,
        "pressed_samples": b - a,
        "integrated_ms": (b - a) * 0.5,
        "first_to_last_ms": (b - a - 1) * 0.5,
        "other_pressed_runs": [j - i for i, j in spans if (i, j) != (a, b)],
        "last_seat_integrated_ms": (seats[-1][1] - seats[-1][0]) * 0.5,
    }


def run_case(actions, case, source, keep=None):
    commands = shift_press(actions, DELAYS[case])
    # Observe only proprioception and the public instrument at each tick.
    # Keep the engine's standard terminal checks and the complete 2 kHz trace.
    with (
        TemporaryDirectory(prefix="s15-") as tmp,
        environment(task_id="S15", command="joint", observation="proprio", hz=50, out=keep or tmp) as (
            _,
            env,
        ),
        redirect_stdout(StringIO()),
    ):
        env.reset(seed=0)
        require(env.specification()["random_layout"]["model_sha"] == source["model"], "model mismatch")
        first = None
        for tick, action in enumerate(commands, 1):
            _, _, ended, timed_out, _ = env.step(action)
            require(not ended and not timed_out, "unexpected episode boundary")
            display = env.instrument()["display"]
            if display["zeroed"] and first is None:
                first = tick
        result = env.finish()
        checks = existing(env.path)
        require(
            checks["recording"]["status"] == "verified" and checks["recording"]["calls"] == len(commands),
            "incomplete command ledger",
        )
        require(checks["action"] == digest(commands) == result["action_hash"], "command mismatch")
        require(
            checks["positions"] == result["state"] and checks["steps"] == len(commands) * 40,
            "state mismatch",
        )
        require(checks["evaluation"] == result["score"], "regrade mismatch")
        if case == "original":
            require(result["state"] == source["states"], "original dynamics changed")
        trace = load(env.path / "measure.npz")
        contact = observations(trace)
        b = contact["exclusive_end"]
        require(b < len(trace.samples), "press persisted to endpoint")
        after = {
            k: float(trace.samples[b, trace.index[k]])
            for k in ("zeroA", "zeroB", "up", "down", "dial_mm")
        }
    score = result["score"]
    return {
        "case": case,
        "delay_ms": DELAYS[case] * 0.5,
        "actions": result["action_hash"],
        "states": result["state"],
        "control_steps": len(commands),
        "physics_steps": result["ticks"],
        "timing_revision": score.get("timing_revision", "unversioned"),
        "contact": contact,
        "first_sample_after_press": after,
        "first_zeroed_tick": first,
        "zeroed": display["zeroed"],
        "relative_mm": display["relative_mm"],
        "reset_count": score["reset_count"],
        "zero_reference_mm": score["zero_reference_mm"],
        "returned_relative_mm": score["returned_relative_mm"],
        "last_seat_reported_ms": score["seated_ms"][-1] if len(score["seated_ms"]) == 3 else None,
        "hold_ms": score["hold_ms"],
        "step_error_mm": result["measurement"]["value"],
        "geometry": result["geometry"]["valid"],
        "mesh": result["mesh"]["valid"],
        "strict": result["strict"],
        "failures": score["failures"],
        "accepted_without_zero": result["strict"] and first is None,
    }


def baseline(root, backend):
    row = inspect(
        root, "S15", phases(root).get("S15"), backend=backend, seed=0, samples=12, profile="reference"
    )
    require(row["status"] == "passed", f"expected completed S15 reference: {row}")
    require(
        row["actions"] == SOURCE_ACTIONS,
        "unexpected S15 reference commands, timing intervention not applicable",
    )
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("native", type=Path, help="Native reference campaign root")
    parser.add_argument(
        "--cycles", type=Path, help="Optionally require a matching reference Cycles 12 spp run"
    )
    parser.add_argument("--cases", nargs="+", choices=DELAYS, default=list(DELAYS))
    parser.add_argument("--keep", type=Path, help="New directory to save independent trials")
    parser.add_argument("--out", type=Path, help="New JSON report (default stdout)")
    parser.add_argument(
        "--require-consistent", action="store_true", help="Fail on zero or terminal duration mismatch"
    )
    args = parser.parse_args()
    try:
        require(len(set(args.cases)) == len(args.cases), "duplicate cases")
        source = baseline(args.native, "mujoco")
        if args.cycles:
            paired = baseline(args.cycles, "cycles")
            require(
                all(source[k] == paired[k] for k in ("model", "reset", "states", "actions")),
                "different conditions",
            )
        if args.keep:
            args.keep.mkdir(parents=True, exist_ok=False)
        if args.out and args.out.exists():
            raise FileExistsError(args.out)
        with np.load(args.native / "S15" / source["episode"] / "episode.npz", allow_pickle=False) as data:
            actions = data["actions"]
        require(digest(actions) == SOURCE_ACTIONS, "changed baseline commands")
        rows = [
            run_case(actions, case, source, args.keep / case if args.keep else None)
            for case in args.cases
        ]
        report = {
            "model": source["model"],
            "source_actions": source["actions"],
            "source_states": source["states"],
            "paired_cycles": args.cycles is not None,
            "rows": rows,
        }
        text = json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
        if args.out:
            with args.out.open("x", encoding="utf-8") as f:
                f.write(text)
        else:
            print(text, end="")
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    if args.require_consistent and any(
        row["accepted_without_zero"]
        or (
            row["last_seat_reported_ms"] is not None
            and row["last_seat_reported_ms"] != row["contact"]["last_seat_integrated_ms"]
        )
        for row in rows
    ):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
