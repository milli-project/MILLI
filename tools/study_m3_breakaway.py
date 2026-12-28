"""Compare M3 breakaway grips from matched archived handoffs, with free screw and key.

The initial counterclockwise stroke is an isolated mechanics test. No outcome
here is substituted for a full unbroken undo, nor is a prefix labelled a pass.
"""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim
from tools.m3_loads import fingerprint


def segment(trial):
    """Extract only the common insertion and first counterclockwise stroke."""
    from fastener.baseline import plan

    initial, smooth, stages = plan(trial, "undo", "smooth")
    reset, relieved, other = plan(trial, "undo", "relieved")
    np.testing.assert_array_equal(reset, initial)
    if stages != other:
        raise ValueError("Relief changed the timing")
    ((start, stop),) = ((a, b) for stage, a, b in stages if stage == "turn_0")
    np.testing.assert_array_equal(smooth[:, :6], relieved[:, :6])
    np.testing.assert_array_equal(smooth[:start], relieved[:start])
    np.testing.assert_array_equal(smooth[stop:], relieved[stop:])
    return (
        initial,
        smooth[:start],
        {"smooth": smooth[start:stop], "relieved": relieved[start:stop]},
    )


def measure(rows, block):
    """Post-integration finger velocity and pre-integration contact readings."""
    from fastener.grade import intervals

    if (
        len(rows) < 2
        or not np.isfinite(rows).all()
        or rows[:, 19].any()
        or rows.shape[1] != 64
        or len(rows) % block
    ):
        raise ValueError("Invalid M3 trace")
    np.testing.assert_allclose(
        rows[:, 0], np.arange(len(rows)) * 0.001 / block, rtol=0.0, atol=1e-8
    )
    depth = rows[:, [38, 39]]
    peak, side = np.unravel_index(np.argmax(depth), depth.shape)
    over = depth.max(axis=1) >= 100.0
    return {
        "jaw_peak_um": depth.max(axis=0).tolist(),
        "peak_finger": 1 + int(side),
        "peak_step": int(peak),
        "over_limit_ms": float(over.sum() / block),
        "over_limit_intervals": len(intervals(over)),
        "key_grip_min_N": rows[:, 10:12].min(axis=0).tolist(),
        "key_grip_at_peak_N": rows[peak, 10:12].tolist(),
        "key_tilt_at_peak_deg": float(rows[peak, 5]),
        "min_depth_in_socket_mm": float(rows[:, 3].min()),
        "peak_socket_overlap_um": float(rows[:, 40:42].max()),
        "screw_turns_ccw": float(rows[0, 2] - rows[-1, 2]),
        "axial_motion_um": float((rows[0, 1] - rows[-1, 1]) * 1000),
        "peak_speed_ratio": float(rows[:, 62].max()),
        "peak_effort_ratio": float(rows[:, 63].max()),
        "substeps": len(rows),
        "witness_sha256": fingerprint(rows),
    }


def experiment(folder, trial, factor):
    from fastener.sensing import Native, load, model, state

    m, d = model(trial)
    initial, entry, commands = segment(trial)
    m.opt.timestep /= factor
    block = round(0.001 / m.opt.timestep)
    if not np.isclose(block * m.opt.timestep, 0.001, atol=1e-12, rtol=0):
        raise ValueError("Physical step must divide the control clock")
    observer = Native(m)

    def integrate(x, actions):
        mj.mj_resetData(m, d)
        load(d, x)
        observer.reset(d)
        np.testing.assert_array_equal(x, state(d))
        rows = np.empty((len(actions) * block, observer.width))
        for j, target in enumerate(actions):
            d.ctrl[:] = target
            observer.measure(d, rows[j * block : (j + 1) * block])
        return rows, state(d)

    approach, checkpoint = integrate(initial, entry)
    measure(approach, block)
    report = {
        "trial": trial,
        "step_us": m.opt.timestep * 1e6,
        "block": block,
        "mujoco": mj.__version__,
        "initial_sha256": fingerprint(initial),
        "approach_sha256": fingerprint(approach),
        "start_ms": len(entry),
        "checkpoint_sha256": fingerprint(checkpoint),
        "duration_ms": len(commands["smooth"]),
        "variants": {},
    }
    traces = {"initial": initial, "approach": approach, "checkpoint": checkpoint}
    for name, actions in commands.items():
        rows, end = integrate(checkpoint, actions)
        record = measure(rows, block)
        record.update(end_sha256=fingerprint(end), motor_sha256=fingerprint(actions))
        report["variants"][name] = record
        traces[name] = rows
        traces[name + "_end"] = end
    folder.mkdir(exist_ok=False, parents=True)
    np.savez_compressed(folder / "replay.npz", **traces)
    (folder / "summary.json").write_text(
        json.dumps(report, allow_nan=False, indent=2) + "\n"
    )
    return report


def verify(folder):
    """Bind the saved windows to the installed targets and handoff."""
    report = json.loads((folder / "summary.json").read_bytes())
    block = report["block"]
    if block not in (8, 16, 32) or report["step_us"] * block != 1000.0:
        raise ValueError("Unsupported integration step")
    x, entry, commands = segment(report["trial"])
    with np.load(folder / "replay.npz", allow_pickle=False) as data:
        np.testing.assert_array_equal(data["initial"], x)
        if (
            report["initial_sha256"] != fingerprint(x)
            or report["start_ms"] != len(entry)
            or set(report["variants"]) != set(commands)
            or report["duration_ms"] != len(commands["smooth"])
        ):
            raise ValueError("Changed initial condition, variant, or time range")
        for name, actions in (("approach", entry), *commands.items()):
            rows = data[name]
            if rows.shape != (len(actions) * block, 64):
                raise ValueError("Missing contact readings")
            reading = measure(rows, block)
            if name == "approach":
                start, end = x, data["checkpoint"]
                if (
                    reading["witness_sha256"] != report["approach_sha256"]
                    or fingerprint(end) != report["checkpoint_sha256"]
                ):
                    raise ValueError("Changed approach")
            else:
                start, end = data["checkpoint"], data[name + "_end"]
                reading.update(
                    end_sha256=fingerprint(end), motor_sha256=fingerprint(actions)
                )
                if reading != report["variants"][name]:
                    raise ValueError(
                        "Changed contact readings, commands, or terminal state"
                    )
            np.testing.assert_array_equal(end[43:51], actions[-1])
            np.testing.assert_allclose(
                end[0] - start[0], len(actions) * 0.001, rtol=0.0, atol=1e-8
            )
            np.testing.assert_allclose(
                rows[0, 61], start[7:9].sum(), rtol=0.0, atol=1e-5
            )
            np.testing.assert_allclose(
                rows[-1, 61], end[7:9].sum(), rtol=0.0, atol=1e-15
            )
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--trial", type=int, choices=(0, 2, 3, 4), default=0)
    parser.add_argument("--factor", type=int, choices=(1, 2, 4), default=1)
    parser.add_argument(
        "--verify",
        action="store_true",
        help="Recompute measurements from existing files",
    )
    args = parser.parse_args()
    out = args.out.resolve()
    if out.exists() and not args.verify:
        parser.error("Choose a new output directory")
    with milli_sim.session():
        if not args.verify:
            experiment(out, args.trial, args.factor)
        result = verify(out)
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
