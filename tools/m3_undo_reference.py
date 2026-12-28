"""Play open-loop M3 loosening commands on a registered AC-One handoff.

The controller receives no state or outcome feedback. After each public step
the evaluator compares the actuator setpoint with the original 1 kHz command.
The public layout can move the empty feeder and tool holder.
"""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from milli_sim import environment, session
from tools.m3_loads import fingerprint, grip_record, raw


def public_actions(targets):
    """Six right-arm joints in radians and one full opening in metres."""
    if (
        targets.ndim != 2
        or targets.shape[1] != 8
        or not np.isfinite(targets).all()
        or not np.array_equal(targets[:, 6], targets[:, 7])
    ):
        raise ValueError("Expected two identical opposing AC-One finger targets")
    return np.column_stack((targets[:, :6], targets[:, 6] + targets[:, 7]))


def run(out, seed, variant, limit_ms=None):
    # Select the installed archive before the robot sees the scene.
    with session():
        from fastener.baseline import plan
        from precisionbench.fasten import FROZEN

        trial = FROZEN[seed % len(FROZEN)]
        x, targets, _ = plan(trial, "undo", variant)
    total = len(targets)
    if limit_ms is not None:
        if not 1 <= limit_ms <= total:
            raise ValueError("Invalid prefix length")
        targets = targets[:limit_ms]
    actions = public_actions(targets)
    with environment(
        task_id="m3-loosen",
        robot="ac",
        observation="proprio",
        command="joint",
        horizon=len(actions),
        hz=1000,
    ) as (_, env):
        from fastener.sensing import state

        api = env.interface()
        if (api.task_id, api.start, api.action, api.hz, api.horizon) != (
            "m3-loosen",
            "handoff",
            "joint",
            1000,
            len(actions),
        ):
            raise ValueError("Wrong AC-One interface or control clock")
        if (actions < env.action_space.low).any() or (
            actions > env.action_space.high
        ).any():
            raise ValueError("Out-of-range reference command")
        env.reset(seed=seed)
        bench = env.native
        np.testing.assert_array_equal(state(bench.a.d), x)
        out.mkdir(exist_ok=False, parents=True)
        header = {
            "task": api.task_id,
            "interface": api.version,
            "robot": api.robot,
            "seed": seed,
            "trial": trial,
            "hz": api.hz,
            "observation": api.profile,
            "variant": variant,
            "total_ms": total,
            "initial_sha256": fingerprint(x),
            "motor_sha256": fingerprint(targets),
            "action_sha256": fingerprint(actions),
            "empty_pockets_m": {
                k: bench.a.m.body(k).pos.tolist() for k in ("key_holder", "feed")
            },
        }
        (out / "setup.json").write_text(json.dumps(header, indent=2) + "\n")
        tic = time.monotonic()
        for j, action in enumerate(actions, start=1):
            _, reward, terminated, truncated, _ = env.step(action.copy())
            if not np.array_equal(bench.a.d.ctrl, targets[j - 1]):
                raise ValueError(f"Unexpected servo target at {j} ms")
            if j % 2000 == 0 or terminated or truncated:
                print(
                    j,
                    "/",
                    len(actions),
                    round(time.monotonic() - tic, 2),
                    "s",
                    flush=True,
                )
            if terminated or truncated:
                break
        report = env.report()
        trace = bench.raw[: bench.cursor]
        if len(trace) != report["ticks"]:
            raise ValueError("Witness clock mismatch")
        result = dict(
            **header,
            commands=j,
            terminated=terminated,
            truncated=truncated,
            complete=j == total and truncated and not terminated,
            last_reward=reward,
            raw_sha256=fingerprint(trace),
            grip=grip_record(trace, report["dt"]),
            public_report=report,
        )
        np.save(out / "substeps.npy", trace, allow_pickle=False)
        np.save(out / "actions.npy", actions, allow_pickle=False)
        (out / "report.json").write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n"
        )
        return result


def compare(native_path, public_path):
    """Require a complete replay and account for shifted empty stations."""
    with session():
        from precisionbench.core import hash_array
        from precisionbench.fasten import FROZEN

        meta, reference = raw(native_path)
    public = json.loads((public_path / "report.json").read_bytes())
    setup = json.loads((public_path / "setup.json").read_bytes())
    status = public["public_report"]
    if (
        any(public[k] != v for k, v in setup.items())
        or public["task"] != "m3-loosen"
        or public["interface"] != "milli.robot/1"
        or public["robot"] != "ac"
        or public["hz"] != 1000
        or public["observation"] != "proprio"
        or not public["complete"]
        or public["terminated"]
        or not public["truncated"]
        or FROZEN[public["seed"] % len(FROZEN)] != public["trial"]
        or public["trial"] != meta["trial"]
        or meta["mode"] != "undo"
        or public["initial_sha256"] != meta["reset_sha256"]
        or public["motor_sha256"] != meta["motor_sha256"]
        or public["variant"] != meta.get("variant", "base")
        or public["commands"] != public["total_ms"]
        or public["commands"] != meta["commands"]
        or status["fault"]
        or not status["conditional"]
        or status["prefix_steps"]
        or status["dt"] != meta["solver_dt_s"]
        or status["ticks"] != len(reference)
        or status["detail"] != meta["decision"]
        or status["strict"] != meta["decision"]["passed"]
        or public["last_reward"] != float(status["strict"])
    ):
        raise ValueError("Different protocol, run, or engineering decision")
    trace = np.load(public_path / "substeps.npy", mmap_mode="r", allow_pickle=False)
    if (
        trace.shape != reference.shape
        or trace.dtype != reference.dtype
        or fingerprint(trace) != public["raw_sha256"]
        or hash_array(trace) != status["integrator_trace"]
        or grip_record(trace, status["dt"]) != public["grip"]
    ):
        raise ValueError("Different public contact record")
    # Columns 27–28 measure the screw from the empty feed. Columns 30–32
    # measure the key from the empty rack. All other signals must coincide.
    differing = set()
    for start in range(0, len(trace), 8192):
        block = slice(start, start + 8192)
        changed = np.any(trace[block] != reference[block], axis=0)
        differing.update(np.flatnonzero(changed).tolist())
    if not differing <= {27, 28, 30, 31, 32}:
        raise ValueError(
            f"Unexpected physical differences in columns {sorted(differing)}"
        )
    with np.load(native_path / "intervals.npz", allow_pickle=False) as tape:
        actions = np.load(public_path / "actions.npy", allow_pickle=False)
        np.testing.assert_array_equal(public_actions(tape["commands"]), actions)
        if (
            fingerprint(actions) != public["action_sha256"]
            or hash_array(tape["final"]) != status["end_state"]
        ):
            raise ValueError("Changed public actions or terminal state")
        # The witness uses the pose before integrating each step.
        stamps = tape["sample_ms"][:-1] * meta["substeps"]
        poses = tape["states"][:-1]
        feed = np.array(public["empty_pockets_m"]["feed"])
        rack = np.array(public["empty_pockets_m"]["key_holder"])
        expected = (
            np.column_stack(
                (
                    np.linalg.norm(poses[:, 9:11] - feed[:2], axis=1),
                    feed[2] - poses[:, 11],
                    poses[:, 16:19] - rack,
                )
            )
            * 1000.0
        )
        np.testing.assert_allclose(
            trace[stamps][:, [27, 28, 30, 31, 32]], expected, rtol=0.0, atol=1e-9
        )
    return {
        "steps": len(trace),
        "checkpoint_count": len(stamps),
        "strict": status["strict"],
        "changed_columns": sorted(differing),
        "motor_sha256": meta["motor_sha256"],
        "public_sha256": public["raw_sha256"],
        "native_sha256": meta["raw_sha256"],
    }


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument(
        "--variant", choices=("base", "smooth", "relieved"), default="relieved"
    )
    p.add_argument("--limit-ms", type=int, help="Use a shorter diagnostic prefix")
    p.add_argument(
        "--compare",
        type=Path,
        metavar="NATIVE",
        help="Audit an existing public run against a complete native recording",
    )
    args = p.parse_args()
    if args.compare:
        print(
            json.dumps(
                compare(args.compare.resolve(), args.out.resolve()), allow_nan=False
            )
        )
        return
    result = run(args.out.resolve(), args.seed, args.variant, args.limit_ms)
    print(
        json.dumps(
            {
                "complete": result["complete"],
                "strict": result["public_report"]["strict"],
                "failures": result["public_report"]["detail"]["failed"],
            }
        )
    )


if __name__ == "__main__":
    main()
