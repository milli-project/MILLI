"""Run a read-only inertia probe on a verified native joint history without rendering."""

from contextlib import redirect_stdout
from io import StringIO
from tempfile import TemporaryDirectory

import numpy as np

from engine.milli_robots.signals import plain
from engine.milli_scientific.workcells.cli import existing
from engine.milli_scientific.workcells.grading import load
from milli_sim import environment
from tools.check_scientific_campaign import require
from tools.scientific_force_replay import source


def matching_setup(expected, actual):
    """A compiled drawing can be shared by resets with different solver options."""
    if expected["compiled"] != actual["compiled"]:
        return False
    require(expected == plain(actual), "matching drawing but different reset or protocol")
    return True


def compare_intervals(original, replay):
    """A 50 Hz pose digest does not cover the individual 2 kHz integration intervals."""
    for name, keys in (
        ("dense.npz", ("q",)),
        ("measure.npz", ("names", "units", "dt_ns", "samples", "endpoint")),
    ):
        with (
            np.load(original / name, allow_pickle=False) as left,
            np.load(replay / name, allow_pickle=False) as right,
        ):
            for key in keys:
                require(np.array_equal(left[key], right[key]), f"changed {name}/{key}")


def inertia_l1(torque, acceleration):
    """Minimize sum |τ - Iα|. A zero acceleration adds a constant to this objective."""
    x, y = np.asarray(acceleration), np.asarray(torque)
    require(
        x.ndim == 1 and x.shape == y.shape and np.isfinite(x).all() and np.isfinite(y).all(),
        "force and acceleration channels",
    )
    use = x != 0
    require(use.any(), "zero acceleration throughout")
    slopes = y[use] / x[use]
    order = np.argsort(slopes)
    weights = np.cumsum(abs(x[use][order]))
    return float(slopes[order[np.searchsorted(weights, weights[-1] / 2)]])


def integrate(cell, path, observe, keep=None):
    """Capture one observation per 500 µs interval, never a zero-duration endpoint."""
    original, calls = source(path, cell, "mujoco")
    require(calls and all(c["op"] == "step" for c in calls), "requires step-only history")
    if keep:
        keep.mkdir(parents=True)
    with (
        TemporaryDirectory() as temp,
        environment(
            task_id=cell, command="joint", observation="proprio", hz=50, out=keep or temp
        ) as (_, env),
        redirect_stdout(StringIO()),
    ):
        env.reset(seed=0)
        trial = env._trial
        same_setup = matching_setup(original["identity"], trial.identity)
        probe = observe(trial.m)
        sample = trial.audit.callback
        data = []

        def monitor(m, d):
            sample(m, d)
            require(trial.audit.steps == len(data), "unexpected refinement or skipped interval")
            data.append(probe(d))

        trial.audit.callback = monitor
        try:
            for call in calls:
                env.step(call["action"])
                require(env.idx == call["tick"], "command clock")
        finally:
            trial.audit.callback = sample
        report = env.finish()
        check = existing(env.path)
        trace = load(env.path / "measure.npz")
        require(check["recording"]["status"] == "verified", "verification")
        require(check["evaluation"] == report["score"], "offline grade changed")
        require(check["action"] == original["action_hash"], "different commands")
        require(
            len(data) == len(trace.dt_ns) == len(calls) * 40 == report["ticks"]
            and np.all(trace.dt_ns == 500_000),
            "physics clock",
        )
        model = original["identity"]["compiled"]
        states = original["state_hash"]
        require(check["model"] == trial.identity["compiled"], "trial drawing changed")
        if same_setup:
            require(check["positions"] == states, "same model failed to reproduce")
            compare_intervals(path, env.path)
        return (
            {
                "source_model": model,
                "source_states": states,
                "model": check["model"],
                "states": check["positions"],
                "actions": check["action"],
                "steps": len(data),
                "strict": report["strict"],
                "score": report["score"],
            },
            trace,
            np.asarray(data),
        )
