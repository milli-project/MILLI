"""Reintegrate identical joint/proprio histories from two Scientific campaign archives."""

from contextlib import redirect_stdout
from io import StringIO
from tempfile import TemporaryDirectory

import numpy as np

from engine.milli_scientific.workcells.cli import existing
from engine.milli_scientific.workcells.grading import load
from engine.milli_scientific.workcells.verification import verify_pack
from milli_sim import environment
from tools.check_scientific_campaign import protocol, read, require


def source(path, cell, backend):
    ep = verify_pack(path)
    ledger = read(path / "engineering.json")
    protocol(cell, ep, ledger, backend=backend, seed=0, samples=12, profile="reference")
    return ep, ledger["public_calls"]


def replay(cell, native, cycles, keep, probe, op):
    """Call a read-only force probe once per integrated interval of the selected operation."""
    old, calls = source(native, cell, "mujoco")
    pair, other = source(cycles, cell, "cycles")
    for name in ("identity", "action_hash", "state_hash"):
        require(old[name] == pair[name], "different source " + name)
    require(calls == other, "different camera-backend commands")
    expected = ["challenge"] if op == "challenge" else []
    require([e["op"] for e in calls if e["op"] != "step"] == expected, "wrong load cycle")
    with (
        TemporaryDirectory() as tmp,
        environment(
            task_id=cell, command="joint", observation="proprio", hz=50, out=keep or tmp
        ) as (_, env),
        redirect_stdout(StringIO()),
    ):
        env.reset(seed=0)
        force_data = []
        trial = env._trial
        ticks = []
        sample = trial.audit.callback

        def record(m, d):
            sample(m, d)
            ticks.append(trial.audit.steps)
            force_data.append(probe(m, d))

        for call in calls:
            if call["op"] == op:
                trial.audit.callback = record
            try:
                if call["op"] == "step":
                    env.step(call["action"])
                else:
                    env.challenge()
            finally:
                trial.audit.callback = sample
            require(env.idx == call["tick"], "public clock changed")
        report = env.finish()
        audit = existing(env.path)
        require(
            audit["recording"]["status"] == "verified" and audit["evaluation"] == report["score"],
            "replay verification",
        )
        require(audit["action"] == old["action_hash"], "changed joint commands")
        trace = load(env.path / "measure.npz")
        require(
            np.all(trace.dt_ns == 500000) and ticks and np.all(np.diff(ticks) == 1),
            "integration clock",
        )
        same_model = audit["model"] == old["identity"]["compiled"]
        same_states = audit["positions"] == old["state_hash"]
        require(not same_model or same_states, "original model did not reproduce")
        return (
            {
                "source_model": old["identity"]["compiled"],
                "source_states": old["state_hash"],
                "model": audit["model"],
                "states": audit["positions"],
                "actions": audit["action"],
                "same_model": same_model,
                "same_states": same_states,
                "steps": report["ticks"],
                "strict": report["strict"],
                "score": report["score"],
            },
            trace,
            ticks,
            np.asarray(force_data),
        )
