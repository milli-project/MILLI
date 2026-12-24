"""Six-robot metrology fixture for commissioning, never a Scientific task score."""

import argparse
from pathlib import Path
import json

import numpy as np
from engine.milli_robots.rig import add
from engine.milli_scientific.evidence import Band, Window, Trace, assess
from engine.milli_scientific.monitor import Contact, Surface
from milli_eval.domains import scientific_robots
from milli_sim import session


class Reference:
    # A guided plunger under gravity. Substep contact is required independently
    # of the robot's pressure and of the appearance mesh.
    layout = dict(x_m=0.56, y_m=0.20, z_m=0.08)
    revision = "gravity-test-1"
    settle_seconds = 0.12
    contacts = (Contact("plunger", "anvil", 0.3, 3.0),)
    surfaces = (Surface("plunger_view", "anvil", 0.3),)
    units = {"travel": "mm"}

    def assemble(self, root):
        w = root.find("worldbody")
        loc = (self.layout["x_m"], self.layout["y_m"], self.layout["z_m"])
        add(w, "geom", name="anvil", type="box", pos=loc, size=(0.03, 0.03, 0.006))
        b = add(w, "body", name="gauge", pos=(*loc[:2], loc[2] + 0.018))
        add(b, "joint", name="travel", type="slide", axis="0 0 1", damping=0.8)
        add(
            b,
            "geom",
            name="plunger",
            type="box",
            size=(0.006, 0.006, 0.01),
            mass=0.04,
            solref=".002 1",
        )
        add(
            b,
            "geom",
            name="plunger_view",
            type="box",
            size=(0.006, 0.006, 0.01),
            mass=0,
            contype=0,
            conaffinity=0,
            group=2,
        )

    def bind(self, m, d, arms):
        self.addr = m.joint("travel").qposadr[0]

    def read(self, m, d):
        # Contacts and xposes are at the interval start. Do not mix them with end qpos.
        return dict(travel=1000 * (d.geom("plunger").xpos[2] - d.geom("anvil").xpos[2]))


def check(robot, out):
    from engine.milli_scientific.qualification import Bench

    bench = Bench(robot, Reference())
    action = np.concatenate([a.read(bench.d) for a in bench.arms])
    for _ in range(5):
        bench.step(action)
    windows = [
        Window(
            "plunger_test",
            "inspection",
            (
                Band("plunger|anvil.normal", "N", 0.30, 0.50),
                Band("travel", "mm", 15.7, 16.05),
            ),
            50_000_000,
        )
    ]
    verdict = bench.verdict(windows)
    if verdict["score"]["strict"] != "PASS":
        raise AssertionError(verdict)
    out.mkdir(parents=True, exist_ok=True)
    path = out / (robot + ".npz")
    bench.audit.trace().save(path)
    saved = Trace.read(path)
    again = assess(windows, saved, verdict["geometry"], verdict["physics_ns"])
    if verdict["score"] != again:
        raise AssertionError("offline and native scores disagree")
    # Full reset from the declared layout and commands, never inject a saved trajectory.
    replay = Bench(robot, Reference())
    for u in bench.actions:
        replay.step(u)
    if replay.verdict(windows) != verdict:
        raise AssertionError("nondeterministic qualification result")
    np.testing.assert_array_equal(replay.audit.trace().samples, saved.samples)
    np.testing.assert_array_equal(replay.audit.trace().endpoint, saved.endpoint)
    if saved.endpoint is None or saved.run_id != replay.audit.run_id:
        raise AssertionError("endpoint or rig identity unavailable")
    negative = [
        Window(
            "plunger_test",
            "inspection",
            (Band("travel", "mm", 12.0, 13.0),),
            50_000_000,
        )
    ]
    if (
        assess(negative, saved, verdict["geometry"], verdict["physics_ns"])["strict"]
        != "FAIL"
    ):
        raise AssertionError("wrong travel should be rejected")
    with (out / (robot + ".json")).open("x", encoding="utf8") as f:
        json.dump(verdict, f, ensure_ascii=False, indent=2, allow_nan=False)
    print(
        robot,
        "PASS",
        len(saved.dt_ns),
        "substeps, independent replay and negative control",
        flush=True,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    directory = args.output.resolve()
    with session():
        for robot in scientific_robots():
            check(robot, directory)
