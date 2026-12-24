"""Exercise the public API with measured commands. No direct access to the trial object."""

from pathlib import Path
import argparse
import numpy as np
from PIL import Image
from .session import Session
from .assurance import read, same, ensure
from .benchtest import dump


def execute(source, out):
    ep = read(source / "episode.json")
    key = ep["key"]
    targets = {n["tick"]: n for n in ep["captures"]}
    with np.load(source / "episode.npz") as f:
        actions = f["actions"]
        feedback = f["feedback"]
        aux = f["instrument"]
    checked = 0
    with Session(key, out, seed=ep["seed"], variant=ep["variant"]) as policy:
        goal = policy.instruction
        ensure(
            set(goal["layout"]).isdisjoint({"phase", "start_mm", "mount_q_deg", "start"}),
            "private state",
        )
        n = len(actions)
        base = policy.observe()
        keys = tuple(k for k in base if k not in ("grams", "tick"))
        base["q"].fill(99.0)
        ensure(abs(policy.observe()["q"][0]) < 9.0, "aliasing")
        for bad in (np.zeros(1), np.full(actions.shape[1], np.nan), policy.space.high + 1):
            try:
                policy.step(bad)
            except ValueError:
                pass
            else:
                raise AssertionError("accepted invalid command")
        same(policy.observe()["tick"], 0, "invalid flight time")
        while True:
            ob = policy.observe()
            t = ob["tick"]
            ensure(np.array_equal(np.concatenate([ob[k] for k in keys]), feedback[t]), "feedback")
            if t == n:
                break
            if key == "S05" and np.any(aux[t]):
                probes = policy.profile()
                for delta, pixels in zip([29, 87], probes):
                    with Image.open(source / targets[t + delta]["file"]) as image:
                        ensure(np.array_equal(pixels, np.array(image)), "exposure")
                    checked += 1
                same(policy.observe()["tick"], t + 116, "flip cycle")
            else:
                if t in targets:
                    cam = targets[t]["lens"]["name"]
                    pixels, lens = policy.image(cam)
                    same(lens["name"], cam, "lens")
                    same(pixels.shape, (480, 640, 3), "size")
                    same(policy.observe()["tick"], t, "exposure time")
                    checked += 1
                policy.step(actions[t])
        end = policy.finish()
        same(end["state"], ep["state_hash"], "state")
        same(end["success"], ep["evaluation"]["pass_task"], "verdict")
        same(checked, len(ep["captures"]), "measurements")
    for archive in ("episode.npz", "measure.npz", "dense.npz"):
        with np.load(out / archive) as a, np.load(source / archive) as b:
            same(a.files, b.files, "keys")
            for name in b.files:
                ensure(np.array_equal(a[name], b[name]), name)
    result = dict(
        key=key,
        ticks=len(actions),
        observations=checked,
        state=end["state"],
        command_dimension=actions.shape[1],
        invalid_commands_rejected=3,
        feedback_matches=True,
        exact=True,
        decision=True,
    )
    dump(out / "client.json", result)
    print(key, "external client verified", len(actions), checked, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("source", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    execute(a.source, a.out)
