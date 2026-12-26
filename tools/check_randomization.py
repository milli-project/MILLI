"""Replay every editable template and compare native physics with visuals on and off.

Run from the checkout with python -m tools.check_randomization. The native
probe performs two hold commands. It checks equivalence, not task success.
"""
import argparse
import gc
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from milli_sim import ROOT, Scene, environment

PRESETS = ROOT / "configs/randomization"


def check_editor(path):
    preset = "precision" if path.stem in {"slide", "gauge", "m2", "piston"} else "default"
    config = PRESETS / (preset + ".yaml")
    scene = Scene.load(path)
    original = scene.instances
    record = scene.randomize(config)
    assert scene.randomize(config) == record
    assert scene.instances[0] == original[0] and scene.data.time == 0
    with TemporaryDirectory() as folder:
        saved = Path(folder) / "scene.json"
        scene.save(saved)
        restored = Scene.load(saved)
        restored.compile()
        np.testing.assert_array_equal(restored.data.qpos, scene.data.qpos)
        assert restored.randomization == record and restored.instances == scene.instances
        restored.step()
        assert not restored.data.warning.number.any()
    changed = scene.instances != original
    scene.clear_randomization()
    assert scene.instances == original and scene.randomization is None
    print("editor", path.stem, preset, "attempt", record["attempt"],
          "moved" if changed else "unchanged", flush=True)


def native_trace(key, config):
    with environment(task_id=key, robot="ac", observation="proprio", command="joint",
                     horizon=2, randomization=config) as (_, env):
        from precisionbench.catalog import hold
        from precisionbench.core import fingerprint
        obs, _ = env.reset(seed=17)
        trace = [fingerprint(obs)]
        if config:
            assert env.randomization["native"]["seed"] == 17
            json.dumps(env.randomization, allow_nan=False)
        for _ in range(2):
            obs, reward, done, timeout, _ = env.step(hold(obs))
            trace.extend((fingerprint(obs), float(reward), done, timeout))
            if done or timeout:
                break
        trace.append(json.dumps(env.report(), sort_keys=True, allow_nan=False))
        return trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--group", choices=("editor", "native", "all"), default="all")
    group = parser.parse_args().group
    if group in ("editor", "all"):
        paths = sorted((ROOT / "scenes").glob("*/*.json"))
        for path in paths:
            check_editor(path)
            gc.collect()
        print(len(paths), "editable layouts verified", flush=True)
    if group in ("native", "all"):
        from milli_eval.protocol_v2 import catalog
        tasks = catalog()
        for task in tasks:
            reference = native_trace(task, None)
            actual = native_trace(task, PRESETS / "native.yaml")
            assert reference == actual, task
            print("native", task, "identical", flush=True)
            gc.collect()
        print(len(tasks), "native traces verified", flush=True)


if __name__ == "__main__":
    main()
