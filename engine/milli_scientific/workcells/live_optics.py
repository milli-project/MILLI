"""Calibrated Cycles snapshots of the expanded instruments during policy execution.

The renderer sees two poses (mounting, present) and the current device output.
The reset counter is stateful and therefore consumes a past-only prefix. No later
sample, controller request or scoring result is available to this process.
"""

import json
import subprocess
from copy import copy
from pathlib import Path
from tempfile import TemporaryDirectory
from hashlib import sha256
import numpy as np
import mujoco as mj

from engine.milli_robots.signals import plain
from .benchtest import dump
from .sensor import check_exposure
from .studio_ports import emit


def rows(trial, ids, root, lens):
    scene, m = trial.scene, trial.m
    last = len(trial.actions)
    ticks = list(range(last + 1)) if scene.key == "S15" else sorted({0, last})
    if scene.key == "S15":
        # Reading an earlier clock resets the instrument's zero latch. Its
        # timer and reference are scalar attributes, isolated by a shallow copy.
        scene = copy(scene)
    world = []
    observed = {}
    ports = getattr(scene, "ports", ())
    panels = {k: [] for k in ports}
    digest = sha256()
    # Reconstruct an earlier pose in temporary MjData. The policy state remains live.
    scratch = mj.MjData(m)
    for t in ticks:
        if t == last:
            d = trial.d
        else:
            d = scratch
            d.qpos[:] = trial.states[t]
            d.qvel[:] = trial.samples[t]
            d.ctrl[:] = trial.ctrls[t]
            d.time = trial.d.time - (last - t) / trial.hz
            mj.mj_forward(m, d)
        pose = np.column_stack((d.geom_xpos[ids] * 1000.0, d.geom_xmat[ids]))
        digest.update(pose.tobytes())
        world.append(pose)
        observed[t] = dict(cameras=trial.rig.poses(d), data=scene.read(m, d))
        for name in ports:
            panels[name].append(scene.expose(m, d, name))
    signature = digest.hexdigest()
    chosen = next(x for x in observed[last]["cameras"] if x["name"] == lens["name"])
    if plain(chosen) != plain(lens):
        raise RuntimeError("live sensor registration changed")
    np.savez(root / "poses.npz", tick=ticks, geom=ids, world=np.stack(world))
    dump(
        root / "frames.json",
        dict(
            key=scene.key,
            robot=scene.robot,
            layout=scene.layout,
            events={"standby-0": 0, "present": last},
            observations=observed,
            state=signature,
            hz=trial.hz,
            **getattr(trial, "studio_appearance", {}),
        ),
    )
    if panels:
        target = root / "ports"
        target.mkdir()
        frame = [None] * (last + 1)
        for i, t in enumerate(ticks):
            frame[t] = i
        for name, packets in panels.items():
            raw, meta = zip(*packets, strict=True)
            emit(target, name, signature, frame, list(raw), list(meta))
    return dict(poses_sha256=signature, retained=len(ticks), latest=last)


def snapshots(trial, ids, store, samples, python, environment):
    """Use a fresh Cycles process per exposure so animated displays cannot go stale."""

    def acquire(lens, label):
        tick = len(trial.actions)
        name = lens["name"]
        stem = f"{tick:05d}-{name}-{label}"
        if Path(stem).name != stem:
            raise ValueError("invalid observation label")
        with TemporaryDirectory(dir=store, prefix="current-") as temp:
            src = Path(temp)
            for p in ("geometry.json", "meshes.npz"):
                (src / p).hardlink_to(store / p)
            receipt = rows(trial, ids, src, lens)
            event = f"{name}={tick}"
            with (store / "studio.log").open("ab") as log:
                proc = subprocess.run(
                    [
                        python,
                        "-u",
                        "-m",
                        "studio.observer",
                        str(src),
                        str(src),
                        str(samples),
                        "--events",
                        event,
                    ],
                    env=environment,
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )
            if proc.returncode:
                raise RuntimeError(f"Cycles failed to expose {stem}. See {store}/studio.log")
            png = src / (event + ".png")
            exposure = json.loads((src / (event + ".json")).read_text())
            pixels = check_exposure(
                exposure, png, tick, lens, samples, getattr(trial, "studio_appearance", {})
            )
            png.replace(store / (stem + ".png"))
            dump(store / (stem + ".json"), dict(exposure, source=receipt))
            return pixels

    return acquire
