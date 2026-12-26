"""Optional live, calibrated Cycles RGB for a feedback-controlled trial.

Geometry and pose packets travel one way. The only observation returned to a controller
is the acquired RGB array and the same camera calibration as the fast backend.
"""

import json
import os
import subprocess
from contextlib import contextmanager, ExitStack
from hashlib import sha256
from pathlib import Path
import numpy as np
from PIL import Image
from engine.milli_robots.signals import plain
from .core import HERE


def positions(d, ids):
    return np.concatenate([d.geom_xpos[ids] * 1000.0, d.geom_xmat[ids]], axis=1)


def readings(b):
    if b.scene.key == "S26":
        return {"weigh": float(-4.0e7 * b.d.sensor("instrument/jointpos/z").data[0] / 9.81)}
    if b.scene.key == "S05":
        raw = b.scene.read(b.m, b.d)
        return {k: raw[k] for k in ("captured", "near_y", "near_z", "far_y", "far_z", "end")}
    return {}


@contextmanager
def acquisition(b, path, samples):
    if not samples or b.scene.key == "S05":
        # S05 uses two physical flip screens and their calibrated electronic profilers.
        yield
        return
    from .frames import geometry
    from .benchtest import dump

    root = Path(path).resolve() / "optics"
    root.mkdir(exist_ok=True, parents=True)
    ids = list(geometry(b, root))
    current = positions(b.d, ids)
    np.savez_compressed(root / "poses.npz", tick=[0], geom=ids, world=current[None])
    dump(
        root / "frames.json",
        dict(
            key=b.scene.key,
            robot=b.scene.robot,
            layout=b.scene.layout,
            events={"standby-0": 0},
            observations={0: dict(cameras=b.rig.poses(b.d), data=readings(b))},
        ),
    )
    default_python = HERE.parents[1] / "optics/cpu/bin/python"
    windows_worker = os.name == "nt" and bool(os.environ.get("MILLI_RANDOMIZATION_FILE"))
    if windows_worker:
        from engine.runtime_paths import RGB_PYTHON
        default_python = RGB_PYTHON
    python = os.environ.get("MILLI_STUDIO_PYTHON", str(default_python))
    env = dict(os.environ)
    threads = env.get("THREADS", "4")
    env.update(PYTHONPATH=str(HERE), OMP_NUM_THREADS=threads, OPENIMAGEIO_THREADS=threads)
    if "MILLI_STUDIO_LIB" in env:
        env["LD_LIBRARY_PATH"] = env["MILLI_STUDIO_LIB"] + ":" + env.get("LD_LIBRARY_PATH", "")
    # Windows cannot pass the POSIX acknowledgement pipe to the worker.
    if windows_worker or b.scene.key not in {"S01", "S11", "S26"}:
        from .live_optics import snapshots

        b.acquire = snapshots(b, ids, root, samples, python, env)
        try:
            yield
        finally:
            del b.acquire
        return

    with ExitStack() as stack:
        log = stack.enter_context((root / "studio.log").open("wb"))
        reader, writer = os.pipe()
        ack = stack.enter_context(os.fdopen(reader, "r", encoding="utf8"))
        try:
            proc = subprocess.Popen(
                [
                    python,
                    "-u",
                    "-m",
                    "studio.observer",
                    str(root),
                    str(root),
                    str(samples),
                    "--ack",
                    str(writer),
                ],
                env=env,
                pass_fds=(writer,),
                stdin=subprocess.PIPE,
                stdout=log,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf8",
            )
        finally:
            os.close(writer)

        def capture(lens, label):
            tick = len(b.actions)
            stem = f"{tick:05d}-{lens['name']}-{label}"
            packet = dict(
                id=stem, tick=tick, lens=lens, readings=readings(b), transforms=positions(b.d, ids)
            )
            proc.stdin.write(json.dumps(plain(packet), allow_nan=False) + "\n")
            proc.stdin.flush()
            line = ack.readline()
            if not line:
                raise RuntimeError(f"Cycles did not expose {stem}, see {root}/studio.log")
            meta = json.loads(line)
            png = root / (stem + ".png")
            if meta["tick"] != tick or meta["sha256"] != sha256(png.read_bytes()).hexdigest():
                raise RuntimeError("incorrect exposure")
            with Image.open(png) as im:
                image = np.array(im.convert("RGB"))
            if image.shape != (480, 640, 3):
                raise RuntimeError("frame size")
            return image

        try:
            b.acquire = capture
            yield
        finally:
            del b.acquire
            proc.stdin.close()
            try:
                proc.wait(90)
            except subprocess.TimeoutExpired:
                proc.terminate()
                proc.wait(30)
                raise
        if proc.returncode:
            raise RuntimeError(f"Cycles exited with status {proc.returncode}")
