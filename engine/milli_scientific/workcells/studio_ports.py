"""Capture the auxiliary *simulated* instrument channels from a saved episode.
Lossless 8-bit atlases for screen playback. No visual inference about depth or contact.
"""

from pathlib import Path
import argparse
from hashlib import sha256
from math import ceil, sqrt
import json
import numpy as np
import mujoco as mj
from PIL import Image
from .skin import reopen
from .benchtest import dump


def emit(folder, name, digest, lookup, raw, meta):
    a = np.stack(raw)
    assert a.dtype == np.uint8 and a.shape[1:] == (240, 240), (name, a.shape, a.dtype)
    nx = ceil(sqrt(len(a)))
    ny = ceil(len(a) / nx)
    # Gutters retain the nearest edge sample under bilinear filtering.
    out = np.zeros((ny * 244, nx * 244), np.uint8)
    for i, x in enumerate(a):
        y0 = i // nx * 244
        x0 = i % nx * 244
        out[y0 : y0 + 244, x0 : x0 + 244] = np.pad(x, 2, mode="edge")
    path = folder / (name + ".png")
    Image.fromarray(out).save(path, compress_level=4)
    with Image.open(path) as check:
        assert np.array_equal(np.asarray(check), out)
    dump(
        folder / (name + ".json"),
        dict(
            name=name,
            state=digest,
            frame=lookup,
            unique=len(a),
            shape=list(out.shape),
            atlas=[nx, ny],
            metadata=meta,
            image=sha256(path.read_bytes()).hexdigest(),
            raw=[sha256(t.tobytes()).hexdigest() for t in a],
        ),
    )
    print(folder, name, len(lookup), len(raw), out.shape, flush=True)


def capture(trial, out):
    b, ep = reopen(trial)
    root = out / "ports"
    root.mkdir(parents=True, exist_ok=True)
    m, d = b.m, b.d
    with np.load(trial / "episode.npz") as e:
        q, v, u = e["states"], e["velocity"], e["ctrls"]
    assert sha256(q.tobytes()).hexdigest() == ep["state_hash"]
    ports = getattr(b.scene, "ports", ())
    if not ports:
        print("No additional instrument ports", trial, flush=True)
        return
    registries = [(dict(), [], [], []) for port in ports]
    for i in range(len(q)):
        d.qpos[:] = q[i]
        d.qvel[:] = v[i]
        d.ctrl[:] = u[i]
        d.time = i / ep["identity"]["hz"]
        mj.mj_forward(m, d)
        for port, (seen, raw, lookup, meta) in zip(ports, registries):
            a, h = b.scene.expose(m, d, port)
            code = sha256(a.tobytes()).digest()
            if code not in seen:
                seen[code] = len(raw)
                raw.append(a.copy())
            lookup.append(seen[code])
            meta.append(h)
    for port, (_, raw, lookup, meta) in zip(ports, registries):
        emit(root, port, ep["state_hash"], lookup, raw, meta)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("trial", type=Path)
    p.add_argument("out", type=Path)
    args = p.parse_args()
    capture(args.trial, args.out)
