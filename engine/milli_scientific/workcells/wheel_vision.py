"""Decode six etched digits with perspective rasterization and a colour consistency check."""

from functools import lru_cache
import numpy as np
import cv2
from .core import HERE, rot
from .camera import project


@lru_cache(None)
def stamp(i):
    raw = (HERE / "S01" / "meshes" / f"stamp{i + 1}.stl").read_bytes()
    # STL facets, independent of the simulation and of the measured rotor.
    header = np.dtype([("n", "<f4", 3), ("p", "<f4", (3, 3)), ("attr", "<u2")])
    tri = np.frombuffer(raw, offset=84, dtype=header)["p"]
    return tri + rot("y", i * 60) @ np.array([0, -3.227, 31.65])


RGB = np.array(
    [
        [0.11, 0.67, 0.48],
        [0.91, 0.49, 0.18],
        [0.15, 0.34, 0.88],
        [0.1, 0.56, 0.62],
        [0.73, 0.08, 0.12],
        [0.91, 0.3, 0.08],
    ]
)


def norm(x):
    return x / np.maximum(np.linalg.norm(x, axis=-1, keepdims=True), 1.0e-8)


def decode(image, lens, C, B):
    # Each search location comes solely from the fixed station calibration.
    luminance = image.mean(-1)
    dots, patches, origin = [], [], []
    for k in range(6):
        A = B @ rot("y", k * 60)
        uv = np.rint(project(lens, C + A @ [0, -2.0, 50.8])).astype(int)
        u, v = uv
        if not (4 <= u < 636 and 4 <= v < 476):
            raise RuntimeError("filter outside camera field")
        dots.append(np.median(image[v - 3 : v + 4, u - 3 : u + 4], axis=(0, 1)))
        u, v = np.rint(project(lens, C + A @ [0, -3.227, 31.65])).astype(int)
        if not (6 <= u < 634 and 6 <= v < 474):
            raise RuntimeError("mark outside camera field")
        patches.append(np.maximum(luminance[v - 5 : v + 6, u - 5 : u + 6] - 36, 0))
        origin.append([u - 5.5, v - 5.5])
    samples = norm(np.array(dots))
    matches = []
    for step in range(6):
        Q = B @ rot("y", 60 * step)
        scores = []
        for k in range(6):
            verts = C + stamp((k - step) % 6) @ Q.T
            polys = np.int32(np.rint((project(lens, verts) - origin[k]) * 12 - 0.5))
            stencil = np.zeros((132, 132), np.uint8)
            for tri in polys:
                cv2.fillConvexPoly(stencil, tri, 255)
            model = cv2.resize(stencil, (11, 11), interpolation=cv2.INTER_AREA).astype(float)
            scores.append(norm(model.ravel()) @ norm(patches[k].ravel()))
        reference = norm(np.roll(RGB, step, axis=0))
        colors = (reference * samples).sum(1)
        matches.append([np.mean(scores), np.mean(colors)])
    matches = np.asarray(matches)
    best = int(matches[:, 0].argmax())
    if (
        not np.isfinite(matches).all()
        or best != int(matches[:, 1].argmax())
        or matches[best, 1] < 0.83
        or matches[best, 0] < 0.53
    ):
        raise RuntimeError(f"inconsistent or occluded slot read {matches.round(3)}")
    return int((4 - best) % 6 + 1), matches
