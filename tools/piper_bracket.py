"""Adjust the PiPER wrist camera bracket without moving its palm clamp."""

from __future__ import annotations

from hashlib import sha256

import numpy as np

_ORIGINAL = "6564ca9d34006b2648e6766cc31c74664d29a7f3b973be3232dec9c40f8f7262"
_STL = np.dtype([("normal", "<f4", 3), ("xyz", "<f4", (3, 3)), ("attribute", "<u2")])
# Mesh +Y points away from the wrist, along link6 -X. Mesh +Z is link6 +Z.
_INNER, _OUTER = 0.0405, 0.0485


def _split(points, faces, y):
    """Cut each crossing triangle on the common bend line, sharing edge vertices."""
    cache = {}
    result = []
    for tri in faces:
        low, high = [], []
        for i, j in zip(tri, tri[1:] + tri[:1]):
            a, b = points[i][1] - y, points[j][1] - y
            if a <= 0:
                low.append(i)
            if a >= 0:
                high.append(i)
            if a * b < 0:
                key = min(i, j), max(i, j)
                if key not in cache:
                    cache[key] = len(points)
                    points.append(points[i] + (points[j] - points[i]) * (a / (a - b)))
                low.append(cache[key])
                high.append(cache[key])
        for piece in (low, high):
            result.extend(
                [piece[0], piece[j - 1], piece[j]] for j in range(2, len(piece))
            )
    return result


def stretch(data: bytes) -> bytes:
    """Shift the original bracket0.stl camera seat by 12 mm, leaving the clamp fixed."""
    if sha256(data).hexdigest() != _ORIGINAL:
        raise ValueError("Expected the original PiPER wrist bracket0.stl")
    source = np.frombuffer(data, dtype=_STL, offset=84)
    xyz, inverse = np.unique(source["xyz"].reshape(-1, 3), axis=0, return_inverse=True)
    points = list(xyz.astype(np.float64))
    faces = inverse.reshape(-1, 3).tolist()
    for y in (_INNER, _OUTER):
        faces = _split(points, faces, y)
    verts = np.asarray(points)
    verts[:, 2] += 0.012 * np.clip((verts[:, 1] - _INNER) / (_OUTER - _INNER), 0.0, 1.0)
    out = np.zeros(len(faces), dtype=_STL)
    out["xyz"] = verts[faces]
    a, b, c = out["xyz"].astype(np.float64).transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    norm = np.linalg.norm(n, axis=1)
    if not np.all(norm > 1e-14):
        raise ValueError("Degenerate PiPER wrist bracket triangle")
    out["normal"] = n / norm[:, None]
    return data[:80] + len(out).to_bytes(4, "little") + out.tobytes()
