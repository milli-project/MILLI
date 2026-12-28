"""Diameter-dependent ICSP faces, in millimetres.

An earcut triangulation spans many drill rings. Resizing a boundary in place
would invert long triangles. Instead, reserve a fixed 0.735 mm radius inside
each 0.775 mm pad, then bridge each drill to this boundary with a local strip.
The render worker needs NumPy only. Rebuild the optional connectivity asset
with 'bash milli python engine/throughhole/drill_face.py --build'.
"""
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "experiments" / "tht"
CACHE = ROOT / "icsp_faces.npz"
STOCK = .95
OUTER_RADIUS = .735


def rings(ends, labels):
    start = 0
    for end, label in zip(ends, labels):
        if label == "ICSP":
            yield np.arange(start, end, dtype=np.int32)
        start = end


def indices(source):
    from mapbox_earcut import triangulate_float64
    v = source["verts"].copy()
    remap = np.arange(len(v), dtype=np.int32)
    extra = len(v)
    bridges = []
    for inner in rings(source["ends"], source["ids"]):
        center = v[inner].mean(axis=0)
        v[inner] = center + (v[inner] - center) * (2. * OUTER_RADIUS / STOCK)
        remap[inner] = np.arange(extra, extra+len(inner))
        extra += len(inner)
        for i, j in zip(inner, np.roll(inner, -1)):
            # The clockwise drill loops leave the upper board face pointing +Z.
            bridges.extend(((i, j, remap[j]), (i, remap[j], remap[i])))
    tris = triangulate_float64(v, source["ends"]).reshape(-1, 3)
    return np.vstack([remap[tris], np.asarray(bridges, dtype=np.int32)])


def surface(source, diameter):
    if diameter == STOCK:
        return source["verts"], source["tris"]
    if not 0 < diameter < 1.4:
        raise ValueError("diameter outside ICSP design range")
    v = source["verts"].copy()
    outer = []
    for inner in rings(source["ends"], source["ids"]):
        center = v[inner].mean(axis=0)
        direction = (v[inner] - center) * (2. / STOCK)
        outer.append(center + direction * OUTER_RADIUS)
        v[inner] = center + direction * (.5 * diameter)
    with np.load(CACHE) as new:
        return np.vstack([v, *outer]), new["tris"]


def verify(source):
    loops = list(rings(source["ends"], source["ids"]))
    assert len(loops) == 6 and all(len(ids) == 64 for ids in loops)
    for diameter in (.1, .75, .89, STOCK, 1.03, 1.1, 1.39):
        v, tri = surface(source, diameter)
        a, b, c = v[tri].transpose(1, 0, 2)
        p, q = b-a, c-a
        area = (p[:, 0]*q[:, 1] - p[:, 1]*q[:, 0])*.5
        assert area.min() > -1e-11
        for inner in loops:
            center = source["verts"][inner].mean(axis=0)
            np.testing.assert_allclose(np.linalg.norm(v[inner] - center, axis=1),
                                       diameter*.5, atol=1e-11, rtol=0.)
        total = 0.
        start = 0
        for end in source["ends"]:
            x, y = v[start:end].T
            total += (x@np.roll(y,-1) - y@np.roll(x,-1))*.5
            start = end
        np.testing.assert_allclose(area.sum(), total, atol=1e-8, rtol=0.)
        print(f"d={diameter:g} mm, {len(tri)} triangles, area={total:.6f} mm²")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--build", action="store_true")
    with np.load(ROOT / "surface.npz") as src:
        if ap.parse_args().build:
            np.savez_compressed(CACHE, tris=indices(src))
        verify(src)
