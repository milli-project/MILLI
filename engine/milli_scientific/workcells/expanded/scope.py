"""Finite mechanical head, objective barrels, substage stop and cross-slide, all in mm.

MILLI uses external manual drive extensions for wrist clearance. The camera port
is conjugate to the specimen plane. The apparent field is computed in each task.
"""

import numpy as np
from .platform import (
    body,
    box,
    cyl,
    slide,
    rot,
    PART,
    EZ,
    EX,
    EY,
    Y,
)
from .dials import socket

ORIGIN = np.array([452.0, 0.0, 0.0])
D = ORIGIN + [26.0, 0.0, 157.0]
POSITIONS = (
    [336.0, -149.0, 111.0],
    [336.0, 0.0, 111.0],
    [336.0, 149.0, 111.0],
    [447.0, 172.0, 111.0],
    [447.0, -172.0, 111.0],
)


def layout(names, order=(0, 1, 2, 3, 4)):
    return {
        k: ([306.0, 0.0, 111.0] if k in ("azimuth", "objective", "field-stop") else POSITIONS[j])
        for k, j in zip(names, order)
    }


def frame(w, knobs, *, black=False, polar=False, idler=True, substage=True, drives=None):
    paint = "coal" if black else "ivory"
    b = body(w, "frame", ORIGIN)
    # Wide sub-plate carries the remote handwheels. Four rubber pucks split floor contact.
    for i in (-1, 1):
        for j in (-1, 1):
            cyl(b, f"foot/{i}/{j}", [-25.0 + 163 * i, j * 151.0, 3.0], 13.0, 6.0, "rubber")
    box(b, "plinth", [-25.0, 0.0, 13.0], [378.0, 403.0, 14.0], "abs")
    box(b, "cast/base", [38.0, 0.0, 32.0], [239.0, 182.0, 24.0], paint)
    box(b, "cast/pillar", [130.0, 0.0, 130.0], [46.0, 81.0, 172.0], paint)
    box(b, "cast/cover", [156.0, 0.0, 121.0], [6.0, 72.0, 128.0], "grey")
    box(b, "cast/shoulder", [65.0, 0, 195.0], [84.0, 68.0, 42.0], paint)
    cyl(b, "cast/head", [10.0, 0.0, 195.0], 36.5, 42.0, paint)
    cyl(b, "tubes/collar", [3.0, 0.0, 221.0], 30.5, 10.0, "anodic")
    cyl(b, "tubes/prism", [3.0, 0.0, 244.0], 29.0, 36.0, paint)
    cyl(b, "tubes/port", [3.0, 0.0, 273.0], 17.6, 22.0, "ink")
    box(b, "tubes/cmos", [3.0, 0.0, 300.0], [47.0, 51.0, 32.0], "coal")
    # Inclined binocular bridge. Eyeguards are separate from ocular glass.
    for j in (-1, 1):
        k = "eyepiece/" + str(j)
        T = rot("y", 56.0) @ rot("x", -j * 16.0)
        u = T[:, 2]
        p = np.array([13.0, 21.0 * j, 242.0])
        cyl(b, k + "/neck", p + u * 18.0, 14.5, 36.0, paint, T)
        cyl(b, k + "/barrel", p + u * 48.0, 13.5, 24.0, "anodic", T)
        cyl(b, k + "/sleeve", p + u * 63.0, 16.0, 6.0, "rubber", T)
        cyl(b, k + "/optic", p + u * 66.2, 9.0, 0.4, "optic", T, mask=0)
    if polar:
        box(b, "polarizer", [3.0, 0.0, 248.0], [26.0, 84.0, 7.0], "anodic")
        box(b, "analyzer", [7.0, 0.0, 231.0], [24.0, 92.0, 6.0], "ink")
    if idler:
        cyl(b, "cast/hub", [26.0, 0.0, 168.5], 19.0, 11.0, "brushed")
    else:
        cyl(b, "cast/bearing", [26.0, 0.0, 171.0], 19.0, 6.0, "brushed")
    for j in (-1, 1):
        cyl(b, "coarse/" + str(j), [130.0, j * 52.0, 91.0], 29.0, 23.0, "anodic", Y)
        cyl(b, "fine/" + str(j), [130.0, j * 70.0, 91.0], 17.0, 13.0, "brushed", Y)
        box(b, "cast/gib/" + str(j), [90.0, j * 45.0, 83.0], [34.0, 12.0, 20.0], "coal")
    if substage:
        cyl(b, "led/base", [0, 0, 49.0], 29.0, 10.0, "ink")
        cyl(b, "led/field", [0, 0, 56.0], 25.0, 4.0, "brushed")
        cyl(b, "led/iris", [0, 0, 61.0], 19.0, 6.0, "anodic")
        cyl(b, "condenser", [0, 0, 71.0], 16.0, 14.0, "coal")
        cyl(b, "condenser/window", [0, 0, 79.0], 11.0, 2.0, "optic")
    for i, (name, p) in enumerate(knobs.items()):
        socket(
            w,
            name,
            p,
            color=("coal", "anodic", "brushed")[i % 3],
            solid=True,
            cap=("pine", "coal", "blue", "pine", "coal")[i],
            **(drives or {}).get(name, {}),
        )
    return b


def objectives(b, n=4):
    # 10x is initially on axis, the next stop places the 40x front element over the same mark.
    band = ["amber", "blue", "red", "green", "bright"]
    clearance = [6.2, 0.56, 12.0, 2.5, 0.38]
    for j in range(n):
        R = rot("z", -j * 360.0 / n)
        face = 101.2 + clearance[j] - D[2]
        k = "glass/" + str(j)
        p = R @ [-26.0, 0.0, 0.0]
        cyl(b, k + "/sleeve", p - 10.0 * EZ, 10.6, 8.0, "anodic", mask=PART)
        cyl(b, k + "/thread", p - 18.0 * EZ, 10.0, 8.0, "satin", mask=PART)
        cyl(b, k + "/band", p - 23.5 * EZ, 10.0, 3.0, band[j], mask=PART)
        h = -25.0 - face - 8.0
        cyl(b, k + "/barrel", p - (25.0 + h * 0.5) * EZ, 9.5, h, "steel", mask=PART)
        cyl(b, k + "/lip", p + (face + 5.5) * EZ, 7.5, 5.0, "brushed", mask=PART)
        cyl(b, k + "/nose", p + (face + 1.5) * EZ, 4.4, 3.0, "coal", mask=PART)
        cyl(b, k + "/front", p + (face - 0.018) * EZ, 2.6, 0.036, "optic", mask=PART)


def axial_gap(scene, m, d, window):
    """Vertical clearance to the slide plane. Cylinders and slide stay upright."""
    front = scene.geom[window]
    slide = scene.geom["slide"]
    return 1000.0 * (
        d.geom_xpos[front, 2]
        - m.geom_size[front, 1]
        - d.geom_xpos[slide, 2]
        - m.geom_size[slide, 2]
    )


def fixed(w, n=4):
    b = body(w, "turret", D)
    cyl(b, "turret/disk", [0, 0, 0], 41.0, 12.0, "anodic")
    objectives(b, n)
    return b


def slide_plate(b, *, xy=True, focus=False, lead=None):
    if xy:
        slide(b, "stage/x", EX, [-0.68, 0.68], c=5.0)
        slide(b, "stage/y", EY, [-0.68, 0.68], c=5.0)
    if focus:
        slide(b, "stage/z", EZ, [-0.38, 0.68], c=8.0, k=1200.0)
    for j in (-1, 1):
        box(b, "stage/rib" + str(j), [0, j * 38.0, 94.0], [141.0, 48.0, 12.0], "anodic", mask=PART)
        box(b, "stage/end" + str(j), [j * 44.0, 0, 94.0], [53.0, 28.0, 12.0], "anodic", mask=PART)
    sample(b)


def sample(b):
    box(b, "slide", [0, 0, 100.6], [76.0, 26.0, 1.2], "film", mask=PART)
    box(b, "holder/back", [0, 15.0, 101.0], [82.0, 4.0, 2.0], "steel", mask=PART)
    box(b, "holder/toe", [-40.0, 1.0, 101.0], [4.0, 24.0, 2.0], "satin", mask=PART)
    box(b, "holder/arm", [43.0, -7.0, 101.0], [10.0, 48.0, 2.0], "brushed", mask=PART)
    box(b, "holder/lip", [26.0, -15.0, 101.0], [32.0, 4.0, 2.0], "steel", mask=PART)
    cyl(b, "holder/bolt", [43.0, 12.0, 103.0], 3.1, 2.0, "brass", mask=PART)
    box(b, "slide/label", [29.0, 0.0, 101.21], [16.0, 25.0, 0.02], "paper", mask=0)


def stage(w, xy=True, focus=False):
    b = body(w, "stage", ORIGIN, mass=0.095 if xy else None, dims=(133, 117, 11), com=[0, 0, 95.0])
    slide_plate(b, xy=xy, focus=focus)
    return b


def xy(shape=(240, 240)):
    y, x = np.mgrid[0 : shape[0], 0 : shape[1]]
    return x - (shape[1] - 1) * 0.5, (shape[0] - 1) * 0.5 - y


def field(a):
    x, y = xy()
    return np.uint8(np.rint(np.clip(np.where(x * x + y * y > 117**2, 5.0, a), 0, 255)))


def sample_centroid(a):
    z = a.sum()
    if z < 10:
        raise ValueError("no usable reference spot")
    x, y = xy(a.shape)
    return np.array([np.sum(x * a), np.sum(y * a)]) / z
