"""Physical near-field equipment. Cables and far scenery are dressed in the offline renderer."""

import numpy as np
from .core import add, mm, quat, rot, IDENTITY, FIXED, HANDS, PART

PINE = ".056 .17 .17 1"
INK = ".056 .069 .082 1"
BRIGHT = ".62 .66 .69 1"
GREY = ".27 .30 .33 1"
GLASS = ".10 .31 .44 1"
RED = ".65 .065 .038 1"
IVORY = ".72 .72 .69 1"
Y = rot("x", 90)


def geo(parent, name, t, p, d, rgba, Q=IDENTITY, *, active=True):
    return add(
        parent,
        "geom",
        type=t,
        name=name,
        pos=mm(p),
        size=mm(d),
        rgba=rgba,
        quat=quat(Q),
        group=1 if active else 2,
        contype=FIXED if active else 0,
        conaffinity=(HANDS | PART) if active else 0,
    )


def disc(b, key, p, r, h, color=INK, A=Y, **kw):
    return geo(b, key, "cylinder", p, [r, 0.5 * h], color, A, **kw)


def solid(b, key, p, d, color=INK, A=IDENTITY, **kw):
    return geo(b, key, "box", p, np.array(d) * 0.5, color, A, **kw)


def ring(b, key, p, ri, ro, h, color=INK, n=40):
    # Intersect at the outer tips. The inscribed clear diameter stays exact.
    for j in range(n):
        A = rot("y", j * 360 / n)
        solid(
            b,
            key + str(j),
            p + (0.5 * (ro + ri)) * A[:, 2],
            [2 * ro * np.tan(np.pi / n), h, ro - ri],
            color,
            A,
        )


def post(parent, key, x, y, z):
    disc(parent, key + "-foot", [x, y, 2.5], 15.0, 5.0, INK, IDENTITY)
    disc(parent, key + "-collar", [x, y, 26.0], 9.525, 42.0, INK, IDENTITY)
    disc(parent, key + "-lock", [x, y, 47.0], 10.0, 4.0, GREY, IDENTITY)
    disc(parent, key + "-rod", [x, y, (z + 49.0) * 0.5], 6.35, z - 49.0, BRIGHT, IDENTITY)


def beamline(base):
    # Local to the wheel spindle. The mounting plate lies 134 mm below the axis.
    b = add(base, "body", name="s01_optical_line", pos=mm([0, 0, -134]))
    x, z = -44.059822, 108.60
    post(b, "detector", x, -111.694, z - 15.0)
    post(b, "aperture", x, 113.306, z - 20.4)
    post(b, "fiber", x, 188.306, z - 14.3)
    disc(b, "detector-shell", [x, -112.944, z], 15.25, 10.20, GREY)
    disc(b, "detector-rear", [x, -118.194, z], 13.73, 0.68)
    ring(b, "detector-bore", np.array([x, -106.774, z]), 4.75, 13.07, 2.54)
    disc(b, "photodiode", [x, -107.834, z], 4.68, 0.22, GLASS)
    ring(b, "iris", np.array([x, 113.306, z]), 3.25, 20.4, 7.8)
    disc(b, "iris-lever", [x + 24.22, 113.306, z], 1.04, 11.3, GREY, rot("y", 90))
    disc(b, "iris-grip", [x + 29, 113.306, z], 2.64, 4.04, INK, rot("y", 90))
    disc(b, "collimator", [x, 187.056, z], 14.30, 25.5)
    disc(b, "fiber-barrel", [x, 182.306, z], 5.5, 33.6, BRIGHT)
    disc(b, "lens", [x, 165.146, z], 4.1, 0.3, GLASS)
    disc(b, "connector", [x, 206.806, z], 5.1, 14.8, GREY)


def protect(world, key):
    """Protect furniture near the work envelope. Backdrops have no collision geometry."""
    from .studio.placement import props, FIBRE, METER_LEAD

    B = rot("z", -90)
    for name, xyz, dims, yaw, color in props(key):
        solid(
            world,
            "fixture/" + name,
            B @ (np.asarray(xyz) * 10),
            np.asarray(dims) * 10,
            color,
            B @ rot("z", yaw),
        )
    if key == "S01":
        for name, route, r, color in (
            ("probe", METER_LEAD, 1.55, INK),
            ("fiber", FIBRE, 1.45, ".7 .35 .05 1"),
        ):
            for i, (a, c) in enumerate(zip(route, route[1:])):
                # Tubes are fixed to the bench. Approximate the slack in each span by a capsule.
                p, q = np.asarray(a), np.asarray(c)
                add(
                    world,
                    "geom",
                    name=f"fixture/{name}-cable-{i}",
                    type="capsule",
                    fromto=mm(np.r_[B @ p, B @ q] * 10),
                    size=mm([r]),
                    rgba=color,
                    group=1,
                    contype=FIXED,
                    conaffinity=HANDS | PART,
                )
