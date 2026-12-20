"""S15, scale changes tied to spindle measurement and the two actual reset contacts."""

from math import pi, radians, sin, cos
import numpy as np


def readings(obs):
    previous = 0.0
    active = 0
    for m in obs:
        pressed = m["zeroA"] > 0.81 and m["zeroB"] > 0.81 and m["up"] > 0.05 and m["down"] > 0.05
        active = active + 1 if pressed else 0
        if active == 5:
            previous = float(m["dial_mm"])
        h = m["dial_mm"] - previous
        hundredths = int(round(100 * h))
        yield previous, hundredths


def string_for(n):
    return ("-" if n < 0 else "+") + f"{abs(n):05d}"


def fit(r):
    import bpy as b
    from mathutils import Quaternion
    from .dimensions import tint, shadow, round_dial, sapphire
    from .machining import Plane, face, radius, recolor
    from .surfaces import jet, hard, steelblue, matte, silver, brass, peach, oxide, nickel
    from .atelier import al, paper, void, black
    from .edition import variable, show

    seq = list(readings(r.readings))
    gap = r.ep["layout"]["assembly"]["initial_gap"]
    for side in (-1, 1):
        n = "window/" + str(side)
        radius(r, n, 0.78)
        p = face(r, n, "right")
        p.box(0, 0, 0.31, 38.9, 15.61, 0.8, steelblue, 0.39)
        p.box(0, 0, 0.74, 37.08, 14.23, 0.51, void, 0.21)
        p.label("UP" if side == 1 else "DN", -15, 1.7, 1.02, 2.62, paper, True)
        p.label("mm", -15.0, -1.63, 1.023, 2.27, al)
        chars = [string_for(side * n) for _, n in seq]
        for i, x in enumerate((-9.4, -5.1, -0.76, 3.61, 9.44, 13.84)):
            ink = paper if i < 4 else peach
            p.box(x, 0, 1.03, 4.21, 10.73, 0.33, matte, 0.15)
            for c in sorted({s[i] for s in chars}):
                o = p.label(c, x, 0.2, 1.25, 6.56, ink, True)
                o["register_side"] = side
                o["register_index"] = i
                o["register_char"] = c
                show(r, o, [word[i] == c for word in chars])
        p.disc(6.57, -1.87, 1.23, 0.448, 0.037, paper, 0.01, n=32)
        p.box(0, 0, 1.83, 36, 13.25, 0.74, sapphire, 0.3)
    p = face(r, "head/glass", "right")
    recolor(r, "head/glass", tint)
    radius(r, "head/glass", 0.16)
    radius(r, "head/dial", 0.74)
    p.sleeve(0, 0, -1.31, 21.26, 24.32, 1.94, matte, 0.29)
    p.sleeve(0, 0, 0.62, 21.28, 23.96, 3.22, jet, 0.29)
    p.grip(0, 0, 0.23, 24.29, 2.55, steelblue, 112, 0.27)
    p.sleeve(0, 0, 2.13, 21.48, 23.39, 0.54, hard, 0.19)
    p.sleeve(0, 0, 2.32, 22.44, 23.24, 0.221, shadow, 0.047)
    p.disc(0, 0, 1.81, 21.49, 0.41, sapphire, 0.16, n=136)
    p.disc(0, 0, 0.966, 1.87, 0.68, brass, 0.18)
    p.disc(0, 0, 1.34, 1.18, 0.18, shadow, 0.086)
    p.disc(0, 0, 1.416, 0.53, 0.098, nickel, 0.039)
    p.label("M I L L I", 0, -7.12, 0.079, 2.55, jet, True)
    p.label("0.01 mm", 0, -9.44, 0.082, 1.65, jet)
    p.sleeve(0, 0, 0.067, 2.63, 2.76, 0.03, oxide, 0.007)
    # The rigid needle comes from MuJoCo. The printed outer scale and red
    # index are a separate adjustable zero ring, marked every hundredth.
    index = b.data.objects.new("Printable height index", None)
    b.context.scene.collection.objects.link(index)
    p.attach(index, "Dual zero")
    index.empty_display_size = 0.05
    start = index.rotation_quaternion.copy()
    index["reset_spindle"] = list(start)
    b.context.view_layer.update()
    q = p.shift()
    q.owner = index
    q.inv = index.matrix_world.inverted()
    prior = set(b.data.objects)
    q.graduation(
        0,
        0,
        0.031,
        20.68,
        100,
        90,
        -360,
        10,
        5,
        (1.62, 2.32, 3.26),
        0.15,
        jet,
        lambda i: str(i),
        15.53,
        3.39,
    )
    for i in range(1, 10):
        u, v = cos(radians(90 - i * 36)), sin(radians(90 - i * 36))
        q.label(str(100 - i * 10), 12.43 * u, 12.43 * v, 0.075, 1.99, peach)
    q.strokes([(0, 20.72, 0, 17.37, 0.31), (-0.68, 20.32, 0.65, 20.32, 0.46)], 0.109, peach)
    for ob in set(b.data.objects) - prior:
        ob["assembly"] = "graphic"
    variable(
        r,
        index,
        "rotation_quaternion",
        [list(start @ Quaternion((0, 0, 1), 2 * pi * (gap - zero))) for zero, _ in seq],
        True,
    )
    recolor(r, "needle", shadow)
    p = Plane(r, "needle", "right")
    p.box(0, -8.36, 0.107, 1.55, 3.84, 0.279, shadow, 0.112)
    p.box(0, 12.09, 0.115, 0.319, 2.55, 0.185, jet, 0.1)


def check_plan(scene, info):
    from mathutils import Quaternion

    if info["key"] != "S15":
        return None
    (a,) = [o for o in scene.objects if "reset_spindle" in o]
    fields = [o for o in scene.objects if "register_index" in o]
    return (
        a,
        Quaternion(a["reset_spindle"]),
        fields,
        list(readings(info["observations"][str(t)]["data"] for t in range(scene.frame_end))),
        info["layout"]["assembly"]["initial_gap"],
    )


def check(plan, t):
    a, q, fields, seq, gap = plan
    zero, n = seq[t]
    m = (q.inverted() @ a.rotation_quaternion).to_matrix()
    delta = np.arctan2(m[1][0], m[0][0]) - 2 * pi * (gap - zero)
    assert abs(np.angle(np.exp(1j * delta))) < 0.00003
    shown = [o for o in fields if not o.hide_render]
    assert len(shown) == 12 and not any(o.hide_viewport for o in shown)
    for sign in (-1, 1):
        pairs = sorted(
            (o["register_index"], o["register_char"]) for o in shown if o["register_side"] == sign
        )
        assert list(enumerate(string_for(n * sign))) == pairs, (t, sign, n, pairs)
