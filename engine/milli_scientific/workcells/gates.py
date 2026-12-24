"""Fixed openUC2 leaf packs and two independently motorized optical read cards."""

import numpy as np
from .core import add, group, mm, quat, rot, HERE
from .furniture import disc, solid, post, INK, GREY, BRIGHT, PINE, IVORY

GATES = ("near", "far")
PIVOT = 24.0
SHIFT = 18.0
FRONT = 0.75
X = rot("y", 90)
# UC2 XY plane -> global YZ, local Z points along the output beam.
ORIENT = np.array([[0.0, 0, 1], [1.0, 0, 0], [0.0, 1, 0]])


def aperture(root, centers, ports):
    w = root.find("worldbody")
    a = group(root, "asset")
    for part in ("Wheel", "Guide", "Lid", "Leaf"):
        add(
            a,
            "mesh",
            name="gate/" + part,
            file=str(HERE / "S05/iris" / (part + ".stl")),
            scale=".001 .001 .001",
            inertia="shell",
        )
    for key, dist in zip(GATES, ports):
        pos = centers[1] + [dist, 0.0, 0.0]
        pack = add(w, "body", name=key + "_gate", pos=mm(pos), quat=quat(ORIENT))
        for part, color in (
            ("Guide", PINE),
            ("Lid", GREY),
            ("Wheel", INK),
            ("Leaf", ".085 .10 .11 1"),
        ):
            for j in range(7 if part == "Leaf" else 1):
                add(
                    pack,
                    "geom",
                    name=key + "/" + part + str(j),
                    type="mesh",
                    mesh="gate/" + part,
                    quat=quat(rot("z", 360 * j / 7)),
                    group=2,
                    rgba=color,
                    contype=0,
                    conaffinity=0,
                )
        # Robots meet a segmented guard with the real inscribed bore. The ray
        # query uses the deposited coating and all 14 actual bent blade meshes.
        for off in (-19.0, 19.0):
            solid(pack, key + str(off), [off, 0, -0.15], [11.8, 49.8, 10.5], "0 0 0 0").set(
                "group", "3"
            )
        for off in (-19.0, 19.0):
            solid(
                pack, key + "side" + str(off), [0, off, -0.15], [26.2, 11.8, 10.5], "0 0 0 0"
            ).set("group", "3")
        for j in range(32):
            A = rot("z", j * 360.0 / 32)
            solid(
                pack, key + "lip" + str(j), A @ [7.4, 0.0, 0.0], [11.8, 2.64, 1.90], "0 0 0 0", A
            ).set("group", "3")
        post(w, key + "_stand", pos[0], pos[1], pos[2] - 24.9)
        # Optical station actuator, mechanically isolated from user devices.
        pivot = pos + [-SHIFT, 0.0, -PIVOT]
        disc(w, key + "/bearing", pivot + [-6.9, 0.0, 0.0], 6.0, 9.0, INK, X)
        solid(w, key + "/bracket", pivot + [-7.5, 0, -8.9], [11.0, 13.0, 9.0], GREY)
        solid(w, key + "/arm", pivot + [4.5, 0, -13.0], [30.0, 10.0, 5.0], GREY)
        stage = add(w, "body", name=key + "/paddle", pos=mm(pivot))
        add(
            stage,
            "inertial",
            pos=mm([0, -16.0, 0]),
            mass=".0075",
            diaginertia=".0000028 .0000005 .0000028",
        )
        add(
            stage,
            "joint",
            type="hinge",
            name=key + "/flip",
            axis="1 0 0",
            range="-1.61 .07",
            damping=".00020",
        )
        disc(stage, key + "/pivot", [0, 0, 0], 4.0, 4.0, BRIGHT, X)
        solid(stage, key + "/handle", [0, -8.2, 0], [2.0, 10.0, 3.5], GREY)
        disc(stage, key + "/screen", [0, -PIVOT, 0], 11.5, 1.5, IVORY, X)
        add(
            group(root, "actuator"),
            "position",
            name=key + "/read",
            joint=key + "/flip",
            kp=".14",
            kv=".0018",
            forcerange="-.025 .025",
            ctrllimited="true",
            ctrlrange="-1.571 0",
        )
        # Thin crosshairs are visual, coplanar markings, not ray blockers.


def bind(s, m, d):
    s.aux = np.array([m.actuator(k + "/read").id for k in GATES])
    s.cards = np.array([m.geom(k + "/screen").id for k in GATES])
    s.paddles = m.geom_bodyid[s.cards]
    s.pivot_qpos = m.jnt_qposadr[[m.joint(k + "/flip").id for k in GATES]]


def profile(trial, tag, commands=None):
    from .core import ease

    # The two flip cards stay on the instrument clock, even when a separate
    # observer arm moves while the mirrors are being read.
    start = len(trial.actions)
    def advance():
        if commands is not None:
            trial.act(commands[len(trial.actions) - start])
        else:
            trial.act(trial.actions[-1] if trial.actions else _hold(trial))

    scene = trial.scene
    result = []
    for j, key in enumerate(GATES):
        cmd = np.zeros(2)
        cmd[j] = -np.pi / 2
        for u in np.arange(1, 19) / 18:
            trial.aux = cmd * ease(u)
            advance()
        for _ in range(11):
            advance()
        tick = len(trial.actions)
        image = scene.screen(trial.m, trial.d, j, tick)
        trial.record("measure-" + key, source=tag)
        result.append(image)
        from .profiler import SCALE, FIELD

        lens = dict(name=key + "_screen", scale_mm_per_pixel=SCALE, field=FIELD)
        trial.captures.append((tick, tag, lens, image))
        for u in np.arange(1, 19) / 18:
            trial.aux = cmd * (1.0 - ease(u))
            advance()
        for _ in range(11):
            advance()
    return result


def _hold(trial):
    return np.concatenate([a.read(trial.d) for a in trial.arms])
