"""Open-loop robot demonstrations, separate from the workcell and its scorers.

The archive contains only public joint targets and the start indices of
standard instrument cycles. No state playback, force injection or score data.
"""

from pathlib import Path
import numpy as np


def reference(key, robot):
    name = key + "_" + robot
    with np.load(
        Path(__file__).with_name("control_paths.npz"), allow_pickle=False
    ) as archive:
        return archive[name], set(archive.get(name + "_cycles", ()))


def demonstrate(session, goal):
    key, robot = goal["key"], goal["robot"]
    commands, cycles = reference(key, robot)
    if goal["installation"]["spatial"]:
        from .retarget import remount

        commands = remount(commands, goal, session.observe()["target_q"])
    pictures = []
    events = []
    tick = 0
    last = -len(commands)
    while tick < len(commands):
        if tick - last >= len(commands) // 3:
            for camera in goal["cameras"]:
                if camera.endswith("wrist") or camera.endswith("head"):
                    session.image(camera)
                    pictures.append([tick, camera, "demonstration"])
            last = tick
        if tick in cycles:
            if key == "S05":
                events.append(dict(tick=tick, event="profile"))
                session.profile(commands[tick : tick + 116])
                pictures.extend(
                    [
                        [tick + 29, "near_screen", "profile"],
                        [tick + 87, "far_screen", "profile"],
                    ]
                )
                tick += 116
            else:
                events.append(dict(tick=tick, event="load-start"))
                session.challenge()
                tick += 24
        else:
            session.step(commands[tick])
            tick += 1
    if tick != session.observe()["tick"]:
        raise RuntimeError("incorrect instrument timing")
    return dict(
        instruction=goal,
        policy="joint_reference",
        events=events,
        measurements=pictures,
        ticks=tick,
    )
