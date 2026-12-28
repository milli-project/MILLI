"""Run the reference controller against only Session's public packets.

Its local inverse-kinematics model has arms and sensors, with no installed instruments.
The optional second process in live.py makes this separation directly testable.
"""

from types import SimpleNamespace
from importlib import import_module
import numpy as np
from engine.milli_robots.rig import compile_model
from engine.milli_robots.motion import Arm
from .core import Servo


def drawing(goal):
    layout = goal["layout"]
    key = goal["key"]
    if key == "S01":
        # 'steps' is only queried for the direction of a tied, 180 degree move.
        return SimpleNamespace(
            C=np.array(layout["center_mm"]),
            R=np.array(layout["R"]),
            target=layout["target"],
            steps=layout["tie_direction"],
        )
    if key == "S05":
        return SimpleNamespace(centers=np.array(layout["centers_mm"]))
    if key == "S11":
        base = np.array(layout["origin_mm"])
        return SimpleNamespace(C=base, R=np.array(layout["R"]), dial=base + [0.0, 0.0, 74.35])
    if key == "S26":
        return SimpleNamespace(
            center=np.array(layout["origin_mm"]),
            R=np.array(layout["R"]),
            nominal=np.array(layout["nominal_mm"]),
            points=np.array(layout["points_mm"]),
        )
    from .expanded import MODULES
    if key in MODULES:
        return SimpleNamespace(**layout)
    raise ValueError(key)


class PublicDrive(Servo):
    def __init__(self, session, goal):
        platform = goal.get("installation")
        if platform and platform["paired"]:
            from .paired import compile_pair
            model, chains, _ = compile_pair(goal["robot"], None, platform["mounts_mm_rad"])
        else:
            from .placement import apply_mount
            place = (lambda root: apply_mount(root, platform["transform"])) if platform else None
            model, chains, _ = compile_model(goal["robot"], place)
        if [chain.side for chain in chains] != goal["arms"]:
            raise ValueError("unexpected joint order")
        self._act = session.step
        self.session = session
        self.events = []
        self.measurements = []
        self.initialize(tuple(Arm(model, c) for c in chains), goal["hz"], session.observe())

    def note(self, event, **data):
        self.events.append(dict(event=event, tick=self.obs["tick"], **data))

    def photo(self, cam="head", label=None):
        self.measurements.append([self.obs["tick"], cam, label])
        return self.session.image(cam)

    def profile(self, tag):
        self.measurements.extend(
            [
                [self.obs["tick"] + dt, cam, tag]
                for dt, cam in ((29, "near_screen"), (87, "far_screen"))
            ]
        )
        pair = self.session.profile()
        self.obs = self.session.observe()
        return pair

    def challenge(self):
        self.note("load-start")
        self.obs=self.session.challenge()
        self.note("unloaded")

    def grams(self):
        return self.obs["grams"]


def control(session):
    """Only reads the session's instruction, observations, RGB and photodiode images."""
    goal = session.instruction
    from .registry import ROBOTS
    if goal["robot"] != ROBOTS[goal["key"]]:
        from .transfer import demonstrate
        return demonstrate(session, goal)
    controller = PublicDrive(session, goal)
    from .benchtest import WORK
    name = WORK[goal["key"]][0]
    module = import_module("." + name, __package__)
    layout = drawing(goal)
    mount = goal.get("installation")
    if mount and mount.get("spatial") and goal["key"] in ("S02", "S09"):
        from .mast_clearance import prepare
        prepare(controller, goal["key"], layout)
    module.drive(controller, layout)
    return dict(
        instruction=goal,
        policy="native",
        events=controller.events,
        measurements=controller.measurements,
        ticks=controller.obs["tick"],
    )
