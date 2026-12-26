"""Seeded perturbations in world coordinates for the editable MJCF scene."""
from dataclasses import replace
import math

import mujoco as mj
import numpy as np

from .config import choices, interval, keys, number, vector
from .distractors import add_distractors
from .seed import check_seed


_COMMON = {"enabled", "seed", "rotation_range", "bounds", "min_distance", "collision_check"}
_LAYOUT = {"targets", "exclude", "position_range", "camera", "reach_center", "reach_radius",
           "settle_steps", "settle_tolerance"}
_DISTRACTORS = {"assets", "categories", "count", "fixed"}


def validate_config(layout, distractors):
    """Check configuration independently of a particular scene or generator."""
    for section, cfg, allowed in (("layout", layout, _LAYOUT), ("distractors", distractors, _DISTRACTORS)):
        keys(cfg, _COMMON | allowed, section)
        if "seed" in cfg:
            check_seed(cfg["seed"])
        for key in ("collision_check", "fixed", "enabled"):
            if key in cfg and type(cfg[key]) is not bool:
                raise ValueError(f"{section}.{key} must be boolean")
        for key in ("rotation_range", "min_distance", "reach_radius", "settle_tolerance"):
            if key in cfg:
                number(cfg[key], 0.)
        for key in ("assets", "categories", "targets", "exclude"):
            if key in cfg:
                names = cfg[key]
                if key in ("targets", "exclude") and isinstance(names, (list, tuple)) and not names:
                    continue
                if len(set(choices(names))) != len(names):
                    raise ValueError(f"{section}.{key} requires a list of unique names")
        if "bounds" in cfg:
            bounds = cfg["bounds"]
            if (not isinstance(bounds, (list, tuple)) or len(bounds) != 2 or
                    np.any(np.greater(vector(bounds[0]), vector(bounds[1])))):
                raise ValueError(f"{section}.bounds expects [min_xyz, max_xyz] in metres")
    spread = layout.get("position_range", 0)
    if isinstance(spread, (list, tuple)):
        vector(spread, 0.)
    else:
        number(spread, 0.)
    if ("reach_radius" in layout) != ("reach_center" in layout):
        raise ValueError("Specify both layout.reach_center (XYZ) and layout.reach_radius")
    if "reach_center" in layout:
        vector(layout["reach_center"])
    if "camera" in layout and (not isinstance(layout["camera"], str) or not layout["camera"]):
        raise ValueError("layout.camera requires a camera name")
    number(layout.get("settle_steps", 0), 0, integer=True)
    if "assets" in distractors and "categories" in distractors:
        raise ValueError("Specify either distractors.assets or distractors.categories")
    interval(distractors.get("count", 1), 0, integer=True)


def targets_for(scene, layout):
    """Select free objects by default. Fixtures require explicit opt-in."""
    if not layout or not layout.get("enabled", True):
        return set()
    items = {item.name: item for item in scene.instances}
    excluded = set(layout.get("exclude", ()))
    protected = {i.name for i in items.values()
                 if i == scene._mount or scene.assets[i.asset].category in ("robots", "tooling")}
    if "targets" in layout:
        targets = set(layout["targets"]) - excluded
    elif scene.model is not None:
        m = scene.model
        targets = {m.joint(j).name.split("/", 1)[0] for j in range(m.njnt)
                   if m.jnt_type[j] == mj.mjtJoint.mjJNT_FREE} - excluded - protected
    else:
        targets = set()
        for item in items.values():
            if item.fixed or item.name in excluded or item.name in protected:
                continue
            root = scene.assets[item.asset].tree()
            if root.find(".//freejoint") is not None or root.find(".//joint[@type='free']") is not None:
                targets.add(item.name)
    unknown = (targets | excluded | set(layout.get("targets", ()))) - items.keys()
    if unknown:
        raise ValueError(f"Unknown layout instance(s): {sorted(unknown)}")
    if targets & protected:
        raise ValueError("Calibrated robots cannot be layout targets")
    return targets


def _move(item, cfg, rng):
    spread = cfg.get("position_range", 0.02)
    if isinstance(spread, (float, int)):
        spread = (spread, spread, 0.)
    lo = np.subtract(item.position, spread)
    hi = np.add(item.position, spread)
    if "bounds" in cfg:
        lo = np.maximum(lo, cfg["bounds"][0])
        hi = np.minimum(hi, cfg["bounds"][1])
        if np.any(lo > hi):
            raise ValueError(f"{item.name} cannot reach layout.bounds within position_range")
    pos = rng.uniform(lo, hi)
    yaw = cfg.get("rotation_range", 15.)
    half = math.radians(rng.uniform(-yaw, yaw)) / 2
    delta = np.array([math.cos(half), 0., 0., math.sin(half)])

    def rotate(quat):
        out = np.empty(4)
        mj.mju_mulQuat(out, delta, np.asarray(quat, dtype=float))
        return tuple(out.tolist())

    # Free joint initial values are world poses and override the attached frame.
    # Keep their offsets from the instance origin under the same rigid transform.
    initial = []
    for name, value in item.initial:
        if len(value) == 7:
            offset = np.empty(3)
            mj.mju_rotVecQuat(offset, np.subtract(value[:3], item.position, dtype=float), delta)
            value = tuple((pos + offset).tolist()) + rotate(value[3:])
        initial.append((name, value))
    return replace(item, position=tuple(pos.tolist()), quat=rotate(item.quat), initial=tuple(initial))


def propose(scene, layout, distractors, layout_rng, distractor_rng):
    """Produce one candidate without touching the current model, data or catalog."""
    validate_config(layout, distractors)
    targets = targets_for(scene, layout)
    items = {i.name: _move(i, layout, layout_rng) if i.name in targets else i for i in scene.instances}
    if distractors and distractors.get("enabled", True):
        add_distractors(items, scene.assets, distractors, distractor_rng)
    return items
