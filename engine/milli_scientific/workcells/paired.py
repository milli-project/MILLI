"""Two complete single-arm units. The primary head is on the right unit."""

from copy import deepcopy
from dataclasses import replace
from functools import lru_cache
from types import MappingProxyType
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from engine.milli_living.self_collision import enable_self_collision
from engine.milli_robots import resolve, rig
from engine.milli_robots.optics import Onboard

TASKS = ("S03", "S11", "S12", "S13", "S16", "S17", "S22", "S29")
X_MM = {"piper": 79.0, "panda": -112.0, "l5": 0.0}
CAMERAS = {
    "head": ("R/", "head"),
    "left_head": ("L/", "head"),
    "left_wrist": ("L/", "wrist"),
    "right_wrist": ("R/", "wrist"),
}


@lru_cache(3)
def _native(robot):
    # Separate, immutable template per model. All XML edits are on private copies.
    root, files, chains, mounts = rig.base(robot)
    enable_self_collision(root, robot)
    if len(chains) != 1 or len(root.find("worldbody")) != 1:
        raise ValueError("requires one fixed base with a single chain")
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), files)
    original = Onboard(m, robot, mounts)
    return root, files, chains[0], original, m


class _Cameras(Onboard):
    def __init__(self, m, source, reference):
        self.keys = tuple(CAMERAS)
        lenses = {}
        if m.ncam != len(self.keys):
            raise ValueError("unexpected onboard camera count")
        for name, (prefix, native_name) in CAMERAS.items():
            lens = source.cameras[native_name]
            i = m.camera(name).id
            j = lens.camera_id
            if m.body(m.cam_bodyid[i]).name != prefix + lens.parent:
                raise ValueError("camera parent mismatch")
            for attr in (
                "cam_pos",
                "cam_quat",
                "cam_mode",
                "cam_fovy",
                "cam_intrinsic",
                "cam_sensorsize",
                "cam_resolution",
            ):
                if not np.array_equal(getattr(m, attr)[i], getattr(reference, attr)[j]):
                    raise ValueError(f"camera calibration changed: {name} {attr}")
            lenses[name] = replace(
                lens, key=name, parent=prefix + lens.parent, camera_id=i
            )
        self.cameras = MappingProxyType(lenses)


def compile_pair(robot, inst, mounts):
    template, files, original, cameras, ref = _native(robot)
    x = deepcopy(template)
    chains = []
    for section in ("worldbody", "actuator", "equality"):
        x.find(section).clear()
    for side, prefix, position, bit in zip(
        ("left", "right"), ("L/", "R/"), mounts, (rig.LEFT, rig.RIGHT), strict=True
    ):
        x_mm, y_mm, yaw = position
        body = deepcopy(template.find("./worldbody/body"))
        z = float(body.get("pos").split()[2])
        body.set("pos", rig.fmt([x_mm * 0.001, y_mm * 0.001, z]))
        body.set("quat", rig.quat(rig.yaw(yaw)))
        for node in body.iter():
            old = node.get("name")
            if old:
                if node.tag == "camera":
                    name = next(k for k, t in CAMERAS.items() if t == (prefix, old))
                elif node.tag == "site" and old == "right_tcp":
                    name = side + "_tcp"
                else:
                    name = prefix + old
                node.set("name", name)
            if node.tag != "geom":
                continue
            old_type = int(node.get("contype", "0"))
            if old_type in (rig.LEFT, rig.RIGHT):
                # Panda assigns one side bit per jaw. Both opposing jaws already
                # collide on a single unit. Preserve those pairs and add the other unit.
                node.set("contype", str(bit))
                node.set("conaffinity", str(int(node.get("conaffinity")) | rig.HANDS))
        x.find("worldbody").append(body)
        for act in template.find("actuator"):
            copy = deepcopy(act)
            key = prefix + act.get("joint")
            copy.attrib.update(joint=key, name="target/" + key)
            x.find("actuator").append(copy)
        for eq in template.find("equality"):
            copy = deepcopy(eq)
            for key in ("name", "joint1", "joint2"):
                if key in copy.attrib:
                    copy.set(key, prefix + eq.get(key))
            x.find("equality").append(copy)
        chains.append(
            replace(
                original,
                side=side,
                wrist=prefix + original.wrist,
                pads=tuple(prefix + p for p in original.pads),
                joints=tuple(prefix + j for j in original.joints),
            )
        )
    if inst is not None:
        inst.assemble(x)
    m = mj.MjModel.from_xml_string(ET.tostring(x, encoding="unicode"), files)
    for chain in chains:
        for new, old in zip(chain.joints, original.joints, strict=True):
            if not np.array_equal(m.joint(new).range, ref.joint(old).range):
                raise ValueError("joint limits changed")
            a, b = m.actuator("target/" + new), ref.actuator("target/" + old)
            for attr in ("forcerange", "ctrlrange", "gainprm", "biasprm"):
                if not np.array_equal(getattr(a, attr), getattr(b, attr)):
                    raise ValueError("drive changed")
    return m, chains, _Cameras(m, cameras, ref)


def standby(robot, arms, d, postures):
    if postures is None:
        if robot == "piper":
            postures = resolve("dual_piper").standby
        else:
            initial = resolve(robot).standby[0]
            postures = [
                arm.solve(np.array([0.371, y, 0.145]), np.eye(3), initial, restarts=5)
                for arm, y in zip(arms, (0.201, -0.201), strict=True)
            ]
    for arm, pose in zip(arms, postures, strict=True):
        q = np.array(pose, dtype=float)
        if (
            q.shape != arm.low.shape
            or not np.isfinite(q).all()
            or (q < arm.low).any()
            or (q > arm.high).any()
        ):
            raise ValueError("invalid paired standby")
        arm.target(d, q, 0.054, reset=True)
    mj.mj_forward(arms[0].m, d)


def placement(
    task,
    robot,
    *,
    spacing_mm=432.0,
    base_x_mm=None,
    yaw_rad=0.39,
    y_mm=0.0,
    mounts_mm=None,
    standby=None,
):
    if task not in TASKS or robot not in X_MM:
        raise ValueError("expected one of eight two-hand tasks and a single arm")
    if mounts_mm is None:
        x = X_MM[robot] if base_x_mm is None else base_x_mm
        if not np.isfinite(spacing_mm) or spacing_mm <= 0:
            raise ValueError("invalid spacing")
        mounts_mm = (
            (x, y_mm + 0.5 * spacing_mm, -yaw_rad),
            (x, y_mm - 0.5 * spacing_mm, yaw_rad),
        )
    mounts = np.asarray(mounts_mm, dtype=float)
    if mounts.shape != (2, 3) or not np.isfinite(mounts).all():
        raise ValueError("expected two finite [x_mm,y_mm,yaw_rad] rows")
    return mounts, standby
