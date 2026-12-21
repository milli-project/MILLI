"""Reuse MILLI motion, control, collision and mesh checks with MuJoCo or Cycles sensor views."""
import hashlib
import json

import mujoco as mj
import numpy as np
from engine.milli_robots import robot_digest
from milli_living.env import Everyday
from engine.milli_robots import signals


class Cameras:
    def __init__(self, m, width):
        m.vis.global_.offwidth = width
        m.vis.global_.offheight = width*3//4
        m.vis.headlight.active = 1
        m.vis.headlight.ambient[:] = [.5, .5, .5]
        self.renderer = mj.Renderer(m, width=width, height=width*3//4)
        self.opt = mj.MjvOption()
        self.opt.geomgroup[:] = [1, 1, 1, 0, 0, 0]
        self.opt.sitegroup[:] = 0

    def image(self, d, camera):
        self.renderer.update_scene(d, camera=camera, scene_option=self.opt)
        return self.renderer.render()

    def observe(self, d, rig):
        return {k: self.image(d, v.camera_id) for k, v in rig.cameras.items()}

    def close(self):
        self.renderer.close()


class PanelEnv(Everyday):
    backend = "mujoco"
    mounted = None

    def _observe(self):
        if self.mounted is not None:
            return self.mounted.observe()
        return super()._observe()

    def prepare(self, seed=None):
        seed = super().prepare(seed)
        self.manifest["sampler"] = self.task.version
        if self.protocol.has_rgb and self.backend == "mujoco":
            self.renderer = Cameras(self.m, self.protocol.width)
        return seed

    def specification(self):
        spec = dict(super().specification(), version=self.task.version, renderer=self.backend)
        if self.backend == "cycles":
            from engine.visual_profile import stamp
            spec["visual_profile"] = stamp() or "legacy"
        return spec

    def interface(self):
        self._require()
        p = self.protocol
        sides = tuple(a.side for a in self.arms)
        cal = signals.calibration(self.m, self.rig, self.arms, p)
        units = dict(joint="rad/m", pose_base="m/xyzw/m", delta_base="m/rad/m", delta_tool="m/rad/m")
        cal.update(robot_sha256=robot_digest(self.task.arm), units=units[p.command],
                   wrist="both" if len(sides) == 2 else "wrist")
        cal["calibration_sha256"] = hashlib.sha256(json.dumps(cal, sort_keys=True).encode()).hexdigest()
        return signals.Interface(self.task.task, self.task.arm, p.start, p.hz, p.horizon,
                                 p.observation, p.cameras, p.command, p.maximum_chunk,
                                 tuple(self._bounds.low), tuple(self._bounds.high), cal,
                                 "both" if len(sides) == 2 else "single",
                                 self.task.task, sides, sides, self.task.arm)

    def contact_trace(self):
        self._require(reset=True)
        columns = np.asarray(self.scene.columns)
        samples = np.asarray(self.scene.trace, dtype=float).reshape(-1, len(columns))
        if len(samples) != self.collision.steps or not np.isfinite(samples).all():
            raise FloatingPointError("invalid panel trace")
        return dict(columns=columns, samples=samples, hz=round(1/self.m.opt.timestep),
                    model_sha=self.manifest["model_sha"])

    def freeze_exposure(self):
        if self.backend == "cycles":
            return super().freeze_exposure()
        # The native renderer needs a complete MjData. Capture before the next step.
        images = self._capture()
        return lambda: images
