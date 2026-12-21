"""On-request mounted Cycles frames for panel and workshop evaluation.

The physics clock samples the rig at the usual stride. A policy can read a
camera during its callback, or copy it for later use. Only accessed cameras
are materialized. The observation chain covers proprioception and delivered
pixels, so it is deliberately separate from a fully rendered chain.
"""

import time
from hashlib import sha256
from types import SimpleNamespace

import numpy as np
from milli_living.render import Renderer
from PIL import Image
from precisionbench.core import Harness, fingerprint

from runner.demand import Tap


class Mounted:
    states = None  # The common policy tap uses the protocol's mounted cameras.

    def __init__(self, env, folder):
        self.protocol = env.protocol
        self.folder = folder
        self.env = env
        self.reads = []
        self.render_s = 0.0

    def observe(self):
        env, p = self.env, self.protocol
        if env.idx % p.stride == 0 and not env.fault:
            self.tick = env.ticks
            self.pose = SimpleNamespace(xpos=env.d.xpos.copy(), xquat=env.d.xquat.copy())
            self.cameras = {k["name"]: k for k in env.rig.poses(env.d)}
            self.cache = {}
        self.delivered = {}
        self.deliveries = []
        return dict(env._signals(), exposure_s=np.array([self.tick / p.hz]))

    def read(self, name, delivery):
        start = time.monotonic()
        env, p = self.env, self.protocol
        if name not in self.cache:
            if env.renderer is None:
                env.renderer = Renderer(env.m, env.task.arm, env.scene, p.width, p.samples, p.render_threads)
            rgb = env.renderer.frame(self.pose, self.cameras[name])
            if rgb.shape != (p.width * 3 // 4, p.width, 3) or rgb.dtype != np.uint8:
                raise ValueError("invalid mounted RGB frame")
            if self.folder is not None:
                self.folder.mkdir(parents=True, exist_ok=True)
                Image.fromarray(rgb).save(self.folder / f"{name}-{self.tick}.png")
            self.cache[name] = rgb, sha256(rgb.tobytes()).hexdigest()
        rgb, digest = self.cache[name]
        self.delivered[name] = rgb
        delivery["cameras"].append(name)
        delivery["rgb_sha256"][name] = digest
        self.reads.append(
            {
                "tick": env.idx,
                "exposure_tick": self.tick,
                "camera": name,
                "role": delivery["role"],
                "rgb_sha256": digest,
            }
        )
        self.render_s += time.monotonic() - start
        return rgb


class CameraHarness(Harness):
    def __init__(self, env, policy, skills=None, folder=None):
        if env.backend != "cycles" or not env.protocol.has_rgb:
            raise ValueError("on-demand RGB requires Cycles and an RGB observation")
        self.sensor = Mounted(env, folder)
        super().__init__(
            env,
            Tap(self.sensor, policy, "policy"),
            {k: Tap(self.sensor, v, k) for k, v in (skills or {}).items()},
        )

    def predict(self):
        sensor = self.sensor
        before = sensor.render_s
        super().predict()
        self.inferences[-1] = max(0.0, self.inferences[-1] - (sensor.render_s - before) * 1000)
        if sensor.delivered:
            self.hashes[-1] = fingerprint(dict(self.current, images=sensor.delivered))
        self.events[-1].update(hash=self.hashes[-1], deliveries=sensor.deliveries, ms=self.inferences[-1])

    def run(self, seed):
        self.sensor.reads = []
        self.sensor.render_s = 0.0
        self.env.mounted = self.sensor
        try:
            result = super().run(seed)
            result["config"]["exposure_mode"] = "mounted-on-demand-v1"
            result["rgb_reads"] = self.sensor.reads
            result["rgb_wall_s"] = self.sensor.render_s
            return result
        finally:
            self.env.mounted = None
