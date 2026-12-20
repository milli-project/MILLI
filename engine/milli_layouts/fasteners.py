"""Place the feeder, M3 workpiece and key rack. Keep loaded joints intact."""
from dataclasses import replace
from types import SimpleNamespace

import gymnasium as gym
import mujoco as mj
import numpy as np

from precisionbench.clearance import DifferentBore
from precisionbench.servo import Servo
from precisionbench.fasten import FROZEN, M3, TASK

from .sampling import Infeasible, check_head, pose, vec


def build(task, draw, settings, *, variant="nominal"):
    mode = next(name for name, identifier in TASK.items() if identifier == task.task)
    cls = Bench
    if variant != "nominal":
        cls = SocketBench if mode == "undo" else BoreBench
    env = cls(task.protocol(settings), mode=mode, variant=variant)
    try:
        summary = env.arrange(draw)
    except Exception:
        env.close()
        raise
    return env, summary


class Placement:
    def arrange(self, draw):
        from free228 import CENTER, LEG, Hand
        from fastener.pocket import design

        if self.conditional:
            case = FROZEN[draw.seed % len(FROZEN)]
            if case != self.case_id:
                self._compile(case)
        m = self.a.m
        r = draw.rng()
        # Keep the plate at the original location for a loaded thread.
        plate = (m.body("fixture").pos.copy() if self.conditional else
                 r.uniform([.371, -.157, .04], [.459, -.060, .04]))
        feed = r.uniform([.346, -.062, .04], [.456, .055, .04])
        rack = r.uniform([.271, -.123, .04], [.357, .050, .04])
        grip = rack + [CENTER, 0, LEG]
        if (np.linalg.norm(feed - plate) < .058 or
                min(np.linalg.norm(grip[:2] - p[:2]) for p in (feed, plate)) < .061):
            raise Infeasible("rack_spacing")
        check_head(plate * 1000, feed * 1000, grip * 1000)
        hand = Hand(m)
        try:
            for x in (feed + [0, 0, .0022], plate + [0, 0, .0142], grip):
                for z in (0., .026):
                    hand.pose(x + [0, 0, z], .016)
        except (ValueError, ArithmeticError) as exc:
            raise Infeasible("key_reach") from exc
        self.bench = replace(design(draw.seed, "fixture"), plate=tuple(plate), feed=tuple(feed))
        self.rack = rack
        return pose(feed * 1000, plate * 1000, 0, rack_mm=vec(rack * 1000),
                    checkpoint=self.case_id if self.conditional else None)

    def reset(self, *, seed=None, options=None):
        """Use the original actuators, contact witness, control and grading.

        The feed track cannot run a prefix. The two conditional tracks may
        only change the positions of the now-empty return pockets.
        """
        from fastener.baseline import archive
        from fastener.sensing import load
        from free228 import Hand

        gym.Env.reset(self, seed=seed)
        if options:
            raise ValueError("reset overrides disabled")
        self.close()
        self.last = None
        self.cursor = self.presteps = self.idx = 0
        self.fault = ""
        m, d = self.a.m, self.a.d
        if self.conditional:
            x, _, _ = archive(self.case_id, self.mode)
            mj.mj_resetData(m, d)
            load(d, x)
            m.body("feed").pos[:] = self.bench.feed
            m.body("key_holder").pos[:] = self.rack
            self.start_name = f"checkpoint-{self.case_id:03}"
        else:
            # Set the free parts directly at their final stock positions.
            # An intermediate key at the old depot could intersect a new feeder.
            c = self.bench
            mj.mj_resetData(m, d)
            m.body("fixture").pos[:] = c.plate
            m.body("feed").pos[:] = c.feed
            m.body("key_holder").pos[:] = self.rack
            hand = Hand(m)
            m.geom_friction[hand.pad_ids, 0] = c.pad
            d.qpos[8:11] = np.asarray(c.feed) + [0., 0., .002235]
            d.qpos[11:15] = [1., 0., 0., 0.]
            d.qpos[15:18] = self.rack + [0., 0., .00008]
            d.qpos[18:22] = [1., 0., 0., 0.]
            hand.reset(d, np.asarray(c.feed) + [0., 0., .0242], .016)
            self.start_name = "stock"
        self.witness.reset(d)
        if self.conditional:
            empty = [m.body(k).id for k in ("feed", "key_holder")]
            if np.isin(m.geom_bodyid[d.contact.geom], empty).any():
                raise Infeasible("empty_rack_contact")
        self.block = round(.001 / m.opt.timestep)
        self.raw = np.empty((self.servo.period * self.protocol.horizon, self.witness.width))
        self.clock0 = d.time
        self.start_relative = ((d.qpos[8:11] - m.body("fixture").pos) * 1000).tolist()
        self.ended = False
        return self._observe(), {}


class Bench(Placement, M3):
    """Original geometry."""


class BoreBench(Placement, DifferentBore):
    """Free start with a different guide diameter."""


class SocketBench(Placement, M3):
    """Loaded start with an unengaged key and the original guide."""

    def __init__(self, protocol, *, mode, variant):
        from fastener.guide import SOCKET_MM

        if mode != "undo" or variant not in SOCKET_MM or variant == "nominal":
            raise ValueError("socket variants require the M3 undo handoff")
        self.socket = variant
        super().__init__(protocol, mode=mode)
        self.variant = variant

    def _compile(self, idx):
        from fastener.guide import compile_socket
        from fastener.sensing import Native

        m, d = compile_socket(idx, self.socket)
        self.case_id = idx
        self.a = SimpleNamespace(m=m, d=d, a=0, tip="right_tcp", active=slice(0, 8))
        self.servo = Servo(self.a, self.protocol)
        self.action_space = self.servo.action_space
        self.witness = Native(m)
        self.projection = mj.MjData(m)

    def _capture(self):
        from fastener.capture import View, objects
        from fastener.guide import SOCKET_MM

        if self.eye is None:
            p = self.protocol
            kit = dict(objects(self.a.m), socket_af_mm=SOCKET_MM[self.socket])
            self.eye = View(self.a.m, p.width, p.samples, p.render_threads, dict(kit=kit))
        return super()._capture()

    def _finish(self):
        from fastener.guide import SOCKET_MM

        return dict(super()._finish(), socket_af_mm=SOCKET_MM[self.socket])
