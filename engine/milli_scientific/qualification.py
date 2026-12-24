"""Commission a workcell with the production rig, without registering a benchmark."""

from dataclasses import asdict
from hashlib import sha256
from math import lcm

import mujoco as mj
import numpy as np
from engine.milli_living.env import physics_id
from engine.milli_living.mesh_audit import audit_meshes
from engine.milli_living.roster import compile_rig
from engine.milli_robots import motion, signals, robot_digest
from engine.milli_robots.protocol import CONTROL_HZ, INTERFACE_VERSION
from milli_eval.common import fingerprint
from .monitor import Monitor
from .evidence import assess


class Bench:
    """Engineering replay host. Instruments provide passive measurements only.

    A fresh instance owns a single episode. The sensor packet contains no
    evidence or world poses. Trial data cannot enter the competitive catalog.
    """

    def __init__(self, robot, instrument, *, hz=50, command="joint"):
        self.robot = robot
        self.command = command
        self.scene = instrument
        pair = getattr(instrument, "pair_installation", None)
        if pair is None:
            self.m, chains, self.rig = compile_rig(robot, instrument)
        else:
            from .workcells.paired import compile_pair, standby
            self.m, chains, self.rig = compile_pair(robot, instrument, pair[0])
        m = self.m
        self.d = d = mj.MjData(m)
        self.arms = tuple(motion.Arm(m, c) for c in chains)
        if hasattr(instrument, "initial"):
            instrument.initial(m, d)
        if pair is None:
            motion.standby(m, d, robot, self.arms)
        else:
            standby(robot, self.arms, d, pair[1])
        instrument.bind(m, d, self.arms)
        self.space = signals.bounds(self.arms, command)
        self.dt_ns = round(m.opt.timestep * 1_000_000_000)
        if (
            hz not in CONTROL_HZ
            or self.dt_ns <= 0
            or 1_000_000_000 % (self.dt_ns * hz)
            or abs(m.opt.timestep * 1e9 - self.dt_ns) > 1e-8
        ):
            raise ValueError("incompatible control and physics clocks")
        self.steps = 1_000_000_000 // (self.dt_ns * hz)
        self.hz = hz
        mj.mj_step(m, d, round(instrument.settle_seconds / m.opt.timestep))
        mj.mj_forward(m, d)
        self._check()
        self.audit = Monitor(
            m,
            d,
            self.arms,
            contacts=instrument.contacts,
            surfaces=instrument.surfaces,
            units=instrument.units,
            read=instrument.read,
        )
        self.audit.boundary(m, d)
        self.actions = []
        # Keep a single pose stream for playback and the independent surface check.
        # Low-rate clients still need at least 50 Hz, including each command boundary.
        self.states = [d.qpos.copy()]
        self.mesh_hz = hz if hz >= 50 else lcm(50, hz)
        if self.mesh_hz != hz:
            self.audit.callback = self._interior_pose
        state = mj.mjtState.mjSTATE_INTEGRATION
        self.initial = np.empty(mj.mj_stateSize(m, state))
        mj.mj_getState(m, d, self.initial, state)
        self.identity = dict(
            version=INTERFACE_VERSION,
            robot=robot,
            robot_sha256=robot_digest(robot),
            engine=mj.__version__,
            compiled=physics_id(m),
            layout=instrument.layout,
            initial_sha256=sha256(self.initial.tobytes()).hexdigest(),
            command=command,
            hz=hz,
            dt_ns=self.dt_ns,
            cameras=self.rig.keys,
            measurement_revision=instrument.revision,
            contacts=[asdict(c) for c in instrument.contacts],
            surfaces=[asdict(p) for p in instrument.surfaces],
        )

        self.audit.run_id = fingerprint(signals.plain(self.identity))

    def _check(self):
        if (
            self.d.warning.number.any()
            or not np.isfinite(self.d.qpos).all()
            or not np.isfinite(self.d.qvel).all()
        ):
            raise FloatingPointError("invalid commissioning run")

    def _interior_pose(self, m, d):
        tick = self.audit.steps + 1
        period = self.steps // (self.mesh_hz // self.hz)
        if tick % period == 0 and tick % self.steps:
            self.states.append(d.qpos.copy())

    def step(self, action):
        action = np.asarray(action, dtype=float)
        commands = motion.commands(
            self.arms, self.d.ctrl, action, self.space, self.command
        )
        motion.advance(
            self.m,
            self.d,
            self.arms,
            commands,
            self.steps,
            on_contact=self.audit.substep,
        )
        self._check()
        self.audit.boundary(self.m, self.d)
        self.actions.append(action.copy())
        self.states.append(self.d.qpos.copy())
        return signals.vector_obs(self.arms, self.d)

    def verdict(self, windows):
        trace = self.audit.trace()
        action_sha256 = fingerprint(np.asarray(self.actions).tolist())
        mesh = audit_meshes(self.m, self.scene, self.arms, self.states, self.mesh_hz)
        geo = trace.bind_geometry(
            dict(
                signals.plain(self.audit.report()),
                action_sha256=action_sha256,
                mesh=signals.plain(mesh),
            )
        )
        expected_ns = self.dt_ns * self.steps * len(self.actions)
        return dict(
            qualification_only=True,
            identity=self.identity,
            geometry=geo,
            physics_ns=expected_ns,
            action_sha256=action_sha256,
            score=assess(windows, trace, geo, expected_ns),
        )
