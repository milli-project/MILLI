"""Opt-in Scientific environments over the same measured Session as the reference controls.

One public action clock drives all six platforms. The 2 kHz event history remains
on the evaluator side. Historical Protocol v2 scorecards do not consume these reports.
"""

from collections.abc import Mapping
from dataclasses import asdict, dataclass
from pathlib import Path
from contextlib import ExitStack
from tempfile import TemporaryDirectory, mkdtemp
from copy import deepcopy, copy
from hashlib import sha256
import json

import numpy as np
import mujoco as mj
from gymnasium import spaces
from engine.milli_robots import motion, signals, resolve, robot_digest
from engine.milli_robots.protocol import protocol as make_protocol
from milli_layouts.sampling import check_seed, fresh_seed
from .session import Session
from .grading import load
from .measurement import measured
from .camera import render as robot_rgb
from .recording import save_exposure, save_record


INSTRUCTIONS = json.loads(Path(__file__).with_name("instructions.json").read_text(encoding="utf8"))


@dataclass(frozen=True)
class Case:
    key: str
    task: str
    arm: str
    name: str
    domain: str = "scientific"
    paired: bool = False

    @property
    def cameras(self):
        if self.paired:
            from .paired import CAMERAS
            return tuple(CAMERAS)
        return tuple(resolve(self.arm).cameras)

    def open(self, **settings):
        return Environment(self, **settings)


class ImageSet(Mapping):
    """Deferred calibrated cameras bound to a specific exposure, even after later steps."""

    def __init__(self, shot):
        self.shot = shot

    def __getitem__(self, k):
        if k not in self.shot.names:
            raise KeyError(k)
        return self.shot.pixels()[k].copy()

    def __iter__(self):
        return iter(self.shot.names)

    def __len__(self):
        return len(self.shot.names)


class ObservationSpace(spaces.Dict):
    """Gymnasium expects dict and would otherwise reject a deferred camera mapping."""

    def contains(self, packet):
        if isinstance(packet, dict) and isinstance(packet.get("images"), ImageSet):
            packet = {**packet, "images": dict(packet["images"])}
        return super().contains(packet)


class Shot:
    def __init__(self, env):
        self.env = env
        self.names = env.protocol.cameras
        self.serial = env.serial
        self.tick = env.idx
        self.saved = copy(env._trial.d) if env.lazy else None
        self.rgb = None

    def pixels(self):
        owner = self.env
        if owner.serial != self.serial or owner.closed:
            raise RuntimeError("expired RGB observation")
        if self.rgb is None:
            b = owner._trial
            d = self.saved if self.saved is not None else b.d
            w = owner.protocol.width
            active = getattr(b.scene, "active", None)
            self.rgb = robot_rgb(
                b.m, d, self.names, (w, w * 3 // 4), lit=active(b.m, d) if active else None
            )
            if owner.out is not None:
                save_exposure(owner, self.tick, d, self.rgb)
            self.saved = None
            owner._rgb_hashes[self.tick] = {
                k: sha256(a.tobytes()).hexdigest() for k, a in self.rgb.items()
            }
            if owner._outcome is not None:
                owner._persist_receipts()
        return self.rgb

    def packet(self):
        return ImageSet(self) if self.env.lazy else {k: p.copy() for k, p in self.pixels().items()}


def interface_for(case, proto, space, b):
    # Keep the shared robot definitions and Protocol v2 robot fingerprints untouched.
    arms = tuple(a.side for a in b.arms)
    mounted = ("left", "right") if case.paired or resolve(case.arm).dual else ("right",)
    if arms != mounted:
        raise ValueError("Scientific active arm order")
    cal = signals.calibration(b.m, b.rig, b.arms, proto)
    units = {
        "joint": "rad/m",
        "pose_base": "m/xyzw/m",
        "delta_base": "m/rad/m",
        "delta_tool": "m/rad/m",
    }
    cal.update(
        robot_sha256=robot_digest(case.arm),
        units=units[proto.command],
        wrist="both" if len(arms) == 2 else "wrist",
    )
    if set(cal["cameras"]) != set(proto.cameras):
        raise ValueError("configured camera absent from rig")
    cal["calibration_sha256"] = sha256(
        json.dumps(cal, sort_keys=True, allow_nan=False).encode()
    ).hexdigest()
    return signals.Interface(
        case.task,
        case.arm,
        proto.start,
        proto.hz,
        proto.horizon,
        proto.observation,
        tuple(proto.cameras),
        proto.command,
        proto.maximum_chunk,
        tuple(space.low.tolist()),
        tuple(space.high.tolist()),
        cal,
        ("both" if len(arms) == 2 else "single"),
        case.task,
        mounted,
        arms,
        case.arm,
    )


class Environment:
    """milli.robot/1 adapter with explicit instrument readouts and terminal verification.

    Supplying out keeps each reset in its own new directory. Without it, the evidence
    is temporary and expires on reset/close. Only finish or the horizon grades a run.
    """

    def __init__(
        self,
        case,
        *,
        out=None,
        variant=None,
        spatial=None,
        on_demand=False,
        horizon=None,
        hz=50,
        width=640,
        views="mounted",
        hand="auto",
        cameras=None,
        start="feed",
        cycles=0,
        **settings,
    ):
        if start != "feed" or hand != "auto" or hz != 50:
            raise ValueError("Scientific uses the registered initial pose, hands and 50 Hz clock")
        if settings.get("reward", "sparse") != "sparse":
            raise ValueError("Scientific supports terminal sparse reward")
        if type(on_demand) is not bool:
            raise TypeError("on_demand must be a boolean")
        if type(cycles) is not int or cycles < 0 or cycles > 512:
            raise ValueError("invalid Cycles sample count")
        if variant is not None and not isinstance(variant, dict):
            raise ValueError("variant must be a mapping")
        if isinstance(cameras, str):
            raise TypeError("camera names must be a sequence")
        cams = case.cameras if cameras is None else tuple(cameras)
        if not set(cams) <= set(case.cameras):
            raise ValueError("Use image(name) for dedicated scientific sensors")
        self.protocol = make_protocol(
            start, cams, 120, hz=hz, width=width, horizon=horizon, views=views, hand=hand, **settings
        )
        if on_demand and not self.protocol.has_rgb:
            raise ValueError("on_demand requires RGB")
        self.lazy = on_demand
        self.out = Path(out).resolve() if out is not None else None
        self.task = case
        self.variant = deepcopy(variant)
        self.spatial = spatial
        self.cycles = cycles
        self.closed = False
        self.serial = 0
        self.seed = None
        self._trial = None
        self._slot = None
        self._outcome = None
        self._shot = None
        self._rgb_hashes = {}

    def _check(self, active=False):
        if self.closed:
            raise RuntimeError("closed environment")
        if self._trial is None:
            raise RuntimeError("call reset before interacting")
        if active and self._outcome is not None:
            raise RuntimeError("finished episode")

    def _release(self):
        if self._slot is not None:
            self._slot.close()
        self._slot = None
        self._sensor = None
        self._trial = None
        self._shot = None
        self._outcome = None
        self._rgb_hashes = {}
        self._camera_poses = {}
        self._public_calls = []

    def close(self):
        if self.closed:
            return
        self._release()
        self.closed = True

    def reset(self, *, seed=None, options=None):
        if self.closed:
            raise RuntimeError("closed environment")
        if options:
            raise ValueError("Scientific initial conditions belong in variant")
        seed = check_seed(seed) if seed is not None else fresh_seed(self.seed)
        self._release()
        self.serial += 1
        self.seed = seed
        with ExitStack() as stack:
            if self.out is None:
                root = Path(stack.enter_context(TemporaryDirectory(prefix="milli-scientific-")))
            else:
                self.out.mkdir(parents=True, exist_ok=True)
                root = Path(mkdtemp(prefix=f"{self.task.key}-{self.serial:03d}-", dir=self.out))
            sensor = stack.enter_context(
                Session(self.task.key, root, seed=seed, variant=self.variant, cycles=self.cycles,
                        robot=self.task.arm, spatial=self.spatial, paired=self.task.paired)
            )
            b = sensor._b
            if b.hz != self.protocol.hz or b.scene.robot != self.task.arm:
                raise ValueError("registration and simulation disagree")
            self._sensor = sensor
            self._trial = b
            self.path = root
            task = self.task.key
            self._prompt = INSTRUCTIONS[task][self.protocol.language]
            if "{target}" in self._prompt:
                self._prompt = self._prompt.format(
                    target=format(sensor.instruction["layout"]["target"], "g")
                )
            self._space = signals.bounds(b.arms, self.protocol.command)
            self._port = interface_for(self.task, self.protocol, self._space, b)
            self.manifest = dict(
                task=self.task.task,
                seed=seed,
                model_sha=b.identity["compiled"],
                registration=self.task.key,
                setup_options=deepcopy(b.setup_options),
                installation=deepcopy(b.scene.layout.get("installation")),
                mode="engineering",
            )
            result = self._observe()
            self._slot = stack.pop_all()
        return result, {}

    @property
    def idx(self):
        self._check()
        return len(self._trial.actions)

    @property
    def action_space(self):
        self._check()
        return deepcopy(self._space)

    @property
    def observation_space(self):
        self._check()
        space = signals.observation_space(self._signals(), self.protocol)
        return ObservationSpace(list(space.spaces.items())) if self.lazy else space

    @property
    def control_hand(self):
        return self.interface().control_hand

    @property
    def instruction(self):
        self._check()
        return self._sensor.instruction

    def interface(self):
        self._check()
        return deepcopy(self._port)

    def specification(self):
        self._check()
        return dict(
            version=self._port.version,
            task=self.task.task,
            arm=self.task.arm,
            protocol=asdict(self.protocol),
            random_layout=deepcopy(self.manifest),
            simulator="mujoco-" + mj.__version__,
        )

    def forward(self, q, side=None):
        self._check()
        return motion.forward(self._trial.arms, q, side)

    def _signals(self):
        proto, b = self.protocol, self._trial
        packet = {"instruction": self._prompt, "time_s": np.array([self.idx / 50])}
        if proto.observation != "rgb":
            packet.update({key: a.copy() for key, a in b.feedback.items()})
        if proto.observation == "state":
            d = b.d
            packet.update(
                qpos=d.qpos.copy(),
                qvel=d.qvel.copy(),
                body_xyz=d.xpos.copy(),
                body_xyzw=np.roll(d.xquat, -1, axis=-1),
            )
        return packet

    def _observe(self):
        packet = self._signals()
        if self.protocol.has_rgb:
            if self._shot is None or self.idx - self._shot.tick >= self.protocol.stride:
                self._shot = Shot(self)
            packet["images"] = self._shot.packet()
            packet["exposure_s"] = np.array([self._shot.tick / 50])
        return packet

    def observe(self):
        """Read the current observation after an instrument cycle without advancing time."""
        self._check()
        return self._observe()

    def render(self):
        self._check()
        if self._shot is None:
            raise RuntimeError("RGB observations disabled")
        return {k: a.copy() for k, a in self._shot.pixels().items()}

    def instrument(self):
        """Public meter displays, where fitted. No private contact or evaluation channels."""
        self._check(True)
        packet = self._sensor.observe()
        return deepcopy({k: packet[k] for k in ("tick", "display", "grams") if k in packet})

    def image(self, name="head"):
        self._check(True)
        return self._sensor.image(name)

    def _reserve(self, count):
        self._check(True)
        if self.idx + count > self.protocol.horizon:
            raise ValueError("cycle exceeds the remaining horizon")

    def _boundary(self):
        if self.idx == self.protocol.horizon:
            self.finish()

    def profile(self):
        """S05 profile cycle. Two physical screen exposures span 116 controller intervals."""
        self._reserve(116)
        pair = self._sensor.profile()
        self._public_calls.append(dict(op='profile', tick=self.idx))
        if self.protocol.has_rgb:
            self._observe()
        self._boundary()
        return pair

    def challenge(self):
        """Fixed load cycle for S03, S17 or S22. Its 24 intervals count against the same budget."""
        self._reserve(24)
        self._sensor.challenge()
        self._public_calls.append(dict(op='challenge', tick=self.idx))
        obs = self._observe()
        self._boundary()
        return obs

    def step(self, action):
        self._reserve(1)
        proto, b = self.protocol, self._trial
        original = np.asarray(action, dtype=np.float64).copy()
        u = original
        if proto.command != "joint":
            commands = motion.commands(b.arms, b.d.ctrl, u, self._space, proto.command)
            u = np.concatenate([np.r_[q, gap] for q, gap in commands])
        self._sensor.step(u)
        self._public_calls.append(dict(op='step', tick=self.idx, action=original.tolist()))
        packet = self._observe()
        self._boundary()
        success = bool(self._outcome and self._outcome["strict"])
        return packet, float(success), success, not success and self._outcome is not None, {}

    def report(self):
        self._check()
        if self._outcome is not None:
            return deepcopy(self._outcome)
        return dict(
            task=self.task.task,
            mode="engineering",
            elapsed_s=self.idx / 50,
            dt=0.0005,
            ticks=self.idx * 40,
            finished=False,
            success=False,
            strict=False,
        )

    def finish(self):
        self._check()
        if self._outcome is not None:
            return self.report()
        if not self.idx:
            raise ValueError("no commands")
        result = self._sensor.finish()
        record = json.loads((self.path / "episode.json").read_bytes())
        measured_value = measured(
            self.task.key, record["evaluation"], load(self.path / "measure.npz")
        )
        result_ok = result["success"] and measured_value["within_bound"] is True
        verdict = dict(
            self.report(),
            finished=True,
            strict=result_ok,
            success=result_ok,
            task_complete=record["evaluation"]["pass_task"],
            score=record["evaluation"],
            geometry=record["geometry"],
            mesh=record["mesh"],
            measurement=measured_value,
            state=result["state"],
            command=self.protocol.command,
            action_hash=record["action_hash"],
            control_hz=50,
            physics_hz=2000,
            mesh_hz=50,
        )
        self._outcome = signals.plain(verdict)
        self._persist_receipts()
        return self.report()

    def _persist_receipts(self):
        if self.out is not None:
            save_record(
                self,
                dict(
                    report=self._outcome,
                    spec=self.specification(),
                    interface=asdict(self._port),
                    camera_receipts=self._rgb_hashes,
                ),
            )
