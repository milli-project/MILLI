"""Stock MILLI joint interface, measured trajectory and passive instrument support."""

from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from engine.milli_robots import motion, signals
from engine.milli_robots.rig import HANDS, FIXED, PART
from engine.milli_scientific.qualification import Bench

HERE = Path(__file__).resolve().parent
IDENTITY = np.eye(3)


def rot(c, deg):
    return Rotation.from_euler(c, deg, degrees=True).as_matrix()


def fmt(vals):
    return " ".join(f"{x:.13g}" for x in vals)


def quat(R):
    return fmt(np.roll(Rotation.from_matrix(R).as_quat(), 1))


def vec(text):
    return np.fromstring(text, sep=" ")


def mm(p):
    return fmt(np.asarray(p) * 0.001)


def apply_pose(node, p, R=IDENTITY):
    if any(k in node.attrib for k in ("axisangle", "euler", "xyaxes", "zaxis")):
        raise ValueError("convert local orientation to a quaternion first")
    x = vec(node.get("pos", "0 0 0"))
    A = Rotation.from_quat(np.roll(vec(node.get("quat", "1 0 0 0")), -1)).as_matrix()
    node.attrib.update(pos=mm(np.asarray(p) + 1000 * R @ x), quat=quat(R @ A))


def source(path):
    path = HERE / path
    x = ET.parse(path).getroot()
    compiler = x.find("compiler")
    base = path.parent / compiler.get("meshdir", "")
    for asset in x.findall("./asset/texture[@file]"):
        asset.set("file", str(path.parent / asset.get("file")))
    for asset in x.findall("./asset/mesh[@file]"):
        asset.set("file", str(base / asset.get("file")))
    # Each module retains its own defaults. Do not mutate the rig's default class.
    if compiler.get("angle", "degree") == "degree":
        for node in x.findall(".//worldbody//joint"):
            if node.get("type", "hinge") == "hinge" and "range" in node.attrib:
                node.set("range", fmt(np.radians(vec(node.get("range")))))
        for node in x.findall(".//*[@euler]"):
            node.set("quat", quat(rot("XYZ", vec(node.attrib.pop("euler")))))
        assert not x.findall(".//*[@axisangle]")
    return x


def add(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def group(parent, tag):
    item = parent.find(tag)
    return item if item is not None else add(parent, tag)


def install(root, x, sections=("asset", "equality", "contact", "tendon")):
    for tag in sections:
        for node in x.findall(tag + "/*"):
            group(root, tag).append(node)


def stationary(
    parent,
    name,
    p,
    size,
    rgba=".37 .43 .435 1",
    mask=FIXED,
    affinity=HANDS | PART,
    R=IDENTITY,
    **kw,
):
    return add(
        parent,
        "geom",
        type="box",
        name=name,
        pos=mm(p),
        size=mm(np.array(size) / 2),
        quat=quat(R),
        contype=mask,
        conaffinity=affinity,
        group=1,
        rgba=rgba,
        **kw,
    )


def table(root, key, color=".32 .35 .34 1"):
    world = root.find("worldbody")
    from .studio.placement import ORIGIN, DECK
    from .furniture import protect

    xyz = 10 * np.array([ORIGIN[1], -ORIGIN[0], ORIGIN[2]])
    dims = 10 * np.array([DECK[1], DECK[0], DECK[2]])
    if key == "S26":
        color = ".15 .17 .18 1"
    stationary(
        world,
        "desk",
        xyz,
        dims,
        color,
        solref="0.0006 2",
        solimp=".90 .95 .00003",
        friction=".65 .0001 .00001",
    )
    protect(world, key)
    add(
        world,
        "light",
        name="ceiling",
        type="directional",
        pos=".0 -.25 1.45",
        dir=".29 .18 -1",
        diffuse=".62 .62 .59",
        specular=".36 .35 .34",
        castshadow="false",
    )
    add(
        world,
        "light",
        name="window",
        type="directional",
        pos=".6 .7 1",
        dir="-.28 -.42 -1",
        diffuse=".19 .21 .25",
        specular=".16 .16 .17",
        castshadow="false",
    )
    return world


class Fixture:
    settle_seconds = 0.24
    surfaces = ()
    contacts = ()
    units = {}
    robot = "piper"
    revision = "contact-drive-1"

    def bind(self, m, d, arms):
        self.hands = np.isin(m.body_rootid[m.geom_bodyid], [m.body_rootid[a.link] for a in arms])
        self.pads = np.zeros(m.ngeom, dtype=int)
        for i, b in enumerate(p for a in arms for p in a.pads):
            self.pads[m.geom_bodyid == b] = 1 << i
        self.force = np.zeros(6)
        self.body = m.geom_bodyid

    def read(self, m, d):
        return {}

    def touches(self, m, d):
        # (robot geom, other geom, load [N], signed depth [mm]).
        if not d.ncon:
            return
        pairs = d.contact.geom
        for k in np.flatnonzero(self.hands[pairs].any(axis=1)):
            a, b = pairs[k]
            if not self.hands[a]:
                a, b = b, a
            mj.mj_contactForce(m, d, k, self.force)
            yield a, b, float(self.force[0]), -float(d.contact.dist[k]) * 1000


class Trial(Bench):
    """Fast iteration and fully observed execution use identical clocks and actions."""

    def __init__(self, scene, *, full=False, debug=False, log=None):
        super().__init__(scene.robot, scene)
        self.full = full
        self.debug = debug
        self.log = log
        self.aux = np.zeros(len(getattr(scene, "aux", ())))
        self.auxiliary = []
        self.samples = [self.d.qvel.copy()]
        self.ctrls = [self.d.ctrl.copy()]
        self.feedback = signals.vector_obs(self.arms, self.d)
        self.observations = [np.concatenate(tuple(self.feedback.values()))]
        self.events = []
        self.captures = []
        self.dense = []
        if full:
            self.audit.callback = self.sample
        self.record("standby")

    def sample(self, m, d):
        self.dense.append(d.qpos.copy())

    def act(self, action):
        # S19 has a galvanometer coil isolated from the mechanics. Derive its sampled
        # input from the last real contact. Recompute even when re-integrating a log.
        if hasattr(self.scene, "transduce"):
            self.aux = self.scene.transduce(self.m, self.d)
        if len(self.aux):
            self.d.ctrl[self.scene.aux] = self.aux
        self.auxiliary.append(self.aux.copy())
        if self.full:
            self.feedback = super().step(action)
        else:
            commands = motion.commands(
                self.arms, self.d.ctrl, np.asarray(action), self.space, self.command
            )
            motion.advance(self.m, self.d, self.arms, commands, self.steps)
            self._check()
            self.audit.boundary(self.m, self.d)
            self.feedback = signals.vector_obs(self.arms, self.d)
            self.actions.append(action.copy())
            self.states.append(self.d.qpos.copy())
        self.samples.append(self.d.qvel.copy())
        self.ctrls.append(self.d.ctrl.copy())
        self.observations.append(np.concatenate(tuple(self.feedback.values())))
        if self.d.qfrc_applied.any() or self.d.xfrc_applied.any():
            raise RuntimeError("external drive")
        return self.feedback

    def record(self, label, **vals):
        info = dict(tick=len(self.actions), event=label, **vals)
        self.events.append(info)
        if self.debug:
            m, d = self.m, self.d
            hand = ", ".join(
                f"{(arm.pose(d)[0] * 1000).round(2)} / {arm.read(d)[-1] * 1000:.3f}"
                for arm in self.arms
            )
            contact = sorted(
                {
                    m.geom(j).name or str(j)
                    for i, j, f, depth in self.scene.touches(m, d)
                    if f > 1e-5
                }
            )
            print(
                f"{len(self.actions) / self.hz:6.2f}",
                label,
                hand,
                contact[:4],
                self.scene.status(m, d),
                flush=True,
            )
            if self.audit.violation:
                print("VIOLATION", self.audit.violation, flush=True)


def ease(t):
    return t * t * t * (10 + t * (-15 + 6 * t))


def mix(A, B, t):
    return Rotation.from_rotvec(t * Rotation.from_matrix(B @ A.T).as_rotvec()).as_matrix() @ A


class Servo:
    """Reference uses measured proprioception, public set-up dimensions and calibrated instruments.
    All IK calls use a private scratch MjData. The selected robots already compensate their own weight.
    Cartesian lengths are in mm. The rig's API consumes SI joint targets at 50 Hz.
    """

    def __init__(self, trial):
        self._act = trial.act
        from .camera import capture
        from .gates import profile as exposure

        self.profile = lambda tag: exposure(trial, tag)
        self.photo = lambda *a, **kw: capture(trial, *a, **kw)
        if trial.scene.key == "S26":
            # Public indicated load from the displacement transducer, to 0.01 g.
            self.grams = lambda: round(
                float(-4.0e7 * trial.d.sensor("instrument/jointpos/z").data[0] / 9.81), 2
            )
        self.note = trial.record
        self.initialize(trial.arms, trial.hz, trial.feedback)

    def initialize(self, chains, hz, feedback):
        self.chains = chains
        self.n = len(self.chains)
        self.hz = hz
        self.obs = feedback
        self.joints = list(np.split(self.obs["target_q"].copy(), self.n))
        self.q = [q.copy() for q in self.joints]
        self.gap = 1000 * self.obs["target_gripper"].copy()
        self.bias = [np.zeros_like(q) for q in self.q]
        self.targets = [self.pose(i) for i in range(self.n)]

    def actual(self, i=0):
        return np.split(self.obs["q"], self.n)[i]

    def pose(self, i=0):
        p, A = self.chains[i].at(self.actual(i))
        return p * 1000, A

    def opening(self, i=0):
        return self.obs["gripper"][i] * 1000

    def tick(self):
        action = np.concatenate([np.r_[q, g * 0.001] for q, g in zip(self.joints, self.gap)])
        self.obs = self._act(action)

    def cart(self, i, p, R, gap=None):
        arm = self.chains[i]
        q = arm.solve(np.asarray(p) * 0.001, R, self.q[i])
        self.q[i] = q
        self.joints[i] = np.clip(q + self.bias[i], arm.low, arm.high)
        self.targets[i] = (np.asarray(p, dtype=float), R)
        if gap is not None:
            self.gap[i] = gap

    def wait(self, seconds=0.2, name=None):
        for _ in range(round(self.hz * seconds)):
            self.tick()
        if name:
            self.note(name)

    def settle(self, seconds=0.26, i=0, name=None, gain=0.25):
        # Low-bandwidth integral correction at rest. Limit accumulation during seating.
        for k in range(round(self.hz * seconds)):
            if k >= 4:
                error = self.q[i] - self.actual(i)
                self.bias[i] = np.clip(self.bias[i] + gain * error, -0.00055, 0.00055)
                self.cart(i, *self.targets[i])
            self.tick()
        if name:
            self.note(name)

    def path(self, seconds, fn, i=0, name=None):
        n = max(1, round(self.hz * seconds))
        for t in np.arange(1, n + 1) / n:
            self.cart(i, *fn(ease(t)))
            self.tick()
        if name:
            self.note(name)

    def move(self, p=None, seconds=0.42, R=None, gap=None, i=0, name=None):
        p0, R0 = self.targets[i]
        p1 = p0 if p is None else np.asarray(p)
        g = self.gap[i]
        self.path(
            seconds,
            lambda t: (
                p0 + t * (p1 - p0),
                R0 if R is None else mix(R0, R, t),
                None if gap is None else g + t * (gap - g),
            ),
            i,
            name,
        )

    def pinch(self, gap, seconds=0.18, i=0, name=None):
        self.move(seconds=seconds, gap=gap, i=i)
        self.wait(0.08, name)

    def require_grip(self, lower, upper, i=0):
        measured = self.opening(i)
        if not lower <= measured <= upper:
            raise RuntimeError(f"unexpected pinch {measured:.4f} mm")
        self.note("grasp-confirmed", arm=i, actual_mm=measured)

    def track(self, seconds, fn, i=0, name=None, ff=1.0, corr=0.0, pre=0.0):
        """Time-scaled IK path. Account for the factory position servo's viscous lag.
        Each new command can be corrected against the previous encoder reading.
        """
        n = max(2, round(seconds * self.hz))
        a = self.chains[i]
        poses = [fn(ease(t)) for t in np.linspace(0.0, 1.0, n + 1)]
        qs = [self.q[i].copy()]
        for p, R in poses[1:]:
            qs.append(a.solve(p * 0.001, R, qs[-1]))
        model = a.m
        u = model.actuator_biasprm[a.act[:-2]]
        kv = (model.dof_damping[a.dofs[:-2]] - u[:, 2]) / (-u[:, 1])
        qs = np.asarray(qs)
        vel = np.gradient(qs, axis=0) * self.hz
        vel[[0, -1]] = 0.0
        acc = np.gradient(vel, axis=0) * self.hz
        for k in range(1, n + 1):
            err = qs[k - 1] - self.actual(i)
            goal = qs[k] + self.bias[i] + ff * kv * vel[k] + corr * np.clip(err, -0.001, 0.001)
            if pre:
                # Inverse dynamics on nonintegrating scratch data. Own gravity is compensated.
                w = a.work
                w.qpos[a.qpos[:-2]] = qs[k]
                w.qvel[a.dofs[:-2]] = vel[k]
                w.qacc[a.dofs[:-2]] = acc[k]
                mj.mj_kinematics(model, w)
                mj.mj_comPos(model, w)
                mj.mj_comVel(model, w)
                inertial = np.zeros(model.nv)
                mj.mj_rne(model, w, 1, inertial)
                w.qvel[:] = 0.0
                w.qacc[:] = 0.0
                mj.mj_comVel(model, w)
                stat = np.zeros_like(inertial)
                mj.mj_rne(model, w, 0, stat)
                goal += pre * (inertial - stat)[a.dofs[:-2]] / (-u[:, 1])
            self.q[i] = qs[k]
            self.joints[i] = np.clip(goal, a.low, a.high)
            self.targets[i] = poses[k]
            self.tick()
        if name:
            self.note(name)
