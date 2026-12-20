"""Shared SI contact accounting and millimetre drawing helpers."""
import mujoco as mj
import numpy as np
from milli_living.parts import FIXED, HANDS, PART, body, box, cylinder, inertia, table

from ..scene import DARK, GOLD, METAL, paint

BLUE, RED, GREEN = ".035 .34 .76", ".82 .11 .06", ".04 .55 .35"
RUBBER, WHITE, BRASS = ".055 .07 .09", ".92 .95 .97", ".89 .57 .15"
MOVING = dict(category=PART, mask=FIXED | PART | HANDS, mu=.65)


def block(node, name, center, dimensions, color, **kw):
    paint(box(node, name, center, dimensions, **kw), color)


def drum(node, name, center, radius, length, color, **kw):
    paint(cylinder(node, name, center, radius, length, **kw), color)


def cuboid_mass(node, mass, size, center=(0, 0, 0)):
    squared = np.square(size)
    inertia(node, mass, center, np.sqrt((squared.sum()-squared)/12))


class Station:
    category = "workshop"
    control_sampled = True
    distance = .41
    dwell = .2

    def __init__(self, name, level, seed):
        self.task = name
        self.level = level
        self.index = ("easy", "nominal", "hard").index(level)
        self.rng = np.random.default_rng(seed)
        self.origin = np.array([373., -12., 0.])+self.rng.uniform([-8, -12, 0], [8, 12, 0])
        self.layout = dict(origin_mm=self.origin, difficulty=level)
        self.events = []
        self.trace = []
        self.tick = self.still = 0
        self.failure = ""
        self.grasped = False
        self.peak = self.impulse = 0.
        self.configure()

    def point(self, xyz):
        return (self.origin+xyz)*.001

    def assemble(self, root):
        world = root.find("worldbody")
        table(world)
        paint(world.find("geom[@name='desk/top']"), ".39 .45 .49")
        self.build(world, body(world, "station", self.origin))

    def bind(self, m, d, arms):
        self.dt = m.opt.timestep
        self.pads = set(arms[0].pads)
        self.target_id = m.body(self.target).id
        self.robot_roots = {m.body_rootid[arm.link] for arm in arms}
        surface = getattr(self, "grip_surface", None)
        self.grip_id = m.geom(surface).id if surface else None
        self.work = d.body(self.target)
        self.force = np.empty(6)
        self.columns = ["time_s", "x_mm", "y_mm", "z_mm", "grip_N", *self.channels]
        self.setup(m, d)

    def setup(self, m, d):
        pass

    def event(self, name):
        self.events.append(dict(event=name, time_s=self.tick*self.dt))

    def fail(self, name):
        if not self.failure:
            self.failure = name
            self.event(name)

    def local(self):
        return self.work.xpos*1000-self.origin

    def on_contact(self, m, d):
        self.tick += 1
        fingers = set()
        robot_touch = False
        side_contacts = set()
        load = 0.
        self.torque = 0.
        self.supports = set()
        self.support_N = self.support_depth = 0.
        for i, (g, h) in enumerate(d.contact.geom):
            a, b = m.geom_bodyid[g], m.geom_bodyid[h]
            if self.target_id not in (a, b):
                continue
            # MuJoCo reports force on geom 2 in the contact frame.
            sign = 1 if b == self.target_id else -1
            other = g if sign == 1 else h
            pad = m.body_weldid[m.geom_bodyid[other]]
            robot = m.body_rootid[m.geom_bodyid[other]] in self.robot_roots
            if not robot:
                self.support_depth = max(self.support_depth, -d.contact.dist[i]*1000)
            mj.mj_contactForce(m, d, i, self.force)
            if self.force[0] <= 1.e-5:
                continue
            robot_touch |= robot
            if pad in self.pads:
                fingers.add(pad)
                if self.grip_id in (g, h) and self.force[0] >= .01:
                    contact = d.contact[i]
                    normal = self.work.xmat.reshape(3, 3)[:, 1]
                    if abs(contact.frame[:3] @ normal) > .94:
                        side_contacts.add((pad, (contact.pos-self.work.xpos) @ normal > 0))
                load += self.force[0]
                if self.task in ("dial", "index"):
                    contact = d.contact[i]
                    frame = contact.frame.reshape(3, 3).T
                    lever = contact.pos-self.work.xpos
                    self.torque += sign*(np.cross(lever, frame@self.force[:3])
                                         +frame@self.force[3:])[2]
            elif not robot:
                self.supports.add(m.geom(other).name)
                self.support_N += self.force[0]
        self.pinched = fingers == self.pads
        if self.pinched and self.grip_id is not None:
            a, b = self.pads
            self.pinched = any((a, s) in side_contacts and (b, not s) in side_contacts for s in (True, False))
        self.free = not robot_touch
        if self.pinched and not self.grasped:
            self.event("grasp")
            self.grasped = True
        self.peak = max(self.peak, float(load))
        self.impulse += load*self.dt
        xyz = self.local()
        ok, values = self.sample(m, d, xyz)
        self.still = self.still+1 if ok and not self.failure else 0
        self.trace.append((self.tick*self.dt, *xyz, load, *values))

    def measure(self, m, d, dt):
        return dict(success=self.still*self.dt >= self.dwell and not self.failure,
                    failure=self.failure, events=list(self.events), grasped=self.grasped,
                    settled_s=self.still*self.dt, peak_grip_N=self.peak,
                    grip_impulse_Ns=self.impulse, xyz_mm=self.local(), **self.metrics())
