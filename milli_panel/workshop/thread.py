"""Flexible segmented lead with a rigid crimp and an open annular guide."""
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from milli_living.parts import add, body, inertia, shape

from ..scene import paint
from .base import BLUE, BRASS, DARK, GOLD, METAL, MOVING, Station, block, drum


class Thread(Station):
    target = "terminal"
    anchor_z = -9
    channels = ("tip_x_mm", "tip_y_mm", "tip_z_mm", "radial_mm", "bend_deg")
    distance = .44

    def configure(self):
        self.origin[0] += 36
        self.radius = (11., 8.5, 6.5)[self.index]
        self.source = np.array([-78., self.rng.uniform(-16, 16), 12.])
        self.layout.update(source_mm=self.source, eye_radius_mm=self.radius, eye_height_mm=34.,
                           ferrule_radius_mm=4., pitch_mm=13., segments=10, bend_Nm_rad=.002)
        self.instruction = ("夹住蓝色端子，让线缆的金属引头穿过黄色导环并保持。",
                            "Grip the blue terminal, feed the metal cable end through the yellow eye and hold.")
        self.crossed = False
        self.max_bend = 0.

    def build(self, world, base):
        # 24 tangent patches, not a cylinder collider filling the bore.
        block(base, "foot", (0, 0, 4), (36, 66, 8), DARK)
        block(base, "pedestal", (0, 0, 11), (12, 20, 6), METAL)
        r = (20+self.radius)/2
        for i in range(24):
            a = i*np.pi/12
            block(base, f"eye/{i}", (0, r*np.cos(a), 34+r*np.sin(a)),
                  (12, 20-self.radius, 40*np.tan(np.pi/24)), GOLD,
                  Q=Rotation.from_euler("x", a).as_matrix())
        terminal = body(world, self.target, self.origin+self.source, free=True)
        inertia(terminal, .028, (5, 0, 0), (9, 17, 17))
        block(terminal, "sleeve", (0, 0, 0), (28, 24, 24), BLUE, **MOVING)
        turn = Rotation.from_euler("y", np.pi/2).as_matrix()
        drum(terminal, "ferrule", (37, 0, 0), 4., 46., BRASS, Q=turn, **MOVING)
        parent = terminal
        for i in range(10):
            p = (-14, 0, self.anchor_z) if i == 0 else (-13, 0, 0)
            link = body(parent, f"lead/{i}", p)
            inertia(link, .0008, (-6.5, 0, 0), (2.1, 4.4, 4.4))
            add(link, "joint", name=f"bend/{i}", type="ball", stiffness=.002,
                damping=.000035, armature=1.e-7, range=(0, .72))
            paint(shape(link, "capsule", f"jacket/{i}", (-6.5, 0, 0), (3, 6.5),
                        Q=turn, **MOVING), DARK if i%2 else ".12 .17 .24")
            parent = link

    def setup(self, m, d):
        self.bends = [d.joint(f"bend/{i}").qpos for i in range(10)]
        self.previous = self.tip()[0]

    def tip(self):
        return self.local()+60*self.work.xmat.reshape(3, 3)[:, 0]

    def bend(self):
        cosine = min(abs(q[0]) for q in self.bends)
        angle = np.rad2deg(2*np.arccos(min(1., cosine)))
        self.max_bend = max(self.max_bend, angle)
        return angle

    def sample(self, m, d, xyz):
        tip = self.tip()
        radius = np.hypot(tip[1], tip[2]-34)
        bend = self.bend()
        if (self.previous < 0 <= tip[0] and self.pinched and radius+4 <= self.radius
                and self.work.xmat[0] > .96):
            self.crossed = True
            self.event("through_eye")
        self.previous = tip[0]
        if tip[0] < 0:
            self.crossed = False
        ok = (self.crossed and self.pinched and tip[0] >= 18 and xyz[0] < -20
              and radius+4 <= self.radius and np.linalg.norm(self.work.cvel[3:]) < .005)
        return ok, (*tip, radius, bend)

    def metrics(self):
        return dict(through_eye=self.crossed, tip_mm=self.tip(), max_bend_deg=self.max_bend)


class Pull(Thread):
    """Start with a pre-threaded lead and count actual exiting material points."""
    anchor_z = 0
    channels = ("drawn_links", "tail_x_mm", "bend_deg", "eye_normal_N")
    settle_seconds = .4

    def configure(self):
        super().configure()
        self.origin[0] -= 70
        self.source = np.array([34., self.rng.uniform(-1.5, 1.5), 34.])
        self.layout.update(source_mm=self.source, min_links=4)
        self.instruction = ("从支架夹起蓝色端子，向外拉出至少四段线缆，保留线尾在导环另一侧。",
                            "Lift the terminal and draw four more cable segments through the eye. Keep the tail on the far side.")
        self.drawn = set()
        self.peak_eye = 0.
        self.exited = 0

    def build(self, world, base):
        super().build(world, base)
        block(base, "saddle", (34, 0, 11), (28, 32, 22), METAL)

    def setup(self, m, d):
        super().setup(m, d)
        self.jacket = np.array([m.geom(f"jacket/{i}").id for i in range(10)])
        self.eye = {m.geom(f"eye/{i}").id for i in range(24)}
        self.previous = None

    def sample(self, m, d, xyz):
        centers = d.geom_xpos[self.jacket]*1000-self.origin
        x = centers[:, 0]
        if self.previous is not None:
            for i in np.flatnonzero((self.previous < 0) & (x >= 0)):
                radius = np.hypot(centers[i, 1], centers[i, 2]-34)
                if self.pinched and radius+3 <= self.radius+.05:
                    self.drawn.add(int(i))
                    self.event(f"link/{i}")
            for i in np.flatnonzero((self.previous >= 0) & (x < 0)):
                self.drawn.discard(int(i))
        self.previous = x.copy()
        load = 0.
        for idx, (g, h) in enumerate(d.contact.geom):
            if g in self.eye or h in self.eye:
                mj.mj_contactForce(m, d, idx, self.force)
                load += self.force[0]
        self.peak_eye = max(self.peak_eye, load)
        bend = self.bend()
        # Count only material points beyond the exit face, not inside the bore.
        self.exited = sum(1 for i in self.drawn if x[i] >= 6)
        ok = (self.exited >= self.layout["min_links"] and x[-1] < -6 and self.pinched
              and np.linalg.norm(self.work.cvel[3:]) < .005)
        return ok, (self.exited, x[-1], bend, load)

    def metrics(self):
        return dict(drawn_links=self.exited, max_bend_deg=self.max_bend,
                    peak_eye_N=self.peak_eye)
