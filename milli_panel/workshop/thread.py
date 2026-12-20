"""Flexible segmented lead with a rigid crimp and an open annular guide."""
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from milli_living.parts import FIXED, HANDS, PART, add, body, inertia, shape
from engine.milli_robots.rig import quat

from ..scene import paint
from .base import BLUE, BRASS, DARK, GOLD, METAL, MOVING, Station, block, drum


# SI material parameters adapted from engine/ethernet/cord.py. The jacket is
# 6 mm here. Like MILLI's UTP model these are study values, not measurements.
N, PITCH, JACKET = 10, 13., 3.   # count and mm
LINE_DENSITY, EI = .029, .00016  # kg/m, N m²
DAMPING, ARMATURE = .000055, 2.8e-8
K = EI/(PITCH*.001)
SECTORS = 24
BORE_HALF = 6.
CHAMFER = 1.
HEIGHT = 34.
FERRULE = 4.
NORMALS = np.column_stack((np.cos(np.arange(SECTORS)*2*np.pi/SECTORS),
                           np.sin(np.arange(SECTORS)*2*np.pi/SECTORS)))
AXIS = np.array([0., HEIGHT])
PLANES = np.array([-BORE_HALF, 0., BORE_HALF])
CONTACT_TOL = .05  # mm of compliant contact at the bore


def traverse(previous, current, stages, clearance, pinched):
    """Advance a marker only as it crosses the entry, middle, then exit.

    A marker already in the ring at reset is never awarded free progress.
    Reverse crossings undo progress. Skipping an entire gate is invalid.
    """
    if not pinched:
        stages.fill(0)
        return
    before = np.searchsorted(PLANES, previous[:, 0], side="right")
    after = np.searchsorted(PLANES, current[:, 0], side="right")
    for i in np.flatnonzero(before != after):
        if before[i] == after[i]+1:
            stages[i] = min(stages[i], after[i])
        elif before[i] == stages[i] and after[i] == before[i]+1:
            face = PLANES[before[i]]
            frac = (face-previous[i, 0])/(current[i, 0]-previous[i, 0])
            yz = previous[i, 1:] + frac*(current[i, 1:]-previous[i, 1:])
            lead = CHAMFER if face else 0.
            fits = np.max(NORMALS@(yz-AXIS)) <= clearance+lead+CONTACT_TOL
            stages[i] = after[i] if fits else 0
        else:
            stages[i] = 0


def shank_clearance(tip, direction, radius):
    """Minimum clearance of the tilted ferrule through both throat edges."""
    if direction[0] <= 0:
        return -FERRULE
    slope = NORMALS@(direction[1:]/direction[0])
    # An oblique section of a round shank is an ellipse. Its support along
    # each facet normal is r * sqrt(1+slope²). The axial extrema are at lips.
    middle = NORMALS@(tip[1:]-AXIS) - tip[0]*slope
    support = FERRULE*np.hypot(1., slope)
    return radius-np.max(middle+support+(BORE_HALF-CHAMFER)*np.abs(slope))


def linked(points, radius):
    """Check a single oriented crossing of the actual cable polyline inside the eye."""
    x = points[:, 0]
    cuts = np.flatnonzero((x[:-1] >= 0) != (x[1:] >= 0))
    if len(cuts) != 1 or x[0] <= BORE_HALF or x[-1] >= -BORE_HALF:
        return False
    i = cuts[0]
    fraction = x[i]/(x[i]-x[i+1])
    yz = points[i, 1:]+fraction*(points[i+1, 1:]-points[i, 1:])
    return np.max(NORMALS@(yz-AXIS))+JACKET <= radius+CONTACT_TOL


def eye_sector(radius):
    """A convex trapezoidal sector with a 45-degree lead-in on both lips."""
    half_angle = np.tan(np.pi/SECTORS)
    vertices = [(sign*x, r, side*r*half_angle)
                for x, r in ((BORE_HALF, 20.), (BORE_HALF, radius+CHAMFER),
                             (BORE_HALF-CHAMFER, radius))
                for sign in (-1, 1) for side in (-1, 1)]
    return np.asarray(vertices).ravel()*.001


def terminal_mass(terminal):
    # A 24 g moulded block and a 4 g thin-wall crimp. Compute centre of mass
    # and principal radii with the parallel-axis theorem, in the drawing frame.
    sleeve, crimp, offset = .024, .004, 37.
    mass = sleeve+crimp
    x = crimp*offset/mass
    radial = 4.**2+3.6**2
    axial = (sleeve*24.**2/6+crimp*radial/2)/mass
    transverse = (sleeve*((28.**2+24.**2)/12+x*x)
                  +crimp*((3*radial+46.**2)/12+(offset-x)**2))/mass
    inertia(terminal, mass, (x, 0, 0), np.sqrt((axial, transverse, transverse)))


class Thread(Station):
    target = "terminal"
    grip_surface = "sleeve"
    settle_seconds = .4
    channels = ("tip_x_mm", "tip_y_mm", "tip_z_mm", "radial_mm", "bend_deg", "eye_normal_N")
    distance = .44

    def configure(self):
        self.origin[0] += 36
        self.radius = (11., 8.5, 6.5)[self.index]
        self.source = np.array([-78., self.rng.uniform(-16, 16), 12.])
        self.layout.update(source_mm=self.source, eye_radius_mm=self.radius, eye_height_mm=34.,
                           ferrule_radius_mm=FERRULE, pitch_mm=PITCH, segments=N, bend_Nm_rad=K,
                           jacket_radius_mm=JACKET, line_density_kg_m=LINE_DENSITY,
                           EI_Nm2=EI, damping_Nms_rad=DAMPING, chamfer_mm=CHAMFER,
                           sector_count=SECTORS, bore_length_mm=2*BORE_HALF)
        self.instruction = ("夹住蓝色端子，让线缆的金属引头穿过黄色导环并保持。",
                            "Grip the blue terminal, feed the metal cable end through the yellow eye and hold.")
        self.crossed = False
        self.max_bend = self.peak_eye = self.peak_penetration = 0.

    def assemble(self, root):
        assets = root.find("asset")
        if assets is None:
            assets = add(root, "asset")
        add(assets, "mesh", name="eye/sector", vertex=eye_sector(self.radius))
        super().assemble(root)

    def build(self, world, base):
        # The sectors share radial faces; no stacked boxes at the bore.
        block(base, "foot", (0, 0, 4), (30, 66, 8), DARK)
        block(base, "pedestal", (0, 0, 11), (12, 20, 6), METAL)
        for side in (-1, 1):
            drum(base, f"mount/{side}", (0, 26*side, 9), 3., 2., METAL)
        for i in range(SECTORS):
            R = Rotation.from_euler("x", i*2*np.pi/SECTORS).as_matrix()
            paint(add(base, "geom", name=f"eye/{i}", type="mesh", mesh="eye/sector",
                      pos=(0., 0., HEIGHT*.001), quat=quat(R), mass=0, contype=FIXED,
                      conaffinity=PART | HANDS, friction=(.32, .0003, .00002), condim=4,
                      solref=(.0015, 1), solimp=(.96, .999, .00012)), GOLD)
        terminal = body(world, self.target, self.origin+self.source, free=True)
        terminal_mass(terminal)
        block(terminal, "sleeve", (0, 0, 0), (28, 24, 24), BLUE, **MOVING)
        turn = Rotation.from_euler("y", np.pi/2).as_matrix()
        drum(terminal, "ferrule", (37, 0, 0), FERRULE, 46., BRASS, Q=turn, **MOVING)
        parent = terminal
        # Match the mass of a cylinder of length PITCH. The capsule ends
        # overlap at the hinges only for contact continuity, not for inertia.
        mass = LINE_DENSITY*PITCH*.001
        transverse = PITCH**2/12+JACKET**2/4
        radii = np.sqrt((JACKET**2/2, transverse, transverse))
        center = (-PITCH/2, 0, 0)
        for i in range(N):
            link = body(parent, f"lead/{i}", (-PITCH if i else -14, 0, 0))
            inertia(link, mass, center, radii)
            add(link, "joint", name=f"bend/{i}", type="ball", stiffness=K,
                damping=DAMPING, armature=ARMATURE, range=(0, .72), solreflimit=(.001, 1.))
            paint(shape(link, "capsule", f"jacket/{i}", center, (JACKET, PITCH/2),
                        Q=turn, **dict(MOVING, mu=.37)), DARK if i%2 else ".12 .17 .24")
            parent = link

    def setup(self, m, d):
        self.bends = [d.joint(f"bend/{i}").qpos for i in range(N)]
        self.eye = {m.geom(f"eye/{i}").id for i in range(SECTORS)}
        self.previous = None
        self.stages = np.zeros(1, dtype=int)

    def load(self, m, d):
        load = 0.
        for idx, (g, h) in enumerate(d.contact.geom):
            if g in self.eye or h in self.eye:
                mj.mj_contactForce(m, d, idx, self.force)
                load += self.force[0]
                self.peak_penetration = max(self.peak_penetration, -d.contact.dist[idx]*1000)
        self.peak_eye = max(self.peak_eye, load)
        # Everyday checks robot contacts. Also reject impossible object-eye overlap.
        if self.peak_penetration > .25:
            self.fail("eye_penetration")
        return load

    def tip(self):
        return self.local()+60*self.work.xmat.reshape(3, 3)[:, 0]

    def bend(self):
        # A twist around the cable axis is not a bend.
        sine2 = max(q[2]**2+q[3]**2 for q in self.bends)
        angle = np.rad2deg(2*np.arcsin(np.sqrt(min(1., sine2))))
        self.max_bend = max(self.max_bend, angle)
        return angle

    def sample(self, m, d, xyz):
        tip = self.tip()
        radius = np.hypot(tip[1], tip[2]-HEIGHT)
        axis = self.work.xmat.reshape(3, 3)[:, 0]
        markers = tip[None, :]
        if self.previous is not None:
            traverse(self.previous, markers, self.stages, self.radius-FERRULE, self.pinched)
        self.previous = markers
        passed = self.stages[0] == 3 and xyz[0]+14*axis[0] <= -BORE_HALF
        if passed and not self.crossed:
            self.event("through_eye")
        self.crossed = bool(passed)
        ok = (passed and tip[0] >= 18 and shank_clearance(tip, axis, self.radius) >= -CONTACT_TOL
              and np.linalg.norm(self.work.cvel[3:]) < .005)
        return ok, (*tip, radius, self.bend(), self.load(m, d))

    def metrics(self):
        return dict(through_eye=self.crossed, tip_mm=self.tip(), max_bend_deg=self.max_bend,
                    peak_eye_N=self.peak_eye, eye_penetration_mm=self.peak_penetration)


class Pull(Thread):
    """Start with a pre-threaded lead and count actual exiting material points."""
    channels = ("drawn_links", "tail_x_mm", "bend_deg", "eye_normal_N")

    def configure(self):
        super().configure()
        self.origin[0] -= 70
        self.source = np.array([34., self.rng.uniform(-1.5, 1.5), 34.])
        self.layout.update(source_mm=self.source, min_links=4)
        self.instruction = ("从支架夹起蓝色端子，向外拉出至少四段线缆，保留线尾在导环另一侧。",
                            "Lift the terminal and draw four more cable segments through the eye. Keep the tail on the far side.")
        self.linked = False
        self.exited = 0

    def build(self, world, base):
        super().build(world, base)
        block(base, "saddle", (34, 0, 11), (28, 32, 22), METAL)

    def setup(self, m, d):
        super().setup(m, d)
        self.jacket = np.array([m.geom(f"jacket/{i}").id for i in range(N)])
        self.links = m.geom_bodyid[self.jacket]
        self.stages = np.zeros(N, dtype=int)

    def sample(self, m, d, xyz):
        centers = d.geom_xpos[self.jacket]*1000-self.origin
        if self.previous is not None:
            was_out = self.stages == 3
            traverse(self.previous, centers, self.stages, self.radius-JACKET, self.pinched)
            self.exited = int(np.count_nonzero(self.stages == 3))
            for i in np.flatnonzero((self.stages == 3) & ~was_out):
                self.event(f"link/{i}")
        self.previous = centers
        # Ball joint origins are the true polyline nodes. Extrapolate the end
        # of the last cylinder from its centre, including the bend of the tail.
        nodes = d.xpos[self.links]*1000-self.origin
        tail = 2*centers[-1]-nodes[-1]
        self.linked = linked(np.vstack((nodes, tail)), self.radius)
        ok = (self.exited >= self.layout["min_links"] and self.linked and self.pinched
              and np.linalg.norm(self.work.cvel[3:]) < .005)
        return ok, (self.exited, tail[0], self.bend(), self.load(m, d))

    def metrics(self):
        return dict(drawn_links=self.exited, linked=self.linked, max_bend_deg=self.max_bend,
                    peak_eye_N=self.peak_eye, eye_penetration_mm=self.peak_penetration)
