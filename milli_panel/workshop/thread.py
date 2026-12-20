"""Flexible segmented lead with a rigid crimp and an open annular guide."""
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from milli_living.parts import FIXED, HANDS, PART, add, body, inertia, shape
from engine.milli_robots.rig import quat

from ..scene import paint
from .solid import convex
from .base import BLUE, BRASS, DARK, GOLD, METAL, MOVING, RUBBER, Station, block, drum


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
FERRULE, INNER, NOSE = 4., 3.56, .2  # radii and 45-degree entry bevel
ROOT, TIP = 14., 60.
# Starting at the rear face of the moulding, length and radius in mm.
BOOT = ((2., 5.2), (2., 4.7), (2., 4.2), (2., 3.7))
EXIT = ROOT + sum(length for length, _ in BOOT)
BRASS_DENSITY, BOOT_DENSITY = 8.45e-6, 1.1e-6  # kg/mm³, model assumptions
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
    envelope = np.maximum((BORE_HALF-CHAMFER)*np.abs(slope),
                          BORE_HALF*np.abs(slope)-CHAMFER)
    return radius-np.max(middle+support+envelope)


def jacket_clearance(points, radius):
    """Signed facet clearance in mm of the swept capsules over the entire bore.

    Project the centreline into each facet's axial/radial plane. On a linear
    taper the worst point is either a spherical end cap or a segment section
    at a break in the bore profile. A parallel segment can be tested at either
    end. Include caps whose centres are just *outside* the guide.
    """
    x = points[:, 0]
    h = (points[:, 1:]-AXIS)@NORMALS.T
    # Nearest permissible axial position of the support point of each sphere
    # on a 45 degree bevel. This also covers both straight and outer limits.
    a = np.abs(x)
    lip = BORE_HALF-CHAMFER
    u = np.minimum(a, np.clip(a-JACKET/np.sqrt(2.), lip, BORE_HALF))
    projected = np.sqrt(np.maximum(0., JACKET**2-(a-u)**2))
    caps = h.max(axis=1)+projected-np.maximum(u-lip, 0.)
    reach = np.max(caps, where=a <= BORE_HALF+JACKET, initial=-np.inf)
    dx = np.diff(x)
    lo, hi = np.minimum(x[:-1], x[1:]), np.maximum(x[:-1], x[1:])
    use = (hi >= -BORE_HALF-JACKET) & (lo <= BORE_HALF+JACKET) & (np.abs(dx) > 1.e-9)
    if use.any():
        slopes = np.diff(h, axis=0)[use]/dx[use, None]
        scale = np.hypot(1., slopes)
        # Endpoints of both bevels and of the straight land. Only use the
        # ellipse when its support point lies on this particular segment.
        planes = np.array([-BORE_HALF, -lip, lip, BORE_HALF])[:, None, None]
        centre = planes+JACKET*slopes/scale
        inside = (centre >= lo[use, None]) & (centre <= hi[use, None])
        section = (h[:-1][use]+(centre-x[:-1][use, None])*slopes
                   +JACKET/scale-np.maximum(np.abs(planes)-lip, 0.))
        reach = max(reach, np.max(section, where=inside, initial=-np.inf))
    return radius-reach if np.isfinite(reach) else None


def single_crossing(points):
    """The lead must not wrap around the eye and cross one lip twice."""
    x = points[:, 0]
    if x[0] <= BORE_HALF or x[-1] >= -BORE_HALF:
        return False
    for face in PLANES:
        if np.count_nonzero((x[:-1] >= face) != (x[1:] >= face)) != 1:
            return False
    return True


def linked(points, radius):
    """One oriented crossing, with the full jacket inside both lips."""
    return single_crossing(points) and jacket_clearance(points, radius) >= -CONTACT_TOL


def eye_sector(radius):
    """A convex trapezoidal sector with a 45-degree lead-in on both lips."""
    half_angle = np.tan(np.pi/SECTORS)
    vertices = [(sign*x, r, side*r*half_angle)
                for x, r in ((BORE_HALF, 20.), (BORE_HALF, radius+CHAMFER),
                             (BORE_HALF-CHAMFER, radius))
                for sign in (-1, 1) for side in (-1, 1)]
    return np.asarray(vertices).ravel()*.001


def ferrule_sector():
    """One convex thin-wall tube sector. The end is genuinely open."""
    theta = np.pi/SECTORS
    profile = ((ROOT, INNER), (ROOT, FERRULE), (TIP-NOSE, FERRULE),
               (TIP, FERRULE-NOSE), (TIP, INNER))
    return np.array([(x, r*np.cos(theta), sign*r*np.sin(theta))
                     for x, r in profile for sign in (-1., 1.)]).ravel()*.001


def terminal_mass(terminal):
    """Integrate the hollow polygonal crimp and add moulding and cable boot."""
    # Three-point Gauss quadrature is exact for these degree-four expressions.
    t, weights = np.polynomial.legendre.leggauss(3)
    sector = 2*np.pi/SECTORS
    area = SECTORS*np.sin(sector)/2
    polar = (2+np.cos(sector))/6
    # Each component contributes mass, x-coordinate, axial and transverse
    # centroidal inertia. Lengths stay in mm until inertia() writes SI units.
    parts = [(.024, 0., .024*24.**2/6, .024*(28.**2+24.**2)/12)]
    for lo, hi in ((ROOT, TIP-NOSE), (TIP-NOSE, TIP)):
        x = .5*(hi+lo)+.5*(hi-lo)*t
        outer = FERRULE-np.maximum(x-(TIP-NOSE), 0.)
        mass = BRASS_DENSITY*area*(outer**2-INNER**2)*weights*(hi-lo)/2
        axial = mass*polar*(outer**2+INNER**2)
        parts.extend(zip(mass, x, axial, axial/2))
    offset = ROOT
    for length, r in BOOT:
        mass = BOOT_DENSITY*np.pi*r*r*length
        parts.append((mass, -(offset+length/2), mass*r*r/2, mass*(3*r*r+length**2)/12))
        offset += length
    m, x, ix, iy = np.array(parts).T
    center = m@x/m.sum()
    transverse = iy.sum()+m@((x-center)**2)
    inertia(terminal, m.sum(), (center, 0, 0),
            np.sqrt(np.array([ix.sum(), transverse, transverse])/m.sum()))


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
                           ferrule_radius_mm=FERRULE,
                           ferrule_bore_mm=2*INNER*np.cos(np.pi/SECTORS),
                           ferrule_bevel_mm=NOSE, strain_relief_mm=EXIT-ROOT,
                           pitch_mm=PITCH, segments=N, bend_Nm_rad=K,
                           jacket_radius_mm=JACKET, line_density_kg_m=LINE_DENSITY,
                           EI_Nm2=EI, damping_Nms_rad=DAMPING, chamfer_mm=CHAMFER,
                           sector_count=SECTORS, bore_length_mm=2*BORE_HALF)
        self.instruction = ("夹住蓝色端子，让线缆的金属引头穿过黄色导环并保持。",
                            "Grip the blue terminal, feed the metal cable end through the yellow eye and hold.")
        self.crossed = False
        self.max_bend = self.peak_eye = self.peak_penetration = 0.
        self.eye_impulse = self.eye_contact_s = 0.
        self.first_eye_s = None
        self.margin = None

    def add_assets(self, root):
        assets = root.find("asset")
        if assets is None:
            assets = add(root, "asset")
        self.asset = assets
        add(assets, "mesh", name="eye/sector", vertex=eye_sector(self.radius))
        add(assets, "mesh", name="ferrule/sector", vertex=ferrule_sector())

    def assemble(self, root):
        self.add_assets(root)
        super().assemble(root)

    def build(self, world, base):
        # The sectors share radial faces; no stacked boxes at the bore.
        block(base, "foot", (0, 0, 4), (30, 66, 8), DARK)
        block(base, "pedestal", (0, 0, 11), (12, 20, 6), METAL)
        for side in (-1, 1):
            # Match the two flanking flats of the polygonal eye. The centre
            # flat rests on the pedestal between these two machined cheeks.
            y0 = 20.*np.tan(np.pi/SECTORS)
            y1 = 7.5
            rise = (y1-y0)*np.tan(2*np.pi/SECTORS)
            cheek = [(x, side*y, 14+z) for x in (-6, 6)
                     for y, z in ((y0, 0), (y1, 0), (y1, rise))]
            convex(self.asset, base, f"cheek/{side}", cheek, METAL)
            drum(base, f"washer/{side}", (0, 26*side, 8.4), 4.5, .8, METAL)
            drum(base, f"mount/{side}", (0, 26*side, 10.1), 3., 2.6, DARK)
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
        for i in range(SECTORS):
            R = Rotation.from_euler("x", i*2*np.pi/SECTORS).as_matrix()
            paint(add(terminal, "geom", name=f"ferrule/{i}", type="mesh",
                      mesh="ferrule/sector", quat=quat(R), mass=0, contype=PART,
                      conaffinity=FIXED | PART | HANDS, friction=(.32, .00035, .00002),
                      condim=4, solref=(.0015, 1), solimp=(.96, .999, .00012)), BRASS)
        offset = ROOT
        for i, (length, r) in enumerate(BOOT):
            drum(terminal, f"boot/{i}", (-(offset+length/2), 0, 0), r, length,
                 RUBBER, Q=turn, **MOVING)
            offset += length
        parent = terminal
        # Match the mass of a cylinder of length PITCH. The capsule ends
        # overlap at the hinges only for contact continuity, not for inertia.
        mass = LINE_DENSITY*PITCH*.001
        transverse = PITCH**2/12+JACKET**2/4
        radii = np.sqrt((JACKET**2/2, transverse, transverse))
        center = (-PITCH/2, 0, 0)
        for i in range(N):
            link = body(parent, f"lead/{i}", (-PITCH if i else -EXIT, 0, 0))
            inertia(link, mass, center, radii)
            add(link, "joint", name=f"bend/{i}", type="ball", stiffness=K,
                damping=DAMPING, armature=ARMATURE, range=(0, .72), solreflimit=(.001, 1.))
            paint(shape(link, "capsule", f"jacket/{i}", center, (JACKET, PITCH/2),
                        Q=turn, **dict(MOVING, mu=.37)), DARK)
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
        self.eye_impulse += load*self.dt
        if load > 1.e-5:
            self.eye_contact_s += self.dt
            if self.first_eye_s is None:
                self.first_eye_s = self.tick*self.dt
        # Everyday checks robot contacts. Also reject impossible object-eye overlap.
        if self.peak_penetration > .25:
            self.fail("eye_penetration")
        return load

    def tip(self):
        return self.local()+TIP*self.work.xmat.reshape(3, 3)[:, 0]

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
        passed = self.stages[0] == 3 and xyz[0]+ROOT*axis[0] <= -BORE_HALF
        if passed and not self.crossed:
            self.event("through_eye")
        self.crossed = bool(passed)
        self.margin = shank_clearance(tip, axis, self.radius) if passed else None
        ok = (passed and tip[0] >= 18 and self.margin >= -CONTACT_TOL
              and np.linalg.norm(self.work.cvel[3:]) < .005)
        return ok, (*tip, radius, self.bend(), self.load(m, d))

    def eye_metrics(self):
        return dict(max_bend_deg=self.max_bend, peak_eye_N=self.peak_eye,
                    eye_penetration_mm=self.peak_penetration, first_eye_s=self.first_eye_s,
                    eye_contact_s=self.eye_contact_s, eye_impulse_Ns=self.eye_impulse)

    def metrics(self):
        return dict(through_eye=self.crossed, tip_mm=self.tip(),
                    shank_clearance_mm=self.margin, **self.eye_metrics())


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
        points = np.vstack((nodes, tail))
        self.margin = jacket_clearance(points, self.radius) if single_crossing(points) else None
        self.linked = self.margin is not None and self.margin >= -CONTACT_TOL
        ok = (self.exited >= self.layout["min_links"] and self.linked and self.pinched
              and np.linalg.norm(self.work.cvel[3:]) < .005)
        return ok, (self.exited, tail[0], self.bend(), self.load(m, d))

    def metrics(self):
        return dict(drawn_links=self.exited, linked=self.linked,
                    jacket_clearance_mm=self.margin, **self.eye_metrics())
