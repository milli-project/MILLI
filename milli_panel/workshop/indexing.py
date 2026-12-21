"""Passive indexing cam. Distances in mm except exported MJCF and measured loads.

The steel ball and its sliding stem share a preloaded prismatic joint. Each
lobe is an extruded convex sector. All indexing torque comes from contact
with the manufactured cam contour, without a target-dependent torque law.
"""
import mujoco as mj
import numpy as np
from milli_living.parts import add, body, shape

from ..scene import paint
from .base import DARK, METAL, MOVING, block, drum
from .dial import Dial
from .solid import convex

ROOT = 31.
RISE = 1.45
BALL = 2.5
AXIS = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])


def lobe(teeth):
    """Convex arc across a full pitch, from one V-groove foot to the next."""
    t = np.linspace(0., 1., 13)
    phi = t*(2*np.pi/teeth)
    radius = ROOT + 4*RISE*t*(1.-t)
    return np.column_stack((radius*np.cos(phi), radius*np.sin(phi)))


def valley_radius(teeth):
    """Minimum radial distance from the shaft to a nonpenetrating ball centre."""
    profile = lobe(teeth)
    # At each edge, choose the rightmost endpoint or the tangent point of
    # the ball on the segment. Symmetry supplies the opposite contact flank.
    near, far = profile[:-1], profile[1:]
    slope = (far[:, 0]-near[:, 0])/(far[:, 1]-near[:, 1])
    y = np.clip(BALL*slope/np.hypot(1., slope), near[:, 1], far[:, 1])
    use = y <= BALL
    x = near[:, 0]+slope*(y-near[:, 1])
    return np.max(x[use]+np.sqrt(BALL**2-y[use]**2))


class Index(Dial):
    channels = Dial.channels+("detent_index", "ball_lift_mm", "ball_velocity_mm_s",
                              "spring_N", "cam_normal_N", "detent_engaged")
    allowed_contacts = frozenset(("detent/ball",))

    def configure(self):
        super().configure()
        self.teeth = (12, 18, 24)[self.index]
        self.pitch = 360//self.teeth
        self.goal_index = int(self.rng.choice((-1, 1)))*int(
            self.rng.choice(((2,), (2, 3), (3, 4))[self.index]))
        self.goal = self.goal_index*self.pitch
        self.drag = .001
        self.tol = (2., 1.5, 1.)[self.index]
        self.k = (650., 850., 1000.)[self.index]
        self.preload = (.85, 1., 1.2)[self.index]
        self.rest = valley_radius(self.teeth)
        self.rise = ROOT+RISE+BALL-self.rest
        self.layout.update(target_deg=self.goal, pitch_deg=self.pitch, detent_count=self.teeth,
                           target_index=self.goal_index, tolerance_deg=self.tol,
                           friction_Nm=self.drag, damping_Nms=.002,
                           root_radius_mm=ROOT, radial_rise_mm=RISE, ball_radius_mm=BALL,
                           spring_N_m=self.k, preload_N=self.preload, ball_stroke_mm=self.rise,
                           max_unpinched_deg=1.5, max_residual_lift_mm=.08, cam_mu=.055)
        self.instruction = ("双指夹住蓝色旋柄，将白色指针拨到黄色档位。松开后让钢球稳定卡入槽底。",
                            "Pinch the blue selector and rotate its white pointer to the yellow "
                            "position. Release with the ball seated in the notch.")
        self.max_lift = self.peak_cam_N = self.penetration = 0.
        self.detent = 0
        self.engaged = False
        self.traversed = 0
        self.crest_seen = False

    def scale(self):
        n = int(np.degrees(self.layout["travel_rad"])//self.pitch)
        return range(-n*self.pitch, (n+1)*self.pitch, self.pitch)

    def add_rim(self, base, rotor):
        arc = lobe(self.teeth)
        for i in range(self.teeth):
            a = np.deg2rad(i*self.pitch)
            c, s = np.cos(a), np.sin(a)
            contour = np.vstack((np.zeros(2), arc)) @ np.array([[c, s], [-s, c]])
            points = [(*xy, z) for z in (0., 7.) for xy in contour]
            convex(self.asset, rotor, f"cam/{i}", points, DARK, moving=True,
                   friction=self.layout["cam_mu"])
        # A fixed steel guide with an open 4 mm square bore. Its spring is
        # enclosed behind the sliding stem, so it is represented by the joint.
        for name, center, size in (
                ("foot", (-47., 0., 19.25), (18., 10., 2.5)),
                ("lid", (-47., 0., 25.75), (18., 10., 2.5)),
                ("left", (-47., 3.5, 22.5), (18., 3., 4.)),
                ("right", (-47., -3.5, 22.5), (18., 3., 4.)),
                ("back", (-55., 0., 22.5), (2., 4., 4.))):
            block(base, "guide/"+name, center, size, METAL)
        for x in (-42., -52.):
            drum(base, f"guide/screw/{x}", (x, 0., 27.35), 1.65, .7, DARK)
        holder = body(base, "plunger", (-self.rest, 0., 22.5))
        add(holder, "joint", name="follower", type="slide", axis=(-1, 0, 0),
            stiffness=self.k, springref=-self.preload/self.k, damping=.7,
            range=(-.0003, .0022), solreflimit=(.0015, 1.))
        # The captured ball slides with the stem. Their mass and inertia come
        # from the two steel volumes, excluding the ideal spring and fixed guide.
        paint(shape(holder, "sphere", "detent/ball", (0., 0., 0.), (BALL,),
                    **dict(MOVING, mu=self.layout["cam_mu"], condim=3)), METAL)
        drum(holder, "detent/stem", (-7.5, 0., 0.), 1.65, 10., METAL, Q=AXIS, **MOVING)

        for geom in holder.findall("geom"):
            geom.attrib.pop("mass", None)
            geom.set("density", str(self.layout["shaft_kg_m3"]))

    def setup(self, m, d):
        super().setup(m, d)
        self.follower = d.joint("follower")
        self.follower_dof = m.joint("follower").dofadr[0]
        self.ball = m.geom("detent/ball").id
        self.lobes = {m.geom(f"cam/{i}").id for i in range(self.teeth)}

    def sample(self, m, d, xyz):
        ok, common = super().sample(m, d, xyz)
        angle, speed = common[:2]
        lift = self.follower.qpos[0]*1000
        rate = self.follower.qvel[0]*1000
        force = -d.qfrc_spring[self.follower_dof]
        self.max_lift = max(self.max_lift, lift)
        # The follower can touch both adjacent lobes. Exclude any independent
        # reaction between the shaft lug and a travel stop from these channels.
        normal = 0.
        for i, (g, h) in enumerate(d.contact.geom):
            if self.ball not in (g, h) or (h if g == self.ball else g) not in self.lobes:
                continue
            mj.mj_contactForce(m, d, i, self.force)
            normal += self.force[0]
            self.penetration = max(self.penetration, -1000*d.contact.dist[i])
        self.peak_cam_N = max(self.peak_cam_N, normal)
        if self.penetration > .10:
            self.fail("cam_interpenetration")
        self.detent = int(np.rint(angle/self.pitch))
        self.engaged = (self.supports == self.allowed_contacts
                        and min(force, normal) > .5*self.preload and abs(rate) < 1.
                        and abs(lift) < self.layout["max_residual_lift_mm"]
                        and abs(angle-self.detent*self.pitch) < self.tol and abs(speed) < .04)
        if lift > .85*self.rise and self.pinched:
            self.crest_seen = True
        if self.crest_seen and lift < .15*self.rise:
            self.traversed += 1
            self.event("cam_crest")
            self.crest_seen = False
        passed = (ok and self.engaged and self.detent == self.goal_index
                  and self.traversed >= abs(self.goal_index))
        return passed, (*common, self.detent, lift, rate, force, normal, self.engaged)

    def metrics(self):
        return dict(**super().metrics(), detent_index=self.detent, goal_index=self.goal_index,
                    detent_engaged=self.engaged, crests_crossed=self.traversed,
                    peak_lift_mm=self.max_lift, peak_cam_normal_N=self.peak_cam_N,
                    peak_cam_penetration_mm=self.penetration)


def trajectory(env, negative=False):
    """A physical pinch followed by a smooth turn and release at one detent."""
    from milli_living.reference import Path, yaw
    arm, = env.arms
    path = Path(env.d, env.arms, env.protocol.hz)
    s = env.scene
    n = s.goal_index - int(np.sign(s.goal_index))*int(negative)
    final = np.deg2rad(n*s.pitch)
    for label, duration, z, angle, gap in (
            ("approach", 1.35, 89, 0., .043), ("descend", .5, 39, 0., .043),
            ("grasp", .32, 39, 0., .012), ("hold", .10, 39, 0., .012),
            ("rotate", 1.6, 39, final, .012), ("stop", .25, 39, final, .012),
            ("release", .36, 39, final, .043), ("wait", .40, 39, final, .043)):
        path.move(arm, label, duration, s.point([0., 0., z]), yaw(angle), gap)
    return np.asarray(path.commands)
