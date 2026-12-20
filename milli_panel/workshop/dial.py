"""Finite-travel rotary selector with a molded grip and instrumented shaft.

Task precedent: RoboCasa's ManipulateStoveKnob and LowerHeat (arXiv:2406.02523).
The selected friction torques are within Alps Alpine RK271111001T's published
8–35 mN m rotational range. The travel, damping, grip, geometry and overload
criterion below are experimental design choices, not ratings of that part.
"""
import mujoco as mj
import numpy as np
from milli_living.parts import add, body

from ..scene import paint
from .base import BLUE, DARK, GOLD, METAL, MOVING, WHITE, Station, block, drum
from .solid import convex


def _grip_vertices():
    """48 × 16 × 26 mm, 3 mm plan fillets and a 1 mm crown bevel."""
    for z, radius in ((8., 3.), (33., 3.), (34., 2.)):
        for i, (x, y) in enumerate(((21, 5), (-21, 5), (-21, -5), (21, -5))):
            for a in np.linspace(i*np.pi/2, (i+1)*np.pi/2, 5):
                yield x+radius*np.cos(a), y+radius*np.sin(a), z


class Dial(Station):
    target = "rotor"
    channels = ("angle_deg", "speed_rad_s", "torque_Nm", "opposed_grip_N", "shaft_reaction_Nm")
    distance = .30
    allowed_contacts = frozenset()

    def configure(self):
        self.goal = int(self.rng.choice([-55, -40, 40, 55]))
        self.drag = (.008, .016, .025)[self.index]
        self.tol = (8., 5., 3.)[self.index]
        self.layout.update(target_deg=self.goal, friction_Nm=self.drag, tolerance_deg=self.tol,
                           torque_limit_Nm=.13, overload_s=.010, travel_rad=1.45,
                           damping_Nms=.003, polymer_kg_m3=1150., shaft_kg_m3=7850.,
                           min_face_N=.25, max_unpinched_deg=1.)
        self.instruction = ("夹住蓝色旋柄两侧，将白色指针转到黄色刻度后松开，避免过扭。",
                            "Pinch both sides of the blue handle, turn the white pointer to "
                            "the yellow mark and release without overtorque.")
        self.peak_torque = self.work_J = self.driven = self.unpinched = 0.
        self.overload_ticks = 0

    def assemble(self, root):
        self.asset = root.find("asset")
        vertices = np.asarray(list(_grip_vertices()))*.001
        add(root.find("asset"), "mesh", name="dial_grip", vertex=vertices.ravel(), inertia="convex")
        super().assemble(root)

    def build(self, world, base):
        # A one-piece milled base. The physical mesh carries the same rounded
        # corners and top chamfer as the outline seen by the wrist camera.
        shell = []
        for z, radius in ((0, 7.), (15., 7.), (16., 6.)):
            for i, (x, y) in enumerate(((59, 59), (-59, 59), (-59, -59), (59, -59))):
                for a in np.linspace(i*np.pi/2, (i+1)*np.pi/2, 7):
                    shell.append((x+radius*np.cos(a), y+radius*np.sin(a), z))
        convex(self.asset, base, "chassis", shell, DARK)
        drum(base, "bezel", (0, 0, 17), 59, 2, METAL)
        for x in (-56, 56):
            for y in (-56, 56):
                drum(base, f"fastener/{x}/{y}", (x, y, 16.6), 4., 1.2, METAL)
                block(base, f"slot/{x}/{y}", (x, y, 17.25), (5, 1, .1), DARK, a=.7)
        for angle in self.scale():
            a = np.deg2rad(angle)
            goal = angle == self.goal
            block(base, f"mark/{angle}", (48*np.cos(a), 48*np.sin(a), 18.03),
                  (15 if goal else 10 if angle%10 == 0 else 5, 4 if goal else 1.2, .06),
                  GOLD if goal else DARK, a=a)
        rotor = body(base, self.target, (0, 0, 19))
        limit = self.layout["travel_rad"]
        add(rotor, "joint", type="hinge", name="shaft", axis=(0, 0, 1),
            range=(-limit, limit), solreflimit=(.0015, 1.), solimplimit=(.98, .999, .0001),
            frictionloss=self.drag, damping=self.layout["damping_Nms"],
            solreffriction=(.0015, 1.), solimpfriction=(.98, .999, .0001))
        drum(rotor, "axle", (0, 0, -.5), 3, 1, METAL, **MOVING)
        self.add_rim(base, rotor)
        drum(rotor, "shoulder", (0, 0, 7.5), 29, 1, BLUE, **MOVING)
        paint(add(rotor, "geom", name="fin", type="mesh", mesh="dial_grip",
                  contype=MOVING["category"], conaffinity=MOVING["mask"], condim=4,
                  friction=(MOVING["mu"], .00035, .00002), solref=(.0015, 1),
                  solimp=(.96, .999, .00012)), BLUE)
        block(rotor, "pointer", (14, 0, 34.15), (16, 4, .3), WHITE, **MOVING)
        # The physical lug sweeps above the rim. At the travel limit its flat
        # flank meets a 4 mm stop pin, tangent at a 3 mm centre-to-axis offset.
        # The joint range remains the redundant numerical travel guard.
        stop_radius = 35.
        for sign in (-1, 1):
            a = sign*(limit + np.arcsin(3./stop_radius))
            drum(base, f"endstop/{sign}", (stop_radius*np.cos(a), stop_radius*np.sin(a), 24),
                 2, 12, METAL)
        block(rotor, "lug", (31, 0, 9), (12, 2, 2), DARK, **MOVING)
        block(rotor, "index", (31, 0, 10.06), (12, 1.6, .12), WHITE, **MOVING)
        drum(rotor, "cap/retainer", (-15, 0, 34.35), 2.35, .7, METAL, **MOVING)
        block(rotor, "cap/slot", (-15, 0, 34.74), (3.6, .7, .08), DARK, a=-.35, **MOVING)
        # These solids meet on faces only. Let the compiler integrate the actual
        # volumes and offsets, including the asymmetric pointer's parallel axis.
        for g in rotor.findall("geom"):
            g.attrib.pop("mass", None)
            metal = g.get("name") in ("axle", "cap/retainer", "cap/slot")
            material = "shaft_kg_m3" if metal else "polymer_kg_m3"
            g.set("density", str(self.layout[material]))

    def scale(self):
        return range(-80, 81, 5)

    def add_rim(self, base, rotor):
        drum(rotor, "rim", (0, 0, 3.5), 31, 7, DARK, **MOVING)

    def setup(self, m, d):
        self.joint = d.joint("shaft")
        self.fin = m.geom("fin").id
        self.previous = self.joint.qpos[0]
        self.grasped = False

    def _opposed_load(self, m, d):
        """Weaker-side normal load on opposite broad faces, from distinct pads."""
        if not self.pinched:
            return 0.
        normal = self.work.xmat.reshape(3, 3)[:, 1]
        loads = {}
        for i, (g, h) in enumerate(d.contact.geom):
            if self.fin not in (g, h):
                continue
            other = h if g == self.fin else g
            pad = m.body_weldid[m.geom_bodyid[other]]
            if pad not in self.pads:
                continue
            c = d.contact[i]
            projection = c.frame[:3] @ normal
            if abs(projection) < .95:
                continue
            mj.mj_contactForce(m, d, i, self.force)
            side = 1 if (c.pos-self.work.xpos) @ normal > 0 else -1
            key = (pad, side)
            loads[key] = loads.get(key, 0.) + self.force[0]*abs(projection)
        a, b = self.pads
        return max(min(loads.get((a, s), 0.), loads.get((b, -s), 0.)) for s in (-1, 1))

    def sample(self, m, d, xyz):
        q, speed = self.joint.qpos[0], self.joint.qvel[0]
        delta = q-self.previous
        self.previous = q
        angle = np.rad2deg(q)
        grip = self._opposed_load(m, d)
        if grip >= self.layout["min_face_N"]:
            self.driven += np.rad2deg(delta)
        else:
            self.unpinched += abs(np.rad2deg(delta))
        if self.unpinched > self.layout["max_unpinched_deg"]:
            self.fail("unpinched_rotation")
        self.peak_torque = max(self.peak_torque, abs(self.torque))
        self.work_J += self.torque*delta
        self.overload_ticks = self.overload_ticks+1 if abs(self.torque) > self.layout["torque_limit_Nm"] else 0
        if self.overload_ticks*self.dt >= self.layout["overload_s"]:
            self.fail("over_torque")
        ok = (self.free and self.supports <= self.allowed_contacts and abs(angle-self.goal) <= self.tol
              and abs(speed) < .04 and abs(self.driven-self.goal) <= self.tol)
        # In this one-DOF fixture the residual after removing finger torque is
        # the combined friction/stop reaction and any non-finger contacts.
        reaction = self.joint.qfrc_constraint[0]-self.torque + self.joint.qfrc_passive[0]
        return ok, (angle, speed, self.torque, grip, reaction)

    def metrics(self):
        angle = np.rad2deg(self.joint.qpos[0])
        return dict(angle_deg=angle, error_deg=abs(angle-self.goal),
                    peak_torque_Nm=self.peak_torque, work_J=self.work_J,
                    driven_deg=self.driven, unpinched_deg=self.unpinched)
