"""Rotary selector with Coulomb friction, viscous drag and finite travel."""
import numpy as np
from milli_living.parts import add, body, inertia

from .base import BLUE, DARK, GOLD, METAL, MOVING, WHITE, Station, block, drum


class Dial(Station):
    target = "rotor"
    channels = ("angle_deg", "speed_rad_s", "torque_Nm")
    distance = .30

    def configure(self):
        self.goal = int(self.rng.choice([-55, -40, 40, 55]))
        self.drag = (.008, .016, .025)[self.index]
        self.tol = (8., 5., 3.)[self.index]
        self.layout.update(target_deg=self.goal, friction_Nm=self.drag, tolerance_deg=self.tol,
                           torque_limit_Nm=.13)
        self.instruction = ("捏住旋钮，将白色指针转到黄色刻度后松开，避免过扭。",
                            "Pinch the dial, turn the white pointer to the yellow mark and release without overtorque.")
        self.peak_torque = self.overload = self.work_J = self.driven = 0.

    def build(self, world, base):
        block(base, "chassis", (0, 0, 8), (132, 132, 16), DARK)
        drum(base, "bezel", (0, 0, 17), 59, 2, METAL)
        for angle in range(-80, 81, 5):
            a = np.deg2rad(angle)
            goal = angle == self.goal
            block(base, f"mark/{angle}", (48*np.cos(a), 48*np.sin(a), 18.3),
                  (15 if goal else 10 if angle%10 == 0 else 5, 4 if goal else 1.2, .6),
                  GOLD if goal else DARK, a=a)
        rotor = body(base, self.target, (0, 0, 19))
        inertia(rotor, .054, (0, 0, 11), (14, 17, 18))
        add(rotor, "joint", type="hinge", name="shaft", axis=(0, 0, 1),
            range=(-1.45, 1.45), solreflimit=(.0015, 1.), solimplimit=(.98, .999, .0001),
            frictionloss=self.drag, damping=.003,
            solreffriction=(.0015, 1.), solimpfriction=(.98, .999, .0001))
        drum(rotor, "axle", (0, 0, -.5), 7, 1, METAL, **MOVING)
        drum(rotor, "rim", (0, 0, 4), 31, 8, DARK, **MOVING)
        block(rotor, "fin", (0, 0, 21), (48, 16, 26), BLUE, **MOVING)
        block(rotor, "pointer", (15, 0, 34.4), (17, 4, .8), WHITE, **MOVING)

    def setup(self, m, d):
        self.joint = d.joint("shaft")

    def sample(self, m, d, xyz):
        angle, speed = np.rad2deg(self.joint.qpos[0]), self.joint.qvel[0]
        if self.pinched:
            self.driven += np.rad2deg(speed*self.dt)
        self.peak_torque = max(self.peak_torque, abs(self.torque))
        self.work_J += self.torque*speed*self.dt
        self.overload = self.overload+self.dt if abs(self.torque) > self.layout["torque_limit_Nm"] else 0.
        if self.overload >= .01:
            self.fail("over_torque")
        ok = (self.free and abs(angle-self.goal) <= self.tol and abs(speed) < .04
              and abs(self.driven-self.goal) <= self.tol)
        return ok, (angle, speed, self.torque)

    def metrics(self):
        angle = np.rad2deg(self.joint.qpos[0])
        return dict(angle_deg=angle, error_deg=abs(angle-self.goal),
                    peak_torque_Nm=self.peak_torque, work_J=self.work_J, driven_deg=self.driven)
