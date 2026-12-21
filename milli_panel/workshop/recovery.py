"""Extract a mis-seated square peg and fit it into a rotated, chamfered socket.

The hard fit is 0.55 mm TOTAL clearance, following IndustReal, Table XII.
Chamfers, overload settings, mass and the blind socket are study parameters.
"""
from itertools import product

import mujoco as mj
import numpy as np
from milli_living.parts import body, yaw
from .base import BLUE, DARK, GREEN, METAL, MOVING, RED, RUBBER, WHITE, Station, block, drum
from .solid import compound, convex

HALF = 8.
LEAD = 1.5
BEVEL = .7
RELIEF = 1.
SQUARE = np.array(list(product((-1., 1.), repeat=2)))


def shaft_margin(offset, orientation, clearance):
    """Worst signed side clearance over both ends of the square straight land."""
    reach = HALF*np.abs(orientation[:2, :2]).sum(axis=1)
    # The straight land extends from the end of the 45 degree tip to the shoulder.
    start = offset[:2]-(36-BEVEL)*orientation[:2, 2]
    end = offset[:2]-12*orientation[:2, 2]
    return HALF+clearance-np.max(np.maximum(np.abs(start), np.abs(end))+reach)


class Recover(Station):
    target = "plug"
    grip_surface = "handle"
    channels = ("bottom_mm", "lateral_error_mm", "tilt_deg", "socket_normal_N",
                "side_margin_mm", "shoulder_gap_mm", "penetration_mm",
                "shoulder_support_N", "bilateral_grip")
    distance = .36

    def configure(self):
        self.clearance = (1.2, .6, .275)[self.index]
        self.side = int(self.rng.choice([-1, 1]))
        self.source = np.array([0., -43.*self.side, 55.])
        self.dest = np.array([self.rng.uniform(-8, 8), 43.*self.side, 38.])
        self.angle = np.deg2rad(self.rng.uniform(-5, 5))
        self.frame = yaw(self.angle).T
        self.layout.update(start_mm=self.source, goal_mm=self.dest, yaw_rad=self.angle,
                           clearance_per_side_mm=self.clearance, peg_width_mm=16.,
                           lead_in_mm=LEAD, bevel_mm=BEVEL, overload_N=30., overload_s=.005,
                           max_penetration_mm=.12, recovery_revision=3,
                           floor_relief_mm=RELIEF, max_release_gap_mm=BEVEL,
                           min_shoulder_weight_fraction=.5)
        self.instruction = ("先从红色盲孔完全拔出方插头，再按绿色插座的朝向对准，压至肩部贴合后松开。",
                            "Extract the plug from the red blind socket, match the green socket's "
                            "orientation, seat the shoulder and release.")
        self.withdrawn = self.aligned = False
        self.guided = self.entering = False
        self.last_grip_gap = None
        self.shoulder_N = 0.
        self.peak_socket_N = self.max_overlap = 0.
        self.overload_ticks = 0

    def assemble(self, root):
        self.asset = root.find("asset")
        super().assemble(root)

    def build(self, world, base):
        # Mill a 21 mm square relief beneath the target. The shoulder locates
        # the part axially, even with small changes in shank length. The old
        # coplanar floor and tip allowed bottoming out to masquerade as seating.
        block(base, "backplate", (0, 0, (2-RELIEF)/2), (90, 164, 2-RELIEF), DARK)
        x, y = self.dest[:2]
        for i, (left, right, low, high) in enumerate((
                (-45, x-10.5, -82, 82), (x+10.5, 45, -82, 82),
                (x-10.5, x+10.5, -82, y-10.5), (x-10.5, x+10.5, y+10.5, 82))):
            block(base, f"backplate/rim{i}", ((left+right)/2, (low+high)/2, 2-RELIEF/2),
                  (right-left, high-low, RELIEF), DARK)
        half = HALF+self.clearance
        for name, center, angle, color in (("blind", self.source, 0., RED),
                                           ("socket", self.dest, self.angle, GREEN)):
            seat = body(base, name, (*center[:2], 0), angle)
            if name == "blind":
                block(seat, "blind/floor", (0, 0, 10.5), (half*2, half*2, 17), RUBBER)
            # Mitered quadrants have no seams across the tapered contact faces.
            for i in range(4):
                points = []
                for z, inner in ((2, half), (26-LEAD, half), (26, half+LEAD)):
                    for x in (inner, 29):
                        for y in (-x, x):
                            points.append(yaw(i*np.pi/2) @ [x, y, z])
                convex(self.asset, seat, f"{name}/wall{i}", points, color)
                x, y = SQUARE[i]*22
                drum(seat, f"{name}/bolt{i}", (x, y, 26.45), 2.8, .9, METAL)
                block(seat, f"{name}/slot{i}", (x, y, 26.95), (3.3, .7, .1), DARK, a=.5)
        plug = body(world, self.target, self.origin+self.source, free=True)
        compound(plug, [(.016, (0, 0, 0), (28, 24, 24)), (.020, (0, 0, -24), (16, 16, 24))])
        block(plug, "handle", (0, 0, 0), (28, 24, 24), BLUE, **MOVING)
        points = [(*corner, z) for z, r in ((-36, HALF-BEVEL), (-36+BEVEL, HALF), (-12, HALF))
                  for corner in SQUARE*r]
        convex(self.asset, plug, "shank", points, METAL, moving=True, friction=.24)
        block(plug, "index", (9, 0, 12.25), (4, 18, .5), WHITE, **MOVING)
        for i in range(4):
            block(plug, f"rib/{i}", (-10+4*i, 0, 12.2), (1.4, 18, .4), DARK, **MOVING)

    def setup(self, m, d):
        self.walls = {m.geom(f"socket/wall{i}").id for i in range(4)}
        self.weight_N = -m.opt.gravity[2]*m.body_mass[self.target_id]

    def shoulder_support(self, m, d):
        """Upward load at the mating faces only. Exclude friction on the shank."""
        load = 0.
        for i, (a, b) in enumerate(d.contact.geom):
            if a == self.grip_id and b in self.walls:
                sign = -1
            elif b == self.grip_id and a in self.walls:
                sign = 1
            else:
                continue
            vertical = sign*d.contact[i].frame.reshape(3, 3)[:, 2]
            if vertical[0] > .98:
                mj.mj_contactForce(m, d, i, self.force)
                load += vertical @ self.force[:3]
        return load

    def state(self):
        xyz = self.local()
        rot = self.frame@self.work.xmat.reshape(3, 3)
        delta = self.frame@(xyz-self.dest)
        tip = delta-36*rot[:, 2]
        margin = shaft_margin(delta, rot, self.clearance)
        # Greatest gap under any of the four shoulder corners.
        gap = xyz[2]-12*rot[2, 2]-26+14*abs(rot[2, 0])+12*abs(rot[2, 1])
        return (tip[2]+38, np.linalg.norm(tip[:2]), np.rad2deg(np.arccos(np.clip(rot[2, 2], -1, 1))),
                margin, gap)

    def sample(self, m, d, xyz):
        bottom, error, tilt, margin, gap = self.state()
        lowest = bottom-(HALF-BEVEL)*np.abs(self.work.xmat[6:8]).sum()
        if (self.pinched and not self.withdrawn and lowest > 29
                and np.linalg.norm(xyz[:2]-self.source[:2]) < 10):
            self.withdrawn = True
            self.event("withdrawn")
        # Allow real contact with the chamfer to centre the part at entry.
        # Require a held approach and a held finish in the *same* insertion.
        if self.withdrawn and self.pinched and 26 < lowest < 35 and error < HALF:
            self.entering = True
        at_seat = gap <= self.layout["max_release_gap_mm"]
        if lowest >= 35 or (self.free and not at_seat):
            self.entering = self.guided = False
        if self.entering and self.pinched and tilt < 2 and margin >= -.02:
            if not self.aligned:
                self.aligned = True
                self.event("aligned")
            self.last_grip_gap = gap
            self.guided = at_seat
        self.max_overlap = max(self.max_overlap, self.support_depth)
        if self.max_overlap > self.layout["max_penetration_mm"]:
            self.fail("fixture_interpenetration")
        if self.withdrawn:
            self.peak_socket_N = max(self.peak_socket_N, self.support_N)
            self.overload_ticks = self.overload_ticks+1 if self.support_N > self.layout["overload_N"] else 0
            if self.overload_ticks*self.dt >= self.layout["overload_s"]:
                self.fail("socket_overload")
        self.shoulder_N = self.shoulder_support(m, d) if self.withdrawn and self.support_N else 0.
        seated = self.shoulder_N >= self.layout["min_shoulder_weight_fraction"]*self.weight_N
        ok = (self.guided and self.free and seated and margin >= -.02 and abs(bottom-2) < .2
              and abs(gap) < .2 and tilt < 1. and np.linalg.norm(self.work.cvel[3:]) < .003
              and np.linalg.norm(self.work.cvel[:3]) < .08)
        return ok, (bottom, error, tilt, self.support_N, margin, gap, self.support_depth,
                    self.shoulder_N, self.pinched)

    def metrics(self):
        z, error, tilt, margin, gap = self.state()
        return dict(withdrawn=self.withdrawn, aligned=self.aligned, depth_mm=26-z,
                    guided_to_seat=self.guided, last_grip_gap_mm=self.last_grip_gap,
                    shoulder_support_N=self.shoulder_N,
                    peak_socket_N=self.peak_socket_N, max_penetration_mm=self.max_overlap,
                    lateral_error_mm=error, tilt_deg=tilt, side_margin_mm=margin, shoulder_gap_mm=gap)
