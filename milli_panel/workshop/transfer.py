"""Free-body pick, quality inspection, and incorrect-socket recovery."""
import numpy as np
from milli_living.parts import add, body, inertia

from .base import (BLUE, BRASS, DARK, GOLD, GREEN, METAL, MOVING, RED, RUBBER, WHITE,
                   Station, block, cuboid_mass, drum)


def tray(base, center, half):
    x, y = center
    block(base, "bin/floor", (x, y, 2), (2*half+8, 2*half+8, 4), GREEN)
    for side in (-1, 1):
        block(base, f"bin/x{side}", (x+side*(half+2), y, 8), (4, 2*half+8, 8), METAL)
        block(base, f"bin/y{side}", (x, y+side*(half+2), 8), (2*half, 4, 8), METAL)


class Transfer(Station):
    target = "part"
    destination = (-72, 0)
    channels = ("lifted", "bin_error_mm", "speed_mm_s")
    distance = .46
    lifted = False

    def setup(self, m, d):
        self.start_z = self.local()[2]

    def sample(self, m, d, xyz):
        if self.pinched and xyz[2] > self.start_z+14 and not self.lifted:
            self.lifted = True
            self.event("lift")
        self.error = np.linalg.norm(xyz[:2]-self.destination)
        speed = np.linalg.norm(self.work.cvel[3:])*1000
        ok = (self.lifted and self.free and "bin/floor" in self.supports
              and self.error < self.half-13 and speed < 3 and self.work.xmat[8] > .98)
        return ok, (self.lifted, self.error, speed)

    def metrics(self):
        return dict(lifted=self.lifted, bin_error_mm=np.linalg.norm(self.local()[:2]-self.destination))


class Conveyor(Transfer):
    channels = Transfer.channels+("belt_mm", "belt_mm_s")
    distance = .53

    def configure(self):
        self.speed = (24, 40, 58)[self.index]
        self.half = (37, 32, 28)[self.index]
        self.source = np.array([32., self.rng.uniform(-104, -88), 33.])
        self.layout.update(source_mm=self.source, speed_mm_s=self.speed, bin_mm=self.destination,
                           bin_half_mm=self.half, drive_limit_N=8.)
        self.instruction = ("从移动的传送带上抓起蓝色工件，放入绿色托盘。",
                            "Pick the blue part while the conveyor is moving and place it in the green tray.")
        self.moving_pick = False
        self.pick_tick = None

    def build(self, world, base):
        tray(base, self.destination, self.half)
        block(base, "frame", (32, 8, 5), (87, 426, 10), DARK)
        for side in (-1, 1):
            block(base, f"guide/{side}", (32+side*41, 8, 13), (5, 426, 6), METAL)
        belt = body(base, "belt", (32, self.source[1], 16))
        cuboid_mass(belt, .35, (76, 156, 10))
        add(belt, "joint", type="slide", name="feed", axis=(0, 1, 0), range=(0, .225), damping=2.)
        block(belt, "belt/surface", (0, 0, 0), (76, 156, 10), RUBBER, mu=.85)
        for j in range(-3, 4):
            for side in (-1, 1):
                block(belt, f"stripe/{j}/{side}", (side*33, j*22, 5.1), (6, 4, .2), GOLD)
        part = body(world, self.target, self.origin+self.source, free=True)
        cuboid_mass(part, .038, (28, 24, 24))
        block(part, "payload", (0, 0, 0), (28, 24, 24), BLUE, **MOVING)
        block(part, "label", (0, 0, 12.2), (15, 10, .4), WHITE, **MOVING)

    def setup(self, m, d):
        super().setup(m, d)
        self.feed = d.joint("feed")

    def sample(self, m, d, xyz):
        p, v = self.feed.qpos[0]*1000, self.feed.qvel[0]*1000
        # Force-limited drive, finite upper run. Only the belt is motorized.
        target = min(self.speed, max(0., (222-p)*12))
        limit = self.layout["drive_limit_N"]
        self.feed.qfrc_applied[0] = np.clip(.16*(target-v)+.002*target, -limit, limit)
        if self.pinched and not self.lifted and v > .8*self.speed and "belt/surface" in self.supports:
            self.pick_tick = self.tick
        if self.free:
            self.pick_tick = None
        was_lifted = self.lifted
        ok, values = super().sample(m, d, xyz)
        if not was_lifted and self.lifted:
            self.moving_pick = (self.pick_tick is not None and v > .8*self.speed
                                and (self.tick-self.pick_tick)*self.dt <= .7)
        return ok and self.moving_pick, (*values, p, v)

    def metrics(self):
        return dict(super().metrics(), belt_mm=self.feed.qpos[0]*1000, moving_pick=self.moving_pick)


class Inspect(Transfer):
    def configure(self):
        self.defect = int(self.rng.integers(3))
        self.target = f"housing/{self.defect}"
        self.source = np.array([[32., y, 16.] for y in (-72, 0, 72)])
        self.half = 33
        self.pin = int(self.rng.integers(4))
        self.layout.update(source_mm=self.source, bin_mm=self.destination, reject=self.defect,
                           missing_pin=self.pin, pin_diameter_mm=(6, 4.6, 3.4)[self.index])
        self.instruction = ("找出顶面四角缺少一根金色插针的连接器，放入绿色分拣盘，保留两件良品。",
                            "Place the connector missing one of its four gold pins in the green tray. Leave both good parts in place.")

    def build(self, world, base):
        tray(base, self.destination, self.half)
        block(base, "shelf", (32, 0, 2), (58, 206, 4), METAL)
        for j, start in enumerate(self.source):
            obj = body(world, f"housing/{j}", self.origin+start, free=True)
            cuboid_mass(obj, .029, (32, 24, 24))
            block(obj, f"case/{j}", (0, 0, 0), (32, 24, 24), DARK, **MOVING)
            for k in range(4):
                x, y = (-9, 9)[k%2], (-6, 6)[k//2]
                drum(obj, f"socket/{j}/{k}", (x, y, 12.5), 4., 1., RUBBER, **MOVING)
                if j != self.defect or k != self.pin:
                    drum(obj, f"pin/{j}/{k}", (x, y, 16.5), self.layout["pin_diameter_mm"]/2,
                         7, BRASS, **MOVING)

    def setup(self, m, d):
        super().setup(m, d)
        self.good = [(d.body(f"housing/{j}").xpos, self.point(p))
                     for j, p in enumerate(self.source) if j != self.defect]
        self.disturbed = 0.

    def sample(self, m, d, xyz):
        for pos, start in self.good:
            self.disturbed = max(self.disturbed, np.linalg.norm(pos-start)*1000)
        if self.disturbed > 4:
            self.fail("disturbed_good_part")
        return super().sample(m, d, xyz)

    def metrics(self):
        return dict(super().metrics(), good_displacement_mm=self.disturbed)


class Recover(Station):
    target = "plug"
    channels = ("bottom_mm", "lateral_error_mm", "tilt_deg", "socket_normal_N")
    distance = .36

    def configure(self):
        self.clearance = (3., 1.6, .85)[self.index]
        self.side = int(self.rng.choice([-1, 1]))
        self.source = np.array([0., -43.*self.side, 55.])
        self.dest = np.array([self.rng.uniform(-5, 5), 43.*self.side, 38.])
        self.layout.update(start_mm=self.source, goal_mm=self.dest, clearance_per_side_mm=self.clearance,
                           overload_N=30., overload_s=.005)
        self.instruction = ("插头误入红色浅槽。先完全拔出，再对准绿色插座插到底并松开。",
                            "Withdraw the mis-seated plug from the shallow red socket, align it with the green socket, seat and release.")
        self.withdrawn = self.aligned = False
        self.peak_socket_N = 0.
        self.overload_ticks = 0

    def build(self, world, base):
        block(base, "backplate", (0, 0, 1), (76, 160, 2), DARK)
        for name, center, color in (("blind", self.source, RED), ("socket", self.dest, GREEN)):
            x, y = center[:2]
            half = 8+self.clearance
            if name == "blind":
                block(base, "blind/floor", (0, y, 10.5), (half*2, half*2, 17), DARK)
            for side in (-1, 1):
                a = side*(half+29)/2
                block(base, f"{name}/x{side}", (x+a, y, 14), (29-half, 58, 24), color)
                block(base, f"{name}/y{side}", (x, y+a, 14), (2*half, 29-half, 24), color)
        plug = body(world, self.target, self.origin+self.source, free=True)
        inertia(plug, .036, (0, 0, -7), (14, 15, 10))
        block(plug, "handle", (0, 0, 0), (28, 24, 24), BLUE, **MOVING)
        block(plug, "shank", (0, 0, -24), (16, 16, 24), METAL, **MOVING)
        block(plug, "index", (9, 0, 12.25), (4, 18, .5), WHITE, **MOVING)

    def state(self):
        tip = self.local()-36*self.work.xmat.reshape(3, 3)[:, 2]
        return tip[2], np.linalg.norm(tip[:2]-self.dest[:2]), np.rad2deg(np.arccos(np.clip(self.work.xmat[8], -1, 1)))

    def sample(self, m, d, xyz):
        bottom, error, tilt = self.state()
        if self.pinched and not self.withdrawn and bottom > 29 and abs(xyz[1]-self.source[1]) < 10:
            self.withdrawn = True
            self.event("withdrawn")
        if self.withdrawn and self.pinched and not self.aligned and bottom > 26 and error < self.clearance:
            self.aligned = True
            self.event("aligned")
        ok = (self.aligned and self.free and error <= self.clearance and abs(bottom-2) < .5
              and tilt < 2 and np.linalg.norm(self.work.cvel[3:]) < .003 and bool(self.supports))
        if self.withdrawn:
            self.peak_socket_N = max(self.peak_socket_N, self.support_N)
            self.overload_ticks = self.overload_ticks+1 if self.support_N > self.layout["overload_N"] else 0
            if self.overload_ticks*self.dt >= self.layout["overload_s"]:
                self.fail("socket_overload")
        return ok, (bottom, error, tilt, self.support_N)

    def metrics(self):
        z, error, tilt = self.state()
        return dict(withdrawn=self.withdrawn, aligned=self.aligned, depth_mm=26-z, peak_socket_N=self.peak_socket_N,
                    lateral_error_mm=error, tilt_deg=tilt)
