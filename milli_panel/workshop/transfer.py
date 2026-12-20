"""Free-body pick and placement on a finite tray."""
import numpy as np

from .base import GREEN, METAL, Station, block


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
    half_size = (14., 12., 12.)

    def setup(self, m, d):
        self.start_z = self.local()[2]
        self.lifted = False
        self.grip_ticks = 0
        self.tray_margin = None

    def sample(self, m, d, xyz):
        self.grip_ticks = self.grip_ticks+1 if self.pinched else 0
        if self.grip_ticks*self.dt >= .03 and xyz[2] > self.start_z+14 and not self.lifted:
            self.lifted = True
            self.event("lift")
        self.error = np.linalg.norm(xyz[:2]-self.destination)
        speed = np.linalg.norm(self.work.cvel[3:])*1000
        # Project all eight corners, including roll/pitch. A centre inside
        # the bin cannot certify that the entire part cleared the rim.
        rotation = self.work.xmat.reshape(3, 3)
        reach = np.abs(rotation[:2]) @ self.half_size
        self.tray_margin = self.half-np.max(np.abs(xyz[:2]-self.destination)+reach)
        ok = (self.lifted and self.free and "bin/floor" in self.supports
              and self.tray_margin >= 0 and speed < 3 and self.work.xmat[8] > .995
              and np.linalg.norm(self.work.cvel[:3]) < .1)
        return ok, (self.lifted, self.error, speed)

    def metrics(self):
        return dict(lifted=self.lifted, tray_margin_mm=self.tray_margin,
                    bin_error_mm=np.linalg.norm(self.local()[:2]-self.destination))
