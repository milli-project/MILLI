"""Visual sorting of removable PCB carriers with real MILLI ICSP contacts."""
from copy import deepcopy

import mujoco as mj
import numpy as np
from engine.catalog import part
from milli_living.parts import body, yaw
from ..scene import paint
from .base import BRASS, DARK, METAL, MOVING, RUBBER, WHITE, block, drum
from .solid import compound
from .transfer import Transfer, tray


class Inspect(Transfer):
    channels = Transfer.channels+("post_load_N", "good_drift_mm", "good_rotation_deg")
    half_size = (16., 12., 12.)

    def configure(self):
        self.defect = int(self.rng.integers(3))
        self.grip_surface = f"case/{self.defect}"
        self.pin = int(self.rng.integers(1, 7))
        self.target = f"housing/{self.defect}"
        self.source = np.array([[32., y, 16.] for y in (-72, 0, 72)])
        scatter = (0., 2., 5.)[self.index]
        self.source[:, :2] += self.rng.uniform(-1., 1., (3, 2))*scatter
        self.yaws = np.deg2rad(self.rng.uniform(-1., 1., 3)*(0., 4., 9.)[self.index])
        self.half = (35., 30., 26.)[self.index]
        self.layout.update(source_mm=self.source, yaw_rad=self.yaws, bin_mm=self.destination,
                           bin_half_mm=self.half, reject=self.defect, missing_pin=self.pin,
                           header="electronics/icsp_header", pitch_mm=2.54, post_width_mm=.635,
                           pin_count=6, max_good_drift_mm=4., max_good_rotation_deg=5.)
        self.instruction = ("将缺少一根方针的六针 ICSP 板放到绿色托盘中，保留两件良品的位置和朝向。",
                            "Move the ICSP board missing one of its six pins into the green tray. "
                            "Leave both good boards in their original poses.")

    def assemble(self, root):
        self.header = part("electronics", "icsp_header")
        root.find("asset").extend(self.header.findall("asset/mesh"))
        super().assemble(root)

    def build(self, world, base):
        tray(base, self.destination, self.half)
        block(base, "shelf", (32, 0, 2), (58, 206, 4), METAL)
        for j, start in enumerate(self.source):
            obj = body(world, f"housing/{j}", self.origin+start, self.yaws[j], free=True)
            # 22.4 mm carrier, 1.6 mm FR4. Header tails sit inside the carrier.
            block(obj, f"case/{j}", (0, 0, -.8), (32, 24, 22.4), DARK, **MOVING)
            block(obj, f"pcb/{j}", (0, 0, 11.2), (32, 24, 1.6), ".02 .33 .31", **MOVING)
            masses = [(.026, (0, 0, -.8), (32, 24, 22.4)), (.0023, (0, 0, 11.2), (32, 24, 1.6))]
            for k, (x, y) in enumerate(((-12, -8), (-12, 8), (12, -8), (12, 8))):
                drum(obj, f"fiducial/{j}/{k}", (x, y, 12.03), 1.45, .06, WHITE, **MOVING)
            for k in range(3):
                y = (k-1)*3
                block(obj, f"chip/{j}/{k}", (-9, y, 12.35), (3.2, 1.6, .7), RUBBER, **MOVING)
                for side in (-1, 1):
                    block(obj, f"land/{j}/{k}/{side}", (-9+side*1.32, y, 12.75),
                          (.56, 1.6, .1), METAL, **MOVING)
            block(obj, f"ic/{j}", (8, 0, 12.6), (5, 8, 1.2), RUBBER, **MOVING)
            for i in range(4):
                for side in (-1, 1):
                    block(obj, f"leg/{j}/{i}/{side}", (8+side*3., (i-1.5)*2, 12.2),
                          (1, .65, .4), METAL, **MOVING)
            # Names, machining, masses and pin order follow engine/throughhole/model.py.
            for original in self.header.findall("worldbody/body/geom"):
                g = deepcopy(original)
                name = g.get("name")
                nylon = name.startswith("nylon")
                pin = int(name[-1])+int(nylon)
                if not nylon and j == self.defect and pin == self.pin:
                    continue
                x, y = ((pin-1)%2-.5)*2.54, (1-(pin-1)//2)*2.54
                if nylon:
                    masses.append((.0000192, (x, y, 13.27), (2.54, 2.54, 2.54)))
                elif name.startswith("post"):
                    masses.append((.00003635, (x, y, 14.921), (.635, .635, 10.922)))
                g.attrib.update(name=f"icsp/{j}/{name}", pos="0 0 .012", solref=".0015 1",
                                contype=str(MOVING["category"]), conaffinity=str(MOVING["mask"]))
                paint(g, RUBBER if nylon else BRASS)
                obj.append(g)
            compound(obj, masses)

    def setup(self, m, d):
        super().setup(m, d)
        self.good = [(d.body(f"housing/{j}"), self.point(p), yaw(self.yaws[j]))
                     for j, p in enumerate(self.source) if j != self.defect]
        self.disturbed = self.angle_error = self.peak_pin_load = 0.
        self.posts = {i for i in range(m.ngeom) if m.geom(i).name.startswith("icsp/")
                      and "/post" in m.geom(i).name}

    def sample(self, m, d, xyz):
        for good, start, orient in self.good:
            self.disturbed = max(self.disturbed, np.linalg.norm(good.xpos-start)*1000)
            cosine = (good.xmat@orient.ravel()-1)*.5
            self.angle_error = max(self.angle_error, np.rad2deg(np.arccos(min(1., max(-1., cosine)))))
        if (self.disturbed > self.layout["max_good_drift_mm"] or
                self.angle_error > self.layout["max_good_rotation_deg"]):
            self.fail("disturbed_good_part")
        # Report direct lead loads separately, even on a nominally good board.
        pin_load = 0.
        for i, (a, b) in enumerate(d.contact.geom):
            if a in self.posts or b in self.posts:
                mj.mj_contactForce(m, d, i, self.force)
                pin_load += self.force[0]
        self.peak_pin_load = max(self.peak_pin_load, pin_load)
        ok, values = super().sample(m, d, xyz)
        return ok, (*values, pin_load, self.disturbed, self.angle_error)

    def metrics(self):
        return dict(super().metrics(), good_displacement_mm=self.disturbed,
                    good_rotation_deg=self.angle_error, peak_post_N=self.peak_pin_load)
