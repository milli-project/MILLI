"""Visual sorting of removable PCB carriers with real MILLI ICSP contacts."""
from copy import deepcopy

import mujoco as mj
import numpy as np
from engine.catalog import part
from milli_living.parts import add, body, yaw
from ..scene import paint
from .base import BRASS, DARK, METAL, MOVING, RUBBER, WHITE, block, drum
from .solid import compound
from .transfer import Transfer, tray

MASK = ".02 .33 .31"
BORE = .95
FACETS = 16


def _sectors(asset):
    """The six drilled cells share a 2.54 mm square footprint and an open bore."""
    phi = np.arange(FACETS+1)*(2*np.pi/FACETS)
    radial = np.column_stack([np.cos(phi), np.sin(phi)])
    outer = 1.27*radial/np.max(np.abs(radial), axis=1)[:, None]
    inner = .5*BORE*radial
    for i in range(FACETS):
        ring = np.vstack([inner[i:i+2], outer[i:i+2]])
        vertices = np.array([[*xy, z] for z in (-.8, .8) for xy in ring])
        add(asset, "mesh", name=f"inspect_bore_{i}", vertex=vertices.ravel()*.001)


def _board(obj, j):
    # A routed pocket under the ICSP footprint leaves .66 mm under each tail.
    block(obj, f"case/{j}", (0, 0, -1.6), (32, 24, 20.8), DARK, **MOVING)
    for material, x, y, z, color in (("carrier", 3.3, 4.45, 9.6, DARK),
                                     ("laminate", 2.54, 3.81, 11.2, MASK)):
        for side in (-1, 1):
            name = f"pcb/{j}" if material == "laminate" and side == -1 else f"{material}/{j}/x{side}"
            block(obj, name, (side*(16+x)/2, 0, z), (16-x, 24, 1.6), color, **MOVING)
            block(obj, f"{material}/{j}/y{side}", (0, side*(12+y)/2, z),
                  (2*x, 12-y, 1.6), color, **MOVING)
    for pin in range(6):
        x, y = (pin%2-.5)*2.54, (1-pin//2)*2.54
        for i in range(FACETS):
            g = add(obj, "geom", name=f"bore/{j}/{pin+1}/{i}", type="mesh", mesh=f"inspect_bore_{i}",
                    pos=np.array([x, y, 11.2])*.001, mass=0, contype=MOVING["category"],
                    conaffinity=MOVING["mask"], condim=4, friction=(.35, .00035, .00002),
                    solref=(.0015, 1.), solimp=(.96, .999, .00012))
            paint(g, MASK)


def _components(obj, j, masses):
    """Surface-mount bodies, solder lands, metal end terminations and bent leads."""
    for k, (x, y) in enumerate(((-8, -9.4), (-8, 9.4), (8, -9.4), (8, 9.4))):
        drum(obj, f"mount/{j}/{k}", (x, y, 12.5), 1.45, 1., DARK, **MOVING)
        masses.append((.000052, (x, y, 12.5), (2.9, 2.9, 1.)))
    for k in range(3):
        y = (k-1)*3
        block(obj, f"chip/{j}/{k}", (-9, y, 12.43), (2.3, 1.54, .56), RUBBER, **MOVING)
        masses.append((.000011, (-9, y, 12.43), (3.2, 1.6, .66)))
        for side in (-1, 1):
            block(obj, f"land/{j}/{k}/{side}", (-9+side*1.53, y, 12.05),
                  (.90, 1.8, .10), METAL, **MOVING)
            block(obj, f"termination/{j}/{k}/{side}", (-9+side*1.375, y, 12.43),
                  (.45, 1.6, .66), METAL, **MOVING)
    block(obj, f"ic/{j}", (8, 0, 12.85), (3.9, 4.9, 1.4), RUBBER, **MOVING)
    masses.append((.000058, (8, 0, 12.78), (5.9, 4.9, 1.5)))
    for i in range(4):
        y = (i-1.5)*1.27
        for side in (-1, 1):
            # A continuous strip from the package lead frame to the pad.
            for k, (dx, z, length, thickness) in enumerate((
                    (2.15, 12.75, .40, .16), (2.43, 12.465, .16, .73),
                    (2.78, 12.18, .54, .16))):
                block(obj, f"leg/{j}/{i}/{side}/{k}", (8+side*dx, y, z),
                      (length, .43, thickness), METAL, **MOVING)
            block(obj, f"land/{j}/ic/{i}/{side}", (8+side*2.76, y, 12.05),
                  (.98, .61, .10), METAL, **MOVING)


class Inspect(Transfer):
    channels = Transfer.channels+("post_load_N", "good_drift_mm", "good_rotation_deg",
                                  "max_post_N", "post_impulse_mNs")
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
                           pin_count=6, max_good_drift_mm=4., max_good_rotation_deg=5.,
                           board_mm=1.6, drill_mm=BORE, drill_facets=FACETS,
                           tail_relief_mm=.66, post_contact_limit_N=.05)
        self.instruction = ("将缺少一根方针的六针 ICSP 板放到绿色托盘中，保留两件良品的位置和朝向。夹持载具，避免碰触针脚。",
                            "Move the ICSP board missing one of its six pins into the green tray. "
                            "Grip the carrier, avoid the pins and leave both good boards in place.")

    def assemble(self, root):
        _sectors(root.find("asset"))
        self.header = part("electronics", "icsp_header")
        root.find("asset").extend(self.header.findall("asset/mesh"))
        super().assemble(root)

    def build(self, world, base):
        tray(base, self.destination, self.half)
        block(base, "shelf", (32, 0, 2), (58, 206, 4), METAL)
        for j, start in enumerate(self.source):
            obj = body(world, f"housing/{j}", self.origin+start, self.yaws[j], free=True)
            _board(obj, j)
            # Bulk mass estimates include the small carrier pocket and PCB bores.
            masses = [(.026, (0, 0, -.8), (32, 24, 22.4)), (.0023, (0, 0, 11.2), (32, 24, 1.6))]
            for k, (x, y) in enumerate(((-12, -8), (-12, 8), (12, -8), (12, 8))):
                drum(obj, f"fiducial/{j}/{k}", (x, y, 12.03), 1.45, .06, WHITE, **MOVING)
            _components(obj, j, masses)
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
        self.peak_single = self.pin_impulse = 0.
        self.first_contact = None
        self.posts = {i: m.geom(i).name for i in range(m.ngeom) if m.geom(i).name.startswith("icsp/")
                      and "/post" in m.geom(i).name}

    def sample(self, m, d, xyz):
        for good, start, orient in self.good:
            self.disturbed = max(self.disturbed, np.linalg.norm(good.xpos-start)*1000)
            cosine = (good.xmat@orient.ravel()-1)*.5
            self.angle_error = max(self.angle_error, np.rad2deg(np.arccos(min(1., max(-1., cosine)))))
        if (self.disturbed > self.layout["max_good_drift_mm"] or
                self.angle_error > self.layout["max_good_rotation_deg"]):
            self.fail("disturbed_good_part")
        # Sum all contact points on each exposed terminal. A dispersed contact
        # patch should not evade the no-touch criterion on any of the boards.
        loads = {}
        for i, (a, b) in enumerate(d.contact.geom):
            if a not in self.posts and b not in self.posts:
                continue
            mj.mj_contactForce(m, d, i, self.force)
            for geom in (a, b):
                if geom in self.posts:
                    loads[geom] = loads.get(geom, 0.)+self.force[0]
        pin_load = sum(loads.values())
        highest = max(loads.values(), default=0.)
        self.peak_pin_load = max(self.peak_pin_load, pin_load)
        self.peak_single = max(self.peak_single, highest)
        self.pin_impulse += pin_load*self.dt*1000
        # A study-specific contact threshold, not a damage load for a real pin.
        if self.first_contact is None and highest >= self.layout["post_contact_limit_N"]:
            self.first_contact = dict(terminal=self.posts[max(loads, key=loads.get)],
                                      time_s=self.tick*self.dt, force_N=highest)
            self.fail("lead_contact")
        ok, values = super().sample(m, d, xyz)
        return ok, (*values, pin_load, self.disturbed, self.angle_error, highest, self.pin_impulse)

    def metrics(self):
        return dict(super().metrics(), good_displacement_mm=self.disturbed,
                    good_rotation_deg=self.angle_error, peak_post_N=self.peak_pin_load,
                    peak_single_post_N=self.peak_single, post_impulse_mNs=self.pin_impulse,
                    first_post_contact=self.first_contact)
