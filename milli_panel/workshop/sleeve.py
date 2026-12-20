"""Slip-fit a flanged bronze bushing on one of two ground, vertical locating pins.

This is a clearance fit. No spring, weld, insertion switch or reset-time grasp
supports the part. The stock dimensions and material properties are study values.
"""
import mujoco as mj
import numpy as np
from milli_living.parts import body
from milli_living.reference import Path, yaw
from .base import BRASS, DARK, GREEN, METAL, MOVING, RED, RUBBER, Station, block, drum
from .solid import convex

N = 48
PIN = 7.
HEIGHT = 25.
LENGTH = 22.
GRIP = 14.
LEAD = .8
DENSITY = 8500.
STEP = 2*np.pi/N
ANGLES = STEP*np.arange(N)
DIRECTIONS = np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))
NORMALS = np.column_stack((np.cos(ANGLES+STEP/2), np.sin(ANGLES+STEP/2)))


def margin_mm(shaft, bottom, rotation, radial):
    """Clearance at both ends of the straight bore for an extended 48-flat pin.

    Transform all pin generators to the sleeve frame and intersect both planes.
    The minimum signed distance to an inner wall is exact for this polygon pair
    when seated. It is a projected fit estimate during the free-space approach.
    """
    if rotation[2, 2] <= 1.e-5:
        return -2*PIN
    base = (shaft-bottom) @ rotation
    vertices = base+PIN*DIRECTIONS @ rotation[:2]
    slope = rotation[2, :2]/rotation[2, 2]
    xy = vertices[:, :2]-vertices[:, 2, None]*slope
    extent = (xy @ NORMALS.T).max(axis=0)
    line = slope @ NORMALS.T
    return float(PIN+radial-np.max(extent+np.maximum(LEAD*line, LENGTH*line)))


def _ring(z, radius, *, flats=False):
    # Relieve stock behind the two continuous jaw lands by 0.25 mm.
    lengths = np.full(N, radius)
    if flats:
        lengths = np.minimum(lengths, 9.75/np.maximum(abs(DIRECTIONS[:, 1]), .01))
    return np.column_stack((lengths[:, None]*DIRECTIONS, np.full(N, z)))


class Sleeve(Station):
    target = "sleeve"
    channels = ("radial_error_mm", "tilt_deg", "engagement_mm", "face_gap_mm",
                "wall_margin_mm", "face_support_N", "pin_normal_N", "penetration_mm",
                "opposed_grip_N")
    distance = .35

    def configure(self):
        self.radial = (.60, .30, .15)[self.index]
        self.source = np.r_[self.rng.uniform(-4, 4), -37., 16.]
        x = self.rng.choice([-31., 31.])
        y = 36.+self.rng.uniform(-3, 3)
        self.dest, self.decoy = np.r_[x, y, 16.], np.r_[-x, y, 16.]
        self.layout.update(start_mm=self.source, goal_mm=self.dest, decoy_mm=self.decoy,
                           radial_clearance_mm=self.radial, pin_diameter_mm=2*PIN,
                           pin_height_mm=HEIGHT, bore_min_diameter_mm=2*(PIN+self.radial),
                           sleeve_length_mm=LENGTH, bore_lead_mm=LEAD, pin_lead_mm=1.,
                           stock_density_kg_m3=DENSITY, bore_sectors=N,
                           max_penetration_mm=.10, overload_N=20., overload_s=.005)
        self.instruction = (
            "夹起带凸缘的青铜轴套，套到绿色座的立轴上，送至凸缘贴紧端面后松开。",
            "Pick up the bronze bushing. Lower it over the pin on the green base. "
            "Seat the flange against the shoulder and release.")
        self.lifted = self.engaged = self.guided = self.wrong_seat = self.seated = False
        self.support = self.peak_pin = self.peak_face = self.max_overlap = 0.
        self.flight_start = self.gap = None
        self.depth = self.impulse_pin = 0.
        self.last_gap = None
        self.overload = self.wrong_ticks = 0
        self.selected = None

    def assemble(self, root):
        self.asset = root.find("asset")
        super().assemble(root)

    def build(self, world, base):
        block(base, "fixture/plate", (0, 0, 4), (130, 142, 8), DARK)
        for i, (x, y) in enumerate(((-57, -63), (-57, 63), (57, -63), (57, 63))):
            drum(base, f"fixture/bolt{i}", (x, y, 8.95), 3.7, 1.9, METAL)
            block(base, f"fixture/slot{i}", (x, y, 9.94), (4.6, .8, .08), DARK, a=i*.6)
        drum(base, "feed/plinth", (*self.source[:2], 11), 21., 6., METAL)
        drum(base, "feed/mat", (*self.source[:2], 14.8), 18., 1.6, RUBBER, mu=.6)
        # Three replaceable rest buttons define a datum plane. This also avoids
        # loading every independent collision sector against a common plane.
        def buttons(node, label, center, color):
            for i in range(3):
                angle = STEP*.5+i*2*np.pi/3
                at = center+[11.5*np.cos(angle), 11.5*np.sin(angle), -.2]
                drum(node, f"{label}/button{i}", at, .70, .4, color)
        buttons(base, "feed", self.source, METAL)
        for label, place, color in (("spindle", self.dest, GREEN), ("decoy", self.decoy, RED)):
            seat = body(base, label, place)
            drum(seat, label+"/base", (0, 0, -5.5), 25., 5., color)
            drum(seat, label+"/seat", (0, 0, -1.7), 16., 2.6, METAL)
            buttons(seat, label, np.zeros(3), METAL)
            for j in range(4):
                a = (j+.5)*np.pi/2
                x, y = 20.*np.cos(a), 20.*np.sin(a)
                drum(seat, f"{label}/bolt{j}", (x, y, -2.45), 2.3, 1.1, METAL)
                block(seat, f"{label}/slot{j}", (x, y, -1.86), (2.8, .55, .08), DARK, a=a)
            shaft = np.vstack((_ring(-.4, PIN), _ring(HEIGHT-1., PIN), _ring(HEIGHT, PIN-1.)))
            convex(self.asset, seat, label+"/shaft", shaft, METAL, friction=.18)
        part = body(world, self.target, self.origin+self.source, free=True)
        # Radius of the bore's inscribed circle controls minimum diametral play.
        r = (PIN+self.radial)/np.cos(STEP/2)
        flange = [_ring(0., r+LEAD/np.cos(STEP/2)), _ring(LEAD, r), _ring(3., r),
                  _ring(0., 13.6), _ring(.4, 14.), _ring(2.8, 14.), _ring(3., 13.8)]
        barrel = [_ring(3., r), _ring(LENGTH, r), _ring(3., 11., flats=True),
                  _ring(LENGTH-.4, 11., flats=True), _ring(LENGTH, 10.6, flats=True)]
        for name, rings in (("flange", flange), ("barrel", barrel)):
            for j in range(N):
                vertices = np.vstack([ring[[j, (j+1) % N]] for ring in rings])
                convex(self.asset, part, f"sleeve/{name}{j}", vertices, BRASS,
                       moving=True, friction=.20)
                self.asset[-1].set("inertia", "convex")
        for sign in (-1, 1):
            block(part, f"sleeve/land{sign}", (0, sign*9.875, 12.5), (7.5, .25, 19),
                  BRASS, **MOVING)
        # Integrate the chamfers, cut flats, central void and axial offset.
        for geom in part.findall("geom"):
            geom.attrib.pop("mass")
            geom.set("density", str(DENSITY))

    def setup(self, m, d):
        self.weight = -m.opt.gravity[2]*m.body_mass[self.target_id]
        self.seats = {m.geom(f"{label}/button{i}").id: j
                      for j, label in enumerate(("spindle", "decoy")) for i in range(3)}
        self.shafts = {m.geom(label+"/shaft").id for label in ("spindle", "decoy")}
        self.lands = {m.geom(f"sleeve/land{i}").id for i in (-1, 1)}
        self.flange = {m.geom(f"sleeve/flange{j}").id for j in range(N)}

    def _loads(self, m, d, rotation):
        face = [0., 0.]
        sides = {}
        pin = 0.
        for i, (a, b) in enumerate(d.contact.geom):
            if m.geom_bodyid[a] == self.target_id:
                own, other, sign = a, b, -1
            elif m.geom_bodyid[b] == self.target_id:
                own, other, sign = b, a, 1
            else:
                continue
            pad = m.body_weldid[m.geom_bodyid[other]]
            if pad not in self.pads and other not in self.seats and other not in self.shafts:
                continue
            mj.mj_contactForce(m, d, i, self.force)
            contact = d.contact[i]
            if other in self.seats and own in self.flange:
                vertical = sign*contact.frame.reshape(3, 3)[:, 2]
                if vertical[0] > .98:
                    face[self.seats[other]] += float(vertical@self.force[:3])
            elif other in self.shafts:
                pin += self.force[0]
            elif pad in self.pads and own in self.lands:
                normal = rotation[:, 1]
                if abs(contact.frame[:3] @ normal) > .98:
                    key = (pad, (contact.pos-self.work.xpos)@normal > 0)
                    sides[key] = sides.get(key, 0.)+self.force[0]
        a, b = self.pads
        weaker = max(min(sides.get((a, s), 0.), sides.get((b, not s), 0.)) for s in (True, False))
        return face, pin, weaker

    def sample(self, m, d, xyz):
        rot = self.work.xmat.reshape(3, 3)
        face, pin, grip = self._loads(m, d, rot)
        tilt = np.degrees(np.arccos(np.clip(rot[2, 2], -1., 1.)))
        nearest = int(np.linalg.norm(xyz-self.dest) > np.linalg.norm(xyz-self.decoy))
        axis = (self.dest, self.decoy)[nearest]
        error = np.linalg.norm(xyz[:2]-axis[:2])
        gap = xyz[2]-axis[2]+14.*np.linalg.norm(rot[2, :2])
        margin = margin_mm(axis, xyz, rot, self.radial)
        held = grip > .02
        if held and not self.lifted and xyz[2] > self.source[2]+HEIGHT+1.:
            self.lifted = True
            self.event("lifted")
        if self.lifted and held and error < 1.5 and tilt < 3 and HEIGHT-2. < gap < HEIGHT:
            if not self.engaged:
                self.event("engaged")
            self.selected = nearest
            self.engaged = True
        if gap > HEIGHT+1. or (self.free and gap > LEAD) or self.selected != nearest:
            self.engaged = self.guided = False
        if held and self.engaged:
            self.last_gap = gap
            if not self.guided and gap <= LEAD:
                self.event("guided")
            self.guided = gap <= LEAD
        # Distinguish an unsupported drop from stopping high while still held.
        if self.lifted and self.free and not self.guided and not self.supports:
            if self.flight_start is None:
                self.flight_start = xyz[2]
            if self.flight_start-xyz[2] > LEAD:
                self.fail("dropped_sleeve")
        else:
            self.flight_start = None
        self.max_overlap = max(self.max_overlap, self.support_depth)
        if self.max_overlap > self.layout["max_penetration_mm"]:
            self.fail("fixture_interpenetration")
        self.peak_pin = max(self.peak_pin, pin)
        self.impulse_pin += pin*self.dt
        self.peak_face = max(self.peak_face, *face)
        self.overload = self.overload+1 if max(pin, *face) > self.layout["overload_N"] else 0
        if self.overload*self.dt >= self.layout["overload_s"]:
            self.fail("fixture_overload")
        self.support = face[nearest]
        settled = (self.guided and self.free and self.support > .5*self.weight
                   and margin >= -.02 and abs(gap) < .1 and tilt < .5
                   and np.linalg.norm(self.work.cvel[3:]) < .003
                   and np.linalg.norm(self.work.cvel[:3]) < .08)
        self.wrong_ticks = self.wrong_ticks+1 if settled and nearest else 0
        if self.wrong_ticks*self.dt >= self.dwell and not self.wrong_seat:
            self.wrong_seat = True
            self.event("wrong_seat")
        if settled and not nearest and not self.seated:
            self.seated = True
            self.event("seated")
        self.gap = gap
        self.depth = np.clip(HEIGHT-gap, 0., LENGTH) if error < 1.5 and tilt < 3 else 0.
        return settled and not nearest and not self.wrong_seat, (
            error, tilt, self.depth, gap, margin, self.support, pin,
            self.support_depth, grip)

    def metrics(self):
        xyz = self.local()
        rot = self.work.xmat.reshape(3, 3)
        return dict(lifted=self.lifted, engaged=self.engaged, guided_to_seat=self.guided,
                    wrong_seat=self.wrong_seat, last_grip_gap_mm=self.last_gap,
                    face_support_N=self.support, peak_pin_N=self.peak_pin,
                    peak_face_N=self.peak_face, pin_impulse_Ns=self.impulse_pin,
                    engagement_mm=self.depth, face_gap_mm=self.gap,
                    max_penetration_mm=self.max_overlap,
                    goal_margin_mm=margin_mm(self.dest, xyz, rot, self.radial),
                    radial_error_mm=np.linalg.norm(xyz[:2]-self.dest[:2]),
                    tilt_deg=np.degrees(np.arccos(np.clip(rot[2, 2], -1., 1.))),
                    weight_N=self.weight)


def trajectory(env, negative, *, offset_mm=0.):
    """Use the layout to plan the arm, then apply joint commands only."""
    s = env.scene
    arm, = env.arms
    path = Path(env.d, env.arms, env.protocol.hz)

    def move(name, seconds, at=None, gap=None):
        xyz = None if at is None else s.point(at+[0., 0., GRIP])
        path.move(arm, name, seconds, xyz, None if xyz is None else yaw(0.), gap)

    axis = (s.decoy if negative else s.dest)+[offset_mm, 0, 0]
    move("approach", 1.35, s.source+[0, 0, 50], .042)
    move("descend", .5, s.source)
    move("grasp", .32, gap=.016)
    move("hold", .12)
    move("lift", .62, s.source+[0, 0, 45])
    move("carry", 1., axis+[0, 0, 45])
    move("align", .62, axis+[0, 0, HEIGHT+3])
    move("settle", .15)
    move("insert", 3.70, axis+[0, 0, .35])
    move("release", .36, gap=.042)
    move("wait", .4)
    return np.asarray(path.commands)
