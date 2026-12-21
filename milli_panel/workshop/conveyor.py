"""Interception on a powered roller bed, followed by free-space transport.

Like the conveyor trials in Burkhardt et al., arXiv:2310.17923 §IV.A, the
object must be grasped in motion. Dimensions, drive parameters and speeds
below are design values for this fixture, not measurements from that study.
"""
import numpy as np
from milli_living.parts import add, body, inertia

from .base import BLUE, BRASS, DARK, GOLD, METAL, MOVING, RUBBER, WHITE, block, drum
from .transfer import Transfer, tray


# Three points of longitudinal support under a 24 mm workpiece. Coordinates
# in mm except inside the motor model, where all quantities are SI.
COUNT, PITCH, RADIUS, WIDTH = 52, 8., 3.8, 74.
SHAFT_R, CORE_R, CORE_LENGTH = 1., 3.15, 75.5
GUIDE_IN, GUIDE_OUT = 38.25, 44.25
BUSHING_LIP, SEAL, STUB = .35, .10, .50
SHAFT_LENGTH = 2*(GUIDE_OUT+BUSHING_LIP+SEAL+STUB)
STEEL, ALUMINIUM, POLYURETHANE = 7850., 2700., 1150.
AXIAL = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]])
R = RADIUS*.001
BEARING = 1.e-6  # N m s/rad


def roller_inertia():
    """Mass in kg and principal radii of gyration in mm of the coaxial stock."""
    mass = axial = transverse = 0.
    for inner, outer, length, density in (
            (0., SHAFT_R, SHAFT_LENGTH, STEEL),
            (SHAFT_R, CORE_R, CORE_LENGTH, ALUMINIUM),
            (CORE_R, RADIUS, WIDTH, POLYURETHANE)):
        part = np.pi*(outer**2-inner**2)*length*density*1.e-9
        mass += part
        axial += .5*part*(inner**2+outer**2)
        transverse += part*(3*(inner**2+outer**2)+length**2)/12
    return mass, np.sqrt(np.array([axial, transverse, transverse])/mass)


def end_supports(base, roll, i, y):
    """Draw only exposed shaft lengths. The guide encloses the bearing journal."""
    for side in (-1, 1):
        suffix = f"/{i}/{side}"

        def rotating(name, r, start, stop):
            drum(roll, name+suffix, (side*(start+stop)/2, 0, 0), r, stop-start, METAL, Q=AXIAL)

        rotating("hub", CORE_R, WIDTH/2, CORE_LENGTH/2)
        rotating("journal", SHAFT_R, CORE_LENGTH/2, GUIDE_IN)
        lip = GUIDE_OUT+BUSHING_LIP
        drum(base, "bearing"+suffix, (32+side*(GUIDE_OUT+lip)/2, y, 21-RADIUS),
             2.2, BUSHING_LIP, BRASS, Q=AXIAL)
        drum(base, "seal"+suffix, (32+side*(lip+SEAL/2), y, 21-RADIUS),
             1.65, SEAL, RUBBER, Q=AXIAL)
        rotating("spindle_tip", SHAFT_R, lip+SEAL, SHAFT_LENGTH/2)


def housing(part):
    """Sealed instrument blank. Maintain a full-width base for traction and pickup."""
    block(part, "payload", (0, 0, -2), (28, 24, 20), BLUE, **MOVING)
    block(part, "payload/gasket", (0, 0, 8.25), (25.5, 20.5, .5), RUBBER, **MOVING)
    block(part, "payload/lid", (0, 0, 9.75), (26, 21, 2.5), METAL, **MOVING)
    block(part, "label", (0, 0, 11.2), (15, 10, .4), WHITE, **MOVING)
    for j, (x, y) in enumerate(((-10, -7.5), (-10, 7.5), (10, -7.5), (10, 7.5))):
        drum(part, f"payload/bolt{j}", (x, y, 11.49), 1.25, .98, METAL, **MOVING)
        block(part, f"payload/slot{j}", (x, y, 11.99), (1.75, .35, .02), DARK,
              a=.35*j, category=0, mask=0)
    # Inertial integration uses the actual solids and offsets. The screw
    # slots are visual markings and introduce neither inertia nor contacts.
    for geom in part.findall("geom"):
        name = geom.get("name")
        if name.startswith("payload/slot"):
            continue
        density = STEEL if name.startswith("payload/bolt") else ALUMINIUM
        density = {"label": 1380., "payload/gasket": 1220.}.get(name, density)
        geom.attrib.pop("mass")
        geom.set("density", str(density))


class Conveyor(Transfer):
    grip_surface = "payload"
    # Historical belt_mm fields now measure mean roller arc and rim speed.
    channels = Transfer.channels+("belt_mm", "belt_mm_s", "payload_mm_s", "drive_N",
                                  "slip_mm_s", "supported")
    distance = .53

    def configure(self):
        self.speed = (24, 40, 58)[self.index]
        self.half = (37, 32, 28)[self.index]
        self.source = np.array([32., self.rng.uniform(-104, -88), 33.])
        mass, self.radii = roller_inertia()
        self.layout.update(source_mm=self.source, speed_mm_s=self.speed, bin_mm=self.destination,
                           bin_half_mm=self.half, drive_limit_N=8., travel_mm=222., ramp_s=.032,
                           roller_count=COUNT, pitch_mm=PITCH, radius_mm=RADIUS,
                           roller_mass_kg=mass, roller_mu=.85, bearing_Nm_s=BEARING,
                           roller_axial_kg_m2=mass*self.radii[0]**2*1.e-6,
                           shaft_diameter_mm=2*SHAFT_R, shaft_length_mm=SHAFT_LENGTH,
                           core_diameter_mm=2*CORE_R, core_length_mm=CORE_LENGTH, tread_width_mm=WIDTH,
                           shaft_density_kg_m3=STEEL, core_density_kg_m3=ALUMINIUM,
                           tread_density_kg_m3=POLYURETHANE)
        self.instruction = ("从运动的动力辊道上抓起蓝色工件，放入绿色托盘。",
                            "Pick the blue part while the rollers are moving and place it in the green tray.")
        self.moving_pick = False
        self.pick_tick = None
        self.transport_ticks = 0
        self.last_carried = None
        self.pick_speed = self.peak_drive = self.travel = 0.

    def build(self, world, base):
        tray(base, self.destination, self.half)
        block(base, "frame", (32, 8, 5), (2*GUIDE_OUT, 426, 10), DARK)
        for side in (-1, 1):
            x = 32+side*(GUIDE_IN+GUIDE_OUT)/2
            block(base, f"guide/{side}", (x, 8, 15), (GUIDE_OUT-GUIDE_IN, 426, 10), METAL)
            for y in (-177, 193):
                drum(base, f"bolt/{side}/{y}", (x, y, 20.5), 2, 1, DARK)
            block(base, f"end/{side}", (32, 8+side*210.5, 19), (2*GUIDE_IN, 5, 18), DARK)
        for i in range(COUNT):
            y = 8+(i-(COUNT-1)/2)*PITCH
            roll = body(base, f"roll/{i}", (32, y, 21-RADIUS))
            inertia(roll, self.layout["roller_mass_kg"], (0, 0, 0), self.radii)
            add(roll, "joint", name=f"shaft/{i}", type="hinge", axis=(-1, 0, 0), damping=BEARING)
            drum(roll, f"roller/{i}", (0, 0, 0), RADIUS, WIDTH, RUBBER,
                 mu=self.layout["roller_mu"], Q=AXIAL)
            end_supports(base, roll, i, y)
            # Painted timing marks at the edges have no collision geometry.
            if i % 3 == 0:
                block(roll, f"index/{i}", (31, 0, RADIUS), (8, 1.4, .1), GOLD, category=0, mask=0)
        part = body(world, self.target, self.origin+self.source, free=True)
        housing(part)

    def setup(self, m, d):
        super().setup(m, d)
        self.payload_mass = float(m.body_mass[self.target_id])
        joints = [m.joint(f"shaft/{i}").id for i in range(COUNT)]
        self.q = m.jnt_qposadr[joints]
        self.v = m.jnt_dofadr[joints]
        self.rolls = {f"roller/{i}": i for i in range(COUNT)}

    def drive(self, d):
        # The unloaded surface advances one indexed stroke. Load torque and
        # slip are resolved by the solver. No force is applied to the part.
        self.travel = float(np.mean(d.qpos[self.q]))*RADIUS
        u = d.qvel[self.v]*R
        ramp = min(1., self.tick*self.dt/self.layout["ramp_s"])
        target = min(self.speed*ramp, max(0., (self.layout["travel_mm"]-self.travel)*12))*.001
        limit = self.layout["drive_limit_N"]/COUNT
        force = np.clip(5.*(target-u)+BEARING*target/R**2, -limit, limit)
        d.qfrc_applied[self.v] = R*force
        drive = float(np.abs(force).sum())
        self.peak_drive = max(self.peak_drive, drive)
        return u*1000, drive

    def sample(self, m, d, xyz):
        rim_speeds, drive = self.drive(d)
        v = float(rim_speeds.mean())
        speed = self.work.cvel[4]*1000
        # Fix reduction order across processes with different Python hash seeds.
        active = sorted(self.rolls[k] for k in self.supports if k in self.rolls)
        supported = bool(active)
        # Use only the loaded rollers for slip. A stalled roller must not be
        # hidden by the rest of the shaft bank still turning at cruise speed.
        local = float(rim_speeds[active].mean()) if supported else 0.
        slip = local-speed if supported else 0.
        # Credit an incoming free part, not a stationary part first pushed by
        # the gripper. Require real two-finger contact through separation.
        moving = v > .8*self.speed
        if self.free and moving and local > .8*self.speed and abs(slip) < .2*self.speed:
            self.transport_ticks += 1
            if self.transport_ticks*self.dt >= .05:
                self.last_carried = self.tick
        else:
            self.transport_ticks = 0
        # The two jaws need not touch on the exact same solver step. Expire
        # approach evidence after 25 ms to reject a pinned or parked payload.
        recent = self.last_carried is not None and (self.tick-self.last_carried)*self.dt <= .025
        if not self.pinched or not moving:
            self.pick_tick = None
        elif (self.pick_tick is None and supported and recent and local > .8*self.speed
              and speed > .7*self.speed):
            self.pick_tick = self.tick
            self.pick_speed = speed
            self.event("intercept")
        was_lifted = self.lifted
        ok, values = super().sample(m, d, xyz)
        if not was_lifted and self.lifted:
            self.moving_pick = (self.pick_tick is not None and not supported
                                and (self.tick-self.pick_tick)*self.dt <= .7)
        return ok and self.moving_pick, (*values, self.travel, v, speed, drive, slip, supported)

    def metrics(self):
        return dict(super().metrics(), belt_mm=self.travel, payload_mass_kg=self.payload_mass,
                    moving_pick=self.moving_pick, intercept_mm_s=self.pick_speed,
                    peak_drive_N=self.peak_drive)
