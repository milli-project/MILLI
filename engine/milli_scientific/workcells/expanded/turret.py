"""S07, a four-stop objective carousel with a spring ball and 10x/40x test slide."""

import math
import numpy as np
import cv2
from .platform import (
    body,
    box,
    cyl,
    ball,
    slide,
    shaft,
    PART,
    FIXED,
    HANDS,
    EX,
    X,
    EZ,
    rot,
    Apparatus,
    gripped,
    terminal,
    evaluation,
    certify,
    blocks,
)
from ..core import add, group, mm, quat
from .dials import Turn, thread, coupler, controls
from . import scope

KEYS = ("stage-u", "objective", "stage-v", "fine")
KNOBS = scope.layout(KEYS)
PITCH = 4.6
STEP = 0.22
RATIO = 3.0
DM = 1.35
R = 41.0
RB = 1.7
DROP = DM - RB * (
    math.hypot(1.0, (R * math.cos(math.pi / 60) - (R - DM)) / (R * math.sin(math.pi / 60))) - 1.0
)
ARCS = (0, 3, 15, 30, 45, 60, 75, 87, 90)
PARTS = tuple(f"click/{i}/{j}" for i in range(4) for j in range(len(ARCS) - 1))


def revolver(w, root, preload):
    scope.frame(w, KNOBS, idler=False, drives={"objective": dict(drag=0.0011, c=0.0005)})
    rotor = body(w, "turret", scope.D, mass=0.155, com=(0, 0, -19), dims=(66, 66, 62))
    shaft(rotor, "index", EZ, [-3.0, 94.0], c=0.00014)
    cyl(rotor, "boss", [0, 0, 0], 26.0, 12.0, "anodic", mask=PART)
    for j, (a, b) in enumerate(zip(ARCS, ARCS[1:])):
        pts = []
        for z in (-6.0, 6.0):
            for q in (a, b):
                pts.append(rot("z", q) @ [26.02, 0, z])
            # Preserve both straight detent ramps. Only the running arc is circular.
            count = 2 if a == 0 or b == 90 else 1 + 2 * (b - a)
            for q in np.linspace(a, b, count):
                pts.append(rot("z", q) @ [R - (DM if q in (0, 90) else 0.0), 0, z])
        key = f"cam-sector-{j}"
        add(group(root, "asset"), "mesh", name=key, vertex=mm(np.ravel(pts)))
        for i in range(4):
            add(
                rotor,
                "geom",
                name=f"click/{i}/{j}",
                type="mesh",
                mesh=key,
                material="lab-coal",
                quat=quat(rot("z", 90.0 * i)),
                group=1,
                contype=PART,
                conaffinity=HANDS | FIXED,
                density="0",
                solref=".0013 1.1",
                solimp=".984 .999 .00004",
                friction=".08 .000001 .000001",
            )
    scope.objectives(rotor)
    u = body(w, "index-plunger", scope.D + [R + RB - DROP, 0.0, 0.0], mass=0.0038, dims=(7, 4, 4))
    slide(u, "plunger", EX, [-0.19, 1.6], c=0.72, k=330.0, rest=-preload)
    ball(
        u, "detent", [0, 0, 0], RB, "steel", mu=0.045, solref=".0011 1.1", solimp=".987 .999 .00004"
    )
    cyl(u, "ram", [4.0, 0.0, 0.0], 1.44, 5.0, "steel", X)
    box(w, "plunger/carrier", scope.D + [58.0, 0, 4.0], [16.0, 14.0, 26.0], "anodic")
    cyl(w, "plunger/nut", scope.D + [68.0, 0, 0], 3.1, 4.0, "brass", X)
    coupler(root, "index", "objective", RATIO)
    slide_table = scope.stage(w, True, True)
    # Flush spring steel edge on the swept side. A high 2 mm rail here collides at 37 degrees.
    from ..core import mm as dims

    lip = slide_table.find("./geom[@name='holder/back']")
    lip.set("pos", dims([0.0, 15.0, 100.55]))
    lip.set("size", dims([41.0, 2.0, 0.55]))
    for k, n, r in zip(("stage-u", "stage-v", "fine"), ("x", "y", "z"), (PITCH, PITCH, STEP)):
        thread(root, k, "stage/" + n, r)


class Instrument(Apparatus):
    key = "S07"
    ports = ("eyepiece",)
    handles = tuple(k + "/grip" for k in KEYS)
    monitor_pairs = {
        "ball_N": ("detent", PARTS),
        "lens_N": (
            tuple(f"glass/{j}/{part}" for j in range(4) for part in ("nose", "front")),
            ("slide", "holder/lip", "holder/back", "holder/toe", "holder/arm", "holder/bolt"),
        ),
    }
    fields = dict(
        x_um="um",
        y_um="um",
        z_um="um",
        turret_deg="deg",
        error="deg",
        slot="mm",
        seated="1",
        center_um="um",
        offset_x="um",
        offset_y="um",
        sharp="1",
        focus_um="um",
        mag="x",
        captor="deg",
        clearance="mm",
        visible="bit",
    )

    def __init__(self, seed=0, *, off=None, shift=None, preload=0.35):
        rng = np.random.default_rng(seed)
        self.off = np.array(
            ([98.0, -84.0] if seed == 0 else rng.choice([-1, 1], 2) * rng.uniform(71.0, 122.0, 2))
            if off is None
            else off
        )
        self.shift = (7.4 if not seed else float(rng.uniform(6.3, 8.2))) if shift is None else shift
        self.preload = preload
        self.configure(
            seed,
            dict(
                knobs=KNOBS,
                pitch=PITCH,
                ratio=RATIO,
                step=STEP,
                low=1800.0,
                high=450.0,
                mark="ring-1",
            ),
            origin=self.off.tolist(),
            focal_um=self.shift,
            compression=preload,
        )

    def build(self, w, root):
        revolver(w, root, self.preload)

    def measure(self, m, d, obs):
        a = self.deg(d, "index")
        slot = self.mm(d, "plunger")
        low = abs(a) < 45.0
        mag = 10 if low else 40
        active = "glass/0/front" if low else "glass/1/front"
        nose = self.xyz(d, active)
        p = self.xyz(d, "slide")
        dx = (p[0] - nose[0]) * 1000.0 + self.off[0]
        dy = (p[1] - nose[1]) * 1000.0 + self.off[1]
        z = (p[2] - 100.6) * 1000.0
        defocus = z - (0.0 if low else self.shift)
        sharp = math.exp(-0.5 * (defocus / (23.0 if low else 2.75)) ** 2)
        return dict(
            x_um=self.mm(d, "stage/x") * 1000.0,
            y_um=self.mm(d, "stage/y") * 1000.0,
            z_um=z,
            turret_deg=a,
            error=abs(a - 90.0),
            slot=slot,
            seated=1.0 - slot / DROP,
            center_um=math.hypot(dx, dy),
            offset_x=dx,
            offset_y=dy,
            sharp=sharp,
            focus_um=defocus,
            mag=mag,
            captor=self.deg(d, "objective"),
            clearance=scope.axial_gap(self, m, d, active),
            visible=int(math.hypot(dx, dy) < 9000.0 / mag - 92.0),
        )

    def expose(self, m, d, cam):
        r = self.measure(m, d, {})
        scale = 18000.0 / r["mag"] / 234.0
        x, y = scope.xy()
        x = x * scale - r["offset_x"]
        y = y * scale - r["offset_y"]
        radius = x * x + y * y
        disk = (radius >= 62.0**2) & (radius < 92.0**2)
        decoy = (x - 397.0) ** 2 + (y + 178.0) ** 2 < 80.0**2
        a = np.where(disk | decoy, 26.0, 185.0)
        # A filled fiducial must not be confused with the open calibration annulus.
        a = np.where((np.abs(x - 397.0) < 51) & (np.abs(y + 178.0) < 51.0), 130.0, a)
        phase = np.cos(x * math.pi / 10.0)
        a = np.where((np.abs(x) < 40.0) & (np.abs(y) < 37.0), 172.0 + 66.0 * r["sharp"] * phase, a)
        return scope.field(a), dict(name=cam, um_per_pixel=scale)


def observe(s):
    a, cal = s.photo("eyepiece", "retained-feature")
    scale = cal["um_per_pixel"]
    n, labels, stats, c = cv2.connectedComponentsWithStats(np.uint8((a > 10) & (a < 68)))
    valid = []
    for j in range(1, n):
        u, v, w, h, count = stats[j]
        if (
            abs(w * scale - 184.0) < 17.0
            and abs(h * scale - 184.0) < 17.0
            and 0.28 < count / (w * h) < 0.53
        ):
            valid.append(c[j])
    if len(valid) != 1:
        raise ValueError("calibration annulus missing or not unique")
    u, v = valid[0]
    x, y = (u - 119.5) * scale, (119.5 - v) * scale
    region = a[
        round(v - 30 / scale) : round(v + 30 / scale), round(u - 33 / scale) : round(u + 33 / scale)
    ]
    contrast = float(np.ptp(region)) / 132.0
    s.note("annulus", x=x, y=y, contrast=contrast)
    return np.array([x, y]), contrast


def drive(s, g, *, trim=True, offset=0.0, skip_axis=False, focus_error=0.0, coarse=3.75):
    wheel = Turn(s, g.knobs)
    s.photo("head", "station")
    residual, _ = observe(s)
    for i, name in enumerate(("stage-u", "stage-v")):
        if i == 1 and skip_axis:
            continue
        wheel.index(name, -residual[i] / g.pitch)
        residual, _ = observe(s)
    wheel.index("objective", 90.0 / g.ratio + offset, rate=0.68, grip=2.65)
    if not offset or abs(offset) < 0.06:
        residual, c0 = observe(s)
        if trim:
            # Split the travel between two grasps, and focus by the measured test-grid modulation.
            wheel.index("fine", coarse / g.step)
            residual, c1 = observe(s)
            if c1 <= c0:
                raise ValueError("fine motion failed to improve contrast")
            advance = 2.75 * math.sqrt(-2.0 * math.log(min(1.0, max(0.004, c1))))
            wheel.enter("fine")
            wheel.turn((advance + focus_error) / g.step)
            observe(s)
            wheel.exit()
    wheel.park()
    if not offset:
        observe(s)


def score(trace, scene):
    v = evaluation(trace, scene)
    h = gripped(v, "objective/grip")
    v.require(np.max(v["lens_N"]) < 0.0001 and v["clearance"].min() > 0.025, "slide_contact")
    v.require((v["seated"][0] >= 0.9) and v["ball_N"][0] > 0.025, "initial_stop")
    v.require(all(controls(v, k) for k in ("stage-u", "stage-v")), "registration")
    lifted = (v["slot"] > 0.84 * DROP) & h & (v["ball_N"] > 0.015)
    v.require(lifted.any() and np.ptp(v["turret_deg"][lifted]) > 65.0, "missed_shoulder")
    v.require(
        (v["seated"][-1] >= 0.9) and (v["error"][-1] <= 0.3) and v["ball_N"][-1] > 0.025,
        "index_lock",
    )
    low = (
        (v["mag"] == 10)
        & (abs(v["turret_deg"]) < 0.3)
        & (v["center_um"] <= 90.0)
        & (v["sharp"] >= 0.9)
        & (v["pads"] == 0)
    )
    high = (
        (v["mag"] == 40)
        & (v["error"] <= 0.3)
        & (v["seated"] >= 0.9)
        & (v["ball_N"] > 0.025)
        & (v["visible"] > 0)
    )
    pre = blocks(low, v.steps(150))
    v.require(pre and lifted.any() and pre[0][0] < np.flatnonzero(lifted)[0], "low_center")
    focus = blocks(high & gripped(v, "fine/grip"), v.steps(180))
    v.require(len(focus) >= 2, "missing_second_grasp")
    if len(focus) >= 2:
        i, j = focus[0][0], focus[-1][1] - 1
        v.require(
            v["sharp"][j] - v["sharp"][i] > 0.5 and abs(v["z_um"][j] - v["z_um"][i]) > 3.0,
            "no_refocus",
        )
    valid = high & (v["center_um"] <= 22.5) & (v["sharp"] >= 0.90)
    ms = terminal(v, valid, 350)
    return certify(
        v,
        primary=v["error"][-1],
        contrast=v["sharp"][-1],
        hold_ms=ms,
        focus_um=v["focus_um"][-1],
        position_um=v["center_um"][-1],
        return_fraction=v["seated"][-1],
        shoulder_mm=v["slot"].max(),
        min_clearance=v["clearance"].min(),
        focus_grasps=len(focus),
    )
