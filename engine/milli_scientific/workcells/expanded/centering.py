"""S09. Polarising stage with a five position objective carrier and three rolling contacts."""

import math
import numpy as np
from ..core import add, group, mm, quat
from .platform import (
    body,
    box,
    cyl,
    shape,
    shaft,
    slide,
    PART,
    HANDS,
    FIXED,
    EZ,
    EX,
    EY,
    rot,
    Apparatus,
    terminal,
    evaluation,
    certify,
)
from .dials import Turn, thread, coupler, controls
from . import scope

KEYS = ("optic-u", "azimuth", "optic-v", "slide-u", "slide-v")
KNOBS = scope.layout(KEYS)
RATE = 3.0
GAIN = 2.5
PIXELS = 1.04
R = 64.0
SECTORS = tuple(f"rim/{k}" for k in range(30))
SLOTS = (0.0, 120.0, 240.0)
# Private collision bits above the six shared rig masks. Only the rolling
# pair uses the curved support. The full cylinder remains active for hands,
# all other moving parts and the visible surface.
RIM, SHELL, TREAD = 1 << 6, 1 << 7, 1 << 8


def bearing(w, root):
    rim = body(w, "stage/race", scope.ORIGIN, mass=0.092, com=(0, 0, 94.0), dims=(84.0, 84.0, 12.0))
    slide(rim, "runout/u", EX, [-0.035, 0.035], c=21.0, k=4800.0)
    slide(rim, "runout/v", EY, [-0.035, 0.035], c=21.0, k=4800.0)
    shaft(rim, "stage/turn", EZ, c=0.00018)
    vertices = []
    for h in (-5.0, 5.0):
        for a in (-6.0, 6.0):
            vertices.append(rot("z", a) @ [16.0, 0, h])
        # A 1-degree step gives 2.44 um chord sag. Keep each convex sector below 64 vertices.
        for a in np.linspace(-6.0, 6.0, 29):
            vertices.append(rot("z", a) @ [R, 0, h])
    add(group(root, "asset"), "mesh", name="turning-ring", vertex=mm(np.ravel(vertices)))
    for j, name in enumerate(SECTORS):
        add(
            rim,
            "geom",
            name=name,
            type="mesh",
            mesh="turning-ring",
            pos=mm([0, 0, 94.5]),
            quat=quat(rot("z", 12.0 * j)),
            material="lab-anodic",
            group=1,
            contype=RIM,
            conaffinity=HANDS | FIXED | PART,
            solref=".0014 1.2",
            solimp=".974 .999 .00004",
            density="0",
            friction=".15 .000001 .000001",
        )
    for j, a in enumerate(SLOTS):
        T = rot("z", a)
        v = T[:, 0]
        p = scope.ORIGIN + v * (R + 5.0) + [0, 0, 94.5]
        b = body(w, "guide-" + str(j), p, mass=0.008, dims=(10.0, 10.0, 8.0))
        slide(b, f"guide/{j}/slide", v, [-0.08, 0.1], k=2100.0, rest=-0.085, c=2.0)
        wheel = body(b, f"guide/{j}", mass=0.004, dims=(9.0, 9.0, 8.0))
        shaft(wheel, f"guide/{j}/spin", EZ, c=0.00000012)
        cyl(
            wheel, f"guide/{j}", [0, 0, 0], 5.0, 8.0, "brushed",
            mask=SHELL, aff=HANDS | PART, mu=0.17,
        )
        # Both axes are constrained to stay parallel. In the radial plane
        # the ellipsoid has exactly the same 5 mm support function, but no
        # pair of coincident axial flats for the convex solver to confuse.
        shape(
            wheel, f"guide/{j}/tread", "ellipsoid", [0, 0, 0], [5.0, 5.0, 4.0],
            "brushed", mask=TREAD, aff=RIM, show=False, mu=0.17,
        )
        cyl(b, f"guide/{j}/hub", [0, 0, 4.7], 1.8, 1.4, "brass")
        box(w, f"guide/{j}/arm", p - v * 8.0 - EZ * 8.8, [33.0, 10.0, 5.0], "brushed", T)
    plate = body(rim, "slide/carrier", mass=0.041, dims=(91, 60, 5), com=(0, 0, 100.5))
    slide(plate, "stage/u", EX, [-0.18, 0.18], c=1.0)
    slide(plate, "stage/v", EY, [-0.18, 0.18], c=1.0)
    shaft(plate, "stage/slip", EZ, [-0.22, 0.22], drag=0.0043, c=0.00023)
    for j in (-1, 1):
        box(
            plate, "bridge/" + str(j), [0, j * 18.0, 99.75], [98.0, 12.0, 0.5], "brushed", mask=PART
        )
    scope.sample(plate)
    for tag in ("holder/back", "holder/lip"):
        lip = plate.find("./geom[@name='" + tag + "']")
        pos = np.fromstring(lip.get("pos"), sep=" ") * 1000.0
        size = np.fromstring(lip.get("size"), sep=" ") * 1000.0
        pos[2] = 100.55
        size[2] = 0.55
        lip.set("pos", mm(pos))
        lip.set("size", mm(size))
    # Shallow countersunk pivot head clears the 20x objective through the full rotation.
    screw = plate.find("./geom[@name='holder/bolt']")
    screw.set("pos", mm([43.0, 12.0, 102.38]))
    screw.set("size", mm([3.1, 0.38]))
    coupler(root, "stage/turn", "azimuth", RATE)


def rotation(a):
    c = math.cos(math.radians(a))
    h = math.sin(math.radians(a))
    return np.array([[c, -h], [h, c]])


class Instrument(Apparatus):
    key = "S09"
    ports = ("eyepiece",)
    handles = tuple(k + "/grip" for k in KEYS)
    monitor_pairs = {f"normal{j}": (f"guide/{j}/tread", SECTORS) for j in range(3)}
    monitor_pairs["interference"] = (
        tuple(f"glass/{j}/{part}" for j in range(5) for part in ("nose", "front")),
        ("slide", "holder/bolt", "holder/lip", "holder/toe", "holder/arm", "holder/back"),
    )
    fields = dict(
        u="um",
        v="um",
        radius="um",
        omega="deg/s",
        azimuth="deg",
        index_deg="deg",
        slip="deg",
        axis_u="um",
        axis_v="um",
        mount_u="um",
        mount_v="um",
        runout="um",
        clearance="mm",
        pitch="deg",
        visible="bit",
    )

    def __init__(self, seed=0, *, off=None, mount=None):
        rng = np.random.default_rng(seed)
        self.off = np.array(
            ([36.0, -23.0] if not seed else rng.choice([-1, 1], 2) * rng.uniform(26.0, 43.0, 2))
            if off is None
            else off
        )
        self.mount = np.array(
            ([-32.0, 21.0] if not seed else rng.choice([-1, 1], 2) * rng.uniform(23.0, 34.0, 2))
            if mount is None
            else mount
        )
        self.configure(
            seed,
            dict(knobs=KNOBS, ratio=RATE, pitch=GAIN, pixels_um=PIXELS),
            optic=self.off.tolist(),
            mount=self.mount.tolist(),
        )

    def build(self, w, root):
        # Resolve sub-micron radial compression before the overlapping axial
        # extents of the roller and rim become a spurious 9 mm contact.
        group(root, "option").set("ccd_tolerance", "1e-10")
        scope.frame(w, KNOBS, polar=True, drives={"azimuth": dict(drag=0.0024, c=0.00035)})
        bearing(w, root)
        b = body(w, "turret", scope.D, mass=0.180, com=(0, 0, -15), dims=(58.0, 58.0, 54.0))
        slide(b, "optic/u", EX, [-0.20, 0.20], c=3.0)
        slide(b, "optic/v", EY, [-0.20, 0.20], c=3.0)
        cyl(b, "turret/disk", [0, 0, 0], 41.0, 11.88, "anodic", mask=PART)
        scope.objectives(b, 5)
        for k, feed in zip(
            (KEYS[0], KEYS[2], KEYS[3], KEYS[4]), ("optic/u", "optic/v", "stage/u", "stage/v")
        ):
            thread(root, k, feed, GAIN)

    def measure(self, m, d, obs):
        a = self.deg(d, "stage/turn")
        slip = self.deg(d, "stage/slip")
        u = self.off[0] + self.mm(d, "optic/u") * 1000.0
        v = self.off[1] + self.mm(d, "optic/v") * 1000.0
        x, y = (
            self.mm(d, "stage/u") * 1000.0 + self.mount[0],
            self.mm(d, "stage/v") * 1000.0 + self.mount[1],
        )
        ur = self.mm(d, "runout/u") * 1000.0
        vr = self.mm(d, "runout/v") * 1000.0
        c = math.cos(math.radians(a))
        h = math.sin(math.radians(a))
        mx = self.mm(d, "stage/u") * 1000.0
        my = self.mm(d, "stage/v") * 1000.0
        dx = mx * c - my * h + ur - u
        dy = mx * h + my * c + vr - v
        c = math.cos(math.radians(a + slip))
        h = math.sin(math.radians(a + slip))
        dx += self.mount[0] * c - self.mount[1] * h
        dy += self.mount[0] * h + self.mount[1] * c
        r = math.hypot(dx, dy)
        return dict(
            u=dx,
            v=dy,
            radius=r,
            azimuth=a,
            omega=math.degrees(d.qvel[self.dof["stage/turn"]]),
            pitch=a + slip,
            index_deg=self.deg(d, "azimuth"),
            slip=slip,
            axis_u=u,
            axis_v=v,
            mount_u=x,
            mount_v=y,
            runout=math.hypot(ur, vr),
            visible=int(r < 102.0),
            clearance=scope.axial_gap(self, m, d, "glass/0/front"),
        )

    def indicate(self, m, d):
        return dict(azimuth=round(self.deg(d, "stage/turn"), 2))

    def expose(self, m, d, cam):
        r = self.measure(m, d, {})
        x, y = scope.xy()
        x = x / PIXELS - r["u"]
        y = y / PIXELS - r["v"]
        c = math.cos(math.radians(-r["pitch"]))
        h = math.sin(math.radians(-r["pitch"]))
        u = x * c - y * h
        v = x * h + y * c
        # Crossed Nicols. Simulate grain extinction sectors and a drilled reference dot with two short arms.
        p = (
            np.floor((u + 11.0 * np.sin(v * 0.051)) / 44.0) * 1.4
            + np.floor((v - 5.0 * np.cos(u * 0.079)) / 37.0) * 0.65
        )
        shade = (
            85.0 + 97.0 * np.sin(2.0 * (math.radians(r["pitch"]) + p)) ** 2 + 6.0 * np.sin(v * 0.27)
        )
        shade = np.where(
            ((np.abs(u) < 0.7) & (np.abs(v) < 23.0)) | ((np.abs(v) < 0.7) & (np.abs(u) < 23.0)),
            54.0,
            shade,
        )
        shade = np.where(
            u * u + v * v < 7.2**2, 224.0 + 25.0 * np.exp(-0.046 * (u * u + v * v)), shade
        )
        return scope.field(shade), dict(name=cam, pixels_um=PIXELS)


def observe(s):
    im, cal = s.photo("eyepiece", "centering")
    r = scope.sample_centroid(np.maximum(im.astype(float) - 224.0, 0.0)) / cal["pixels_um"]
    a = s.obs["display"]["azimuth"]
    s.note("fiducial", x=r[0], y=r[1], angle=a)
    return r, a


def drive(s, g, *, check=4, offset=0.0, mount=True):
    wheel = Turn(s, g.knobs)
    s.photo("head", "setup")
    m0, a0 = observe(s)

    def advance(target):
        angle = s.obs["display"]["azimuth"]
        wheel.index(
            "azimuth", (target - angle) / g.ratio, read=angle / g.ratio, rate=0.78, grip=2.25
        )
        return observe(s)

    advance(a0 + 90.0)
    m1, a1 = advance(a0 + 180.0)
    ecc = np.linalg.solve(rotation(a0) - rotation(a1), m0 - m1)
    correction = m0 - rotation(a0) @ ecc
    for i, k in enumerate(("optic-u", "optic-v")):
        wheel.index(k, (correction[i] + (offset if i == 0 else 0.0)) / g.pitch)
        observe(s)
    if mount:
        for i, k in enumerate(("slide-u", "slide-v")):
            wheel.index(k, -ecc[i] / g.pitch)
            observe(s)
    for j in range(check):
        advance(a1 + 90.0 * (j + 1))
    wheel.park()
    observe(s)


def score(trace, scene):
    v = evaluation(trace, scene)
    runs = controls(v, "azimuth")
    touches = [controls(v, k) for k in ("optic-u", "optic-v", "slide-u", "slide-v")]
    v.require(all(touches), "missed_adjustment")
    v.require(len(runs) >= 3, "no_inspection")
    radius = travel = runout = 0.0
    if all(touches):
        lo = min(t[0][0] for t in touches)
        start = max(t[-1][-1] for t in touches)
        a = v["azimuth"]
        v.require(179.0 <= a[lo] - a[0] <= 181.0, "no_half_turn")
        v.require(
            max(touches[i][-1][1] for i in (0, 1)) < min(touches[j][0][0] for j in (2, 3)),
            "slide_first",
        )
        segment = a[start:]
        travel = segment[-1] - segment[0]
        v.require(
            359.0 <= travel <= 361.0 and np.max(np.maximum.accumulate(segment) - segment) < 0.28,
            "incomplete_turn",
        )
        b = np.arange(1, 5) * 90.0
        v.require(all((abs(segment - segment[0] - x) <= 1.0).any() for x in b), "quadrants")
        v.require((v["visible"][start:] > 0).all(), "lost_mark")
        radius = v["radius"][start:].max()
        runout = np.max(v["runout"][start:])
        v.require(radius <= 15.0, "drift")
        v.require(
            all(
                np.ptp(v[name][start:]) < 1.0 for name in ("axis_u", "axis_v", "mount_u", "mount_v")
            ),
            "correction_during_check",
        )
        v.require(
            np.min(v["clearance"][start:]) > 6.1 and np.ptp(v["clearance"][start:]) < 0.002,
            "defocus",
        )
        v.require(
            all((v["normal" + str(j)][start:] > 0.015).mean() > 0.95 for j in range(3)),
            "loose_support",
        )
    v.require(not v["interference"].any(), "nose_contact")
    v.require(np.max(np.abs(v["slip"])) < 0.15, "slipped")
    ms = terminal(v, (v["radius"] <= 15.0) & (abs(v["omega"]) < 0.25), 300)
    return certify(
        v,
        primary=radius,
        hold_ms=ms,
        travel_deg=travel,
        runout_um=runout,
        clamp_deg=np.ptp(v["slip"]),
        terminal_um=v["radius"][-1],
        steps=len(runs),
    )
