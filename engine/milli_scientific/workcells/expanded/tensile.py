"""S22. Vertical double-ended fixture. Public Open-Pull 1BA profile, physical 1 N check."""

from pathlib import Path
import math
import numpy as np
from .platform import (
    body,
    box,
    cyl,
    slide,
    shaft,
    PART,
    EX,
    EY,
    EZ,
    Y,
    rot,
    Apparatus,
    certify,
    evaluation,
    gripped,
    terminal,
    blocks,
    transfer,
)
from ..core import add, group, fmt
from .micrometer import sector, part
from .dials import thread

C = np.array([327.0, 0.0, 94.0])
STOCK = C + [-54.0, 0.0, -4.0]
CENTERS = (42.0, -42.0)
KEYS = ("upper", "lower")
NECKS = tuple(f"curve{j}/{k}" for j in range(9) for k in KEYS)
HANDLE = -54.0
LEAD = 10.4  # micrometres per degree on this laboratory fixture
GAP = 0.092
FREE = 0.012


def stock_inertia(profile, grams):
    """Principal moments of the solid 4 mm extrusion in the mounted frame, kg m²."""
    # The STL supplies the positive half-width x at each positive height z.
    # Reflect both axes. Integrate the land, shoulders and grip flats separately.
    z, x = profile.T
    z = np.r_[0.0, z]
    x = np.r_[x[0], x]
    # All integrands (x, x³, z² x) are at most cubic within a straight segment.
    t = (0.5 + np.array([-1.0, 1.0]) / math.sqrt(12.0))[:, None]
    height = z[:-1] + t * np.diff(z)
    width = x[:-1] + t * np.diff(x)
    area = width * np.diff(z)
    xx = np.average(width**2 / 3.0, weights=area)
    zz = np.average(height**2, weights=area)
    variance = np.array([xx, 4.0**2 / 12.0, zz])
    return grams * 1e-9 * (variance.sum() - variance)


def coupon(w, root):
    # Public STL is an extrusion. Decompose at each distinct X. Each segment is
    # convex, end flats are a single box. No intersecting convex hull on the shoulders.
    src = Path(__file__).with_name("OpenPull-1BA.stl")
    rows = np.array([s.split()[1:] for s in src.read_bytes().splitlines() if b"vertex" in s], float)
    pts = np.unique(np.abs(rows[:, :2]), axis=0)
    assert len(pts) == 11 and list(pts[:, 0][[0, 9, 10]]) == [15.0, 29.0, 55.0]
    b = body(w, "strip", STOCK)
    grams = 4.7
    add(b, "inertial", pos="0 0 0", mass=grams * 0.001, diaginertia=fmt(stock_inertia(pts, grams)))
    add(b, "freejoint", name="strip/free")
    box(b, "land", [0, 0, 0], [5.0, 4.0, 30.0], "ivory", mask=PART, mu=1.0)
    for j, (p, q) in enumerate(zip(pts[:9], pts[1:10])):
        label = "step-" + str(j)
        sector(
            root,
            label,
            [[a * u, b * 2.0, h] for h, u in (p, q) for a in (-1, 1) for b in (-1, 1)],
        )
        for h, k in zip((0, 180), KEYS):
            part(b, f"curve{j}/{k}", [0, 0, 0], rot("x", h), label, "ivory", mu=0.7)
    for k, d in zip(KEYS, CENTERS):
        box(
            b,
            k + "/sample",
            [0, 0, d],
            [2 * pts[-1, 1], 4.0, 26.0],
            "ivory",
            mask=PART,
            mu=0.72,
        )
    p = STOCK - 55.0 * EZ
    box(w, "tray", p - 9.5 * EZ, [33.0, 32.0, 19.0], "ink")
    for j in (-1, 1):
        box(w, "keeper" + str(j), p + [0.0, 4.1 * j, 5.0], [16.0, 4.0, 10.0], "sea")


def testframe(w):
    box(w, "platen", [367.0, 0.0, 8.0], [290.0, 240.0, 16.0], "grey")
    box(w, "foot", [363.0, 0.0, 24.0], [34.0, 64.0, 16.0], "steel")
    for i in (-1, 1):
        cyl(w, "pillar" + str(i), [464.0, i * 95.0, 115.0], 9.0, 198.0, "brushed")
        cyl(w, "boss" + str(i), [464.0, i * 95.0, 22.0], 14.0, 12.0, "coal")
    box(w, "linkage", [464.0, 0.0, 217.0], [50.0, 222.0, 18.0], "steel")
    box(w, "actuator", [411.0, 0.0, 197.0], [143.0, 37.0, 22.0], "grey")
    cyl(w, "load-cell", [351.0, 0.0, 179.0], 14.0, 14.0, "brushed")
    cyl(w, "coupler", [351.0, 0.0, 166.4], 6.0, 13.0, "steel")
    box(w, "screen", [529.0, 0.0, 130.0], [5.0, 214.0, 228.0], "acrylic")


def head(w, root, k, z, failed, load, stiffness):
    # Upper jaw pair is supported by the counterbalanced test crosshead.
    s = 1 if z > 0 else -1
    prop = dict(gravcomp=1) if load else {}
    b = body(w, k, C + EZ * z, mass=0.315 if load else None, dims=(50.0, 56.0, 26.0), **prop)
    if load:
        slide(b, "crosshead", EZ, [0.0, 0.95], c=11.0, k=18.0)
        add(
            group(root, "actuator"),
            "motor",
            name="witness",
            joint="crosshead",
            ctrllimited="true",
            ctrlrange="0 1",
            gear=1,
        )
    box(b, k + "/shank", [24.0, 0.0, s * 15.5], [19.0, 25.0, 13.0], "satin", mask=PART)
    box(b, k + "/bridge", [22.0, -5.0, 0.0], [13.0, 51.0, 18.0], "steel", mask=PART)
    box(b, k + "/bar", [5.0, 14.0, 0.0], [24.0, 10.0, 19.0], "brushed", mask=PART)
    box(b, k + "/tail", [5.0, -24.0, 0.0], [24.0, 11.0, 19.0], "steel", mask=PART)
    box(b, k + "/back", [0, 6.3, 0.0], [15.0, 5.4, 17.0], "coal", mask=PART)
    box(
        b,
        k + "/fixed",
        [0, (3.6 + 2 + GAP) * 0.5, 0.0],
        [12.0, 1.60 - GAP, 16.0],
        "brushed",
        mask=PART,
        mu=0.8,
        priority=2,
        solref=".0013 1.22",
        solimp=".983 .999 .00004",
    )
    # Captive screw. Its rotation is driven by the fingers. A compressible washer
    # transmits thrust into the unthreaded jaw. The return lip picks it up on reversal.
    t = body(
        b,
        k + "/screw",
        [0, HANDLE, 0],
        mass=0.034,
        dims=(16.0, 45.0, 16.0),
        com=(0.0, 10.0, 0.0),
        **prop,
    )
    shaft(t, k + "/turn", EY, [-6.0, 39.0], c=0.00027, drag=0.0098, inertia=3.2e-6)
    slide(t, k + "/advance", EY, [-0.12, 0.45], c=14.0, inertia=0.018)
    thread(root, k + "/turn", k + "/advance", LEAD)
    cyl(t, k + "/key", [0, 0, 0], 8.0, 15.7, "pine", Y, mask=PART, mu=1.4)
    cyl(t, k + "/thread", [0, 16.0, 0], 3.15, 16.3, "brushed", Y, mask=PART)
    cyl(t, k + "/stem", [0, 38.5, 0], 3.15, 5.4, "brushed", Y, mask=PART)
    spring = body(
        t,
        k + "/washer",
        [0.0, 42.50 - FREE, 0.0],
        mass=0.0035,
        dims=(9.0, 1.0, 9.0),
        **prop,
    )
    slide(spring, k + "/squeeze", EY, [-0.165, 0.012], k=stiffness, c=22.0, inertia=0.020)
    cyl(spring, k + "/washer-rim", [0, -0.25, 0], 4.6, 0.5, "gold", Y, mask=PART)
    box(
        spring,
        k + "/disk",
        [0, 0.25, 0],
        [6.0, 0.50, 6.0],
        "gold",
        mask=PART,
        mu=0.14,
        priority=3,
        friction=".14 .000008 .0000005",
        solref=".0023 1.10",
        solimp=".984 .999 .00004",
    )
    jaw = body(b, k + "/jaw", mass=0.019, dims=(17.0, 8.0, 16.0), com=(0, -7.0, 0.0), **prop)
    slide(jaw, k + "/jaw_y", EY, [-0.018, 0.44], c=14.0, drag=0.021, inertia=0.016)
    shaft(jaw, k + "/twist", EY, [-5.0, 5.0], c=0.00021, inertia=4.6e-7)
    box(jaw, k + "/plate", [0, -7.25, 0], [16.0, 7.5, 16.0], "steel", mask=PART, mu=0.24)
    box(
        jaw,
        k + "/moving",
        [0, -(3.50 + 2 + GAP) * 0.5, 0.0],
        [12.0, 1.50 - GAP, 16.0],
        "coal",
        mask=PART,
        mu=0.8,
        priority=2,
        solref=".0013 1.22",
        solimp=".983 .999 .00004",
    )
    # Shoulder bolt and lost motion on withdrawal, outside the working face.
    box(jaw, k + "/lip", [-6.85, -12.1, 0], [2.0, 2.2, 4.0], "steel", mask=PART)
    box(jaw, k + "/ear", [-6.85, -14.0, 0], [2.0, 1.6, 6.0], "steel", mask=PART)
    box(t, k + "/return", [-6.8, 41.34, 0], [1.6, 1.0, 1.8], "steel", mask=0)
    # Exact geometric stop on the keyed washer, separate from the free running screw.
    add(
        group(root, "tendon"),
        "fixed",
        name=k + "/capture",
        limited="true",
        range="-.00028 .000048",
        solreflimit=".0012 1.1",
        solimplimit=".985 .999 .00004",
    )
    cap = root.find("./tendon/fixed[@name='" + k + "/capture']")
    for tag, coeff in (("jaw_y", 1), ("advance", -1)):
        add(cap, "joint", joint=k + "/" + tag, coef=coeff)
    cyl(jaw, k + "/dowel", [11.7, -7.4, 0.0], 1.4, 7.6, "gold", Y, mask=PART)
    box(jaw, k + "/arm", [9.0, -7.4, 0.0], [2.0, 4.0, 2.3], "steel", mask=PART)
    for j in (-1, 1):
        box(
            b,
            k + "/way" + str(j),
            [11.7, -7.4, j * (3.44 if not failed else 4.28)],
            [5.0, 11.0, 4.0],
            "ink",
            mask=PART,
        )


class Instrument(Apparatus):
    key = "S22"
    ports = ("marks",)
    proof_load = 1.0
    handles = ("land", "upper/key", "lower/key")
    monitor_pairs = {"support": ("tray", "lower/sample")}
    fields = dict(x="mm", y="mm", z="mm", tilt="deg", twist="deg", pull="N", lift="mm")
    for k in KEYS:
        for face in ("fixed", "moving"):
            monitor_pairs[k + "/" + face] = (k + "/" + face, k + "/sample")
            monitor_pairs[k + "/" + face + "_err"] = (k + "/" + face, NECKS + ("land",))
        monitor_pairs[k + "/thrust"] = (k + "/disk", k + "/plate")
        monitor_pairs[k + "/guide"] = (k + "/dowel", (k + "/way-1", k + "/way1"))
        fields.update(
            {
                k + "/x": "mm",
                k + "/depth": "mm",
                k + "/a": "deg",
                k + "/travel": "mm",
                k + "/run": "mm",
                k + "/angle": "deg",
                k + "/pin": "mm",
                k + "/pin_offset": "mm",
                k + "/seat": "mm",
            }
        )

    def __init__(self, seed=0, *, failed=False, stiffness=None):
        rng = np.random.default_rng(seed)
        self.failed = failed
        self.stiff = (
            (38600.0 if not seed else rng.uniform(36300.0, 40900.0))
            if stiffness is None
            else stiffness
        )
        self.noise = np.zeros(3) if not seed else rng.uniform(-0.012, 0.012, 3)
        self.configure(
            seed,
            dict(
                stock=STOCK.tolist(),
                place=C.tolist(),
                screw_y=HANDLE,
                centers=CENTERS,
                scale=71.0,
                lead=LEAD,
            ),
            pin=not failed,
            stiffness=self.stiff,
            calibration=self.noise.tolist(),
        )

    def build(self, w, root):
        testframe(w)
        coupon(w, root)
        for k, z in zip(KEYS, CENTERS):
            head(w, root, k, z, self.failed, k == "upper", self.stiff)
            if k == "upper":
                # Parent filtering on a translating crosshead must not remove the guide stops.
                for j in (-1, 1):
                    add(
                        group(root, "contact"),
                        "pair",
                        geom1=k + "/dowel",
                        geom2=k + "/way" + str(j),
                        solref=".0013 1.22",
                        solimp=".986 .999 .00004",
                    )

    def ready(self, m, d):
        self.aux = np.array([m.actuator("witness").id])

    def measure(self, m, d, obs):
        p = self.pos(d, "strip") - C
        x, y, z = p
        u = self.R(d, "strip")
        out = dict(
            x=x,
            y=y,
            z=z,
            tilt=math.degrees(math.acos(np.clip(u[2, 2], -1.0, 1.0))),
            twist=math.degrees(math.atan2(u[1, 0], u[0, 0])),
            pull=d.actuator_force[self.aux[0]],
            lift=self.mm(d, "crosshead"),
        )
        for k, v in zip(KEYS, CENTERS):
            dz = self.pos(d, k)[2] - C[2]
            offset = p + u[:, 2] * ((dz - z) / max(u[2, 2], 0.01))
            out[k + "/x"] = offset[0]
            out[k + "/depth"] = z + v * u[2, 2] - dz
            out[k + "/a"] = self.deg(d, k + "/turn")
            out[k + "/travel"] = self.mm(d, k + "/advance")
            out[k + "/run"] = self.mm(d, k + "/jaw_y")
            out[k + "/angle"] = self.deg(d, k + "/twist")
            out[k + "/pin"] = min(
                abs(self.xyz(d, k + "/way" + str(j))[2] - self.pos(d, k)[2]) - 3.40 for j in (-1, 1)
            )
            out[k + "/pin_offset"] = self.xyz(d, k + "/dowel")[2] - self.pos(d, k)[2]
            # Project the entire 12 x 16 mm jaw footprint onto the coupon axis.
            remaining = []
            for name in ("fixed", "moving"):
                face = k + "/" + name
                rotation = self.U(d, face)
                half = m.geom_size[self.geom[face]] * 1000
                centre = self.xyz(d, face) - self.pos(d, "strip") - v * u[:, 2]
                normal = rotation[:, 1] * (-1 if name == "fixed" else 1)
                shift = abs((centre + half[1] * normal) @ u[:, 2])
                reach = (
                    abs(rotation[:, 0] @ u[:, 2]) * half[0]
                    + abs(rotation[:, 2] @ u[:, 2]) * half[2]
                )
                remaining.append(13.0 - shift - reach)
            out[k + "/seat"] = min(remaining)
        return out

    def expose(self, m, d, cam):
        p = self.pos(d, "strip") - C + self.noise
        # Two end windows of a comparator: off-axis registration and end-depth marks.
        py, px = np.mgrid[:120, :240]
        im = np.empty((240, 240))
        for j, h in enumerate(CENTERS):
            u = p + (self.R(d, "strip")[:, 2] - EZ) * h
            d2 = (px - 119.5 - 71.0 * u[0]) ** 2 + (py - 59.5 - 71.0 * u[2]) ** 2
            im[j * 120 : j * 120 + 120] = (
                25.0
                + 204.0 * np.exp(-d2 / 6.5)
                + 25.0 * (abs(px - 119.5) < 1.0)
                + 12.0 * (abs(py - 59.5) < 1.0)
            )
        return np.uint8(np.minimum(255.0, im)), dict(name=cam, px_mm=71.0)


def inspect(s, g):
    im, _ = s.photo("marks", "registration")
    pts = []
    for k in range(2):
        a = np.maximum(im[120 * k : 120 * k + 120].astype(float) - 67.0, 0.0)
        if a.sum() < 50:
            raise RuntimeError("registration lost")
        pts.append(
            np.array(
                [
                    (a @ (np.arange(240.0) - 119.5)).sum(),
                    ((np.arange(120.0) - 59.5) @ a).sum(),
                ]
            )
            / a.sum()
            / g.scale
        )
    s.note("registration", upper=pts[0].tolist(), lower=pts[1].tolist())
    return np.array(pts)


def drive(
    s,
    g,
    *,
    left=65.0,
    right=45.0,
    holder=3.1,
    drivegap=13.85,
    step=27.0,
    start=-27.0,
    end=2,
    shift=0.0,
    vertical=0.0,
    skew=0.0,
    advance=0.0,
    proof=True,
    engage=1.6,
    stage=9,
    rx=0.0,
    rz=-90.0,
    correction=True,
    zleft=-2.0,
    prep=48.0,
):
    s.photo("head", "open")
    p = np.asarray(g.stock) + [0, engage, zleft]
    Q = rot("x", -left) @ rot("z", rz)
    # Arc the camera bracket away from the test-frame crossbar during
    # the approach. The stock pose and the contact trajectory are unchanged.
    transfer(s, 0, p + EY * prep, Q, 17.0, 1.61, 0.080, "lateral")
    s.move(p + EY * 27.0, 0.76, i=0)
    s.move(p, 0.68, i=0)
    s.settle(0.25, 0, "acquire")
    s.pinch(5.54, 0.26, 0)
    s.pinch(holder, 0.43, 0, "strip")
    s.require_grip(4.85, 5.12)
    s.move(p + EZ * 4.0, 0.51, i=0)
    s.settle(0.27, 0, "raised")
    if stage == 1:
        return
    target = np.array(g.place) + [0.0, engage + advance, zleft]
    s.move(target - EX * 24.0, 0.78, i=0)
    s.settle(0.26, 0, "lip")
    s.move(target, 0.99, i=0)
    s.settle(0.33, 0, "aligned")
    readings = inspect(s, g)
    if correction:
        for _ in range(2):
            u, w = readings.mean(axis=0)
            if abs(u) + abs(w) < 0.042:
                break
            target -= [u, 0.0, w]
            s.move(target, 0.32, i=0)
            s.settle(0.21, 0, "trim")
            readings = inspect(s, g)
    if shift or vertical or skew:
        target += EX * shift + EZ * vertical
        s.move(target, 0.33, rot("y", skew) @ Q, i=0)
        s.settle(0.22, 0, "test")
    if stage == 2:
        return
    for i in range(end):
        h = g.centers[i]

        def grip(a, distance=0.0):
            return np.array(g.place) + [
                0.0,
                g.screw_y - 4.0 + (a - start) * g.lead * 0.001 - distance,
                h + rx,
            ], rot("y", a) @ rot("x", right) @ rot("z", -90.0)

        P, U = grip(start, 33.0)
        if i == 0:
            transfer(s, 1, P, U, 25.0, 1.91, 0.025, "tool")
        else:
            s.move(P, 1.23, U, 26.0, 1, "lower")
        P, U = grip(start, 22.0)
        s.move(P, 0.66, U, 25.0, 1)
        P, U = grip(start)
        s.move(P, 0.58, U, 22.0, 1)
        s.settle(0.25, 1, "engage")
        s.pinch(16.39, 0.31, 1)
        s.pinch(drivegap, 0.39, 1, "held")
        s.require_grip(15.5, 16.3, 1)
        s.track(
            1.27,
            lambda t: grip(start + t * step),
            i=1,
            name="seating",
            pre=0.94,
            corr=0.25,
        )
        s.wait(0.19, "clamp")
        s.pinch(24.0, 0.32, 1)
        s.move(grip(start + step, 33.0)[0], 0.91, i=1, name="out")
        s.wait(0.26, "return")
        inspect(s, g)
    if stage == 3:
        return
    s.pinch(15.0, 0.35, 0, "liberated")
    s.move(target + EY * prep, 0.94, i=0)
    s.wait(0.37, "released")
    if proof:
        s.challenge()
    s.wait(0.40, "settled")
    s.photo("head", "both")
    s.photo("marks", "proof")


def score(trace, scene):
    v = evaluation(trace, scene)
    support = gripped(v, "land")
    v.require(support.any() and v["support"][0] > 0.01, "load")
    clamp = v["pads"] == 0
    g = v["tilt"] <= 0.50
    slips = []
    times = []
    forces = []
    for k in KEYS:
        opposite = (v[k + "/fixed"] > 0.08) & (v[k + "/moving"] > 0.08)
        hands = gripped(v, k + "/key", 1) & support
        begins = np.flatnonzero(opposite & hands)
        if len(begins):
            times.append(int(begins[0]))
        v.require(len(begins) > 0, "seat/" + k)
        v.require(
            v[k + "/pin"].max() <= 0.075
            and np.max(np.abs(v[k + "/pin_offset"])) <= 0.075
            and np.max(np.abs(v[k + "/angle"])) < 0.48,
            "guide/" + k,
        )
        v.require(not (v[k + "/moving_err"] + v[k + "/fixed_err"] > 0.005).any(), "shoulder")
        v.require(abs(v[k + "/x"][-1]) <= 0.30, "lateral")
        v.require(abs(v[k + "/depth"][-1]) <= 0.50, "depth")
        g &= (abs(v[k + "/x"]) <= 0.30) & (abs(v[k + "/depth"]) <= 0.50) & (v[k + "/seat"] > 0)
        clamp &= opposite & (v[k + "/thrust"] > 0.10)
        forces.extend([v[k + "/fixed"][-1], v[k + "/moving"][-1]])
    if len(times) == 2:
        v.require(times[0] < times[1], "order")
    v.require(v["tilt"][-1] <= 0.50, "tilt")
    start = blocks(v["pull"] > 0.9999, v.steps(300))
    v.require(len(start) == 1, "proof")
    for a, b in start:
        check = slice(max(0, a - v.steps(70)), b + 1)
        v.require((g & clamp)[check].all(), "seating")
        for k in KEYS:
            slips.append(np.ptp(v[k + "/depth"][check]))
    slip = max(slips, default=0.0)
    v.require(slip <= 0.10, "slip")
    ms = terminal(v, clamp & g & (v["pull"] < 0.001), 300)
    return certify(
        v,
        primary=slip,
        hold_ms=ms,
        N=forces,
        maximum_x_mm=max(abs(v[k + "/x"][-1]) for k in KEYS),
        proof_N=v["pull"].max(),
        tilt_deg=v["tilt"][-1],
        depth_mm=[v[k + "/depth"][-1] for k in KEYS],
        travel_mm=[v[k + "/run"][-1] for k in KEYS],
        proof_ms=sum((b - a) * v.ms for a, b in start),
    )
