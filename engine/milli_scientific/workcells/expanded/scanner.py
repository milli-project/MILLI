"""S23. A 44.7 x 25.4 x 25.4 mm probe with independent sprung wear surfaces."""

import math
import numpy as np
from .platform import (
    body,
    free,
    box,
    cyl,
    slide,
    PART,
    FIXED,
    I,
    EX,
    EY,
    EZ,
    X,
    rot,
    Apparatus,
    evaluation,
    certify,
    gripped,
    blocks,
)
from .multimeter import lead
from .responses import scan
from .micrometer import part, sector
from ..core import group, add

ROW = 343.0
LEVEL = 26.0
RACK = np.array([282.0, -205.0, 21.0])
ORIGIN = np.array([ROW, 0.0, LEVEL])
CENTERS = np.arange(-90.0, 91.0, 30.0)
START = -102.0
END = 102.0
SHOES = ("transmit", "receive")


BORE_SIDES = 32
HEAD_RADIUS = 3.98
POCKET_RADIUS = 4.0


def pocket_assets(root):
    # Each corner is a fan of triangular prisms ending on a tangent polygon.
    # The four axis-aligned tangents already exist on the neighbouring plate strips.
    half = math.pi / BORE_SIDES
    for i in range(1, BORE_SIDES // 4):
        corner = [POCKET_RADIUS] * 2
        arc = [
            (rot("z", (i + offset) * 360 / BORE_SIDES) @ EX)[:2] * POCKET_RADIUS / math.cos(half)
            for offset in (-0.5, 0.5)
        ]
        sector(
            root,
            f"counterbore/{i}",
            [[*point, z] for point in (corner, *arc) for z in (-2, 2)],
        )
    # A square seat beneath the flush head leaves the original 4 mm shank unobstructed.
    for i in range(4):
        points = []
        for j in (i, i + 1):
            ray = (rot("z", j * 22.5) @ EX)[:2]
            points.extend(
                [
                    ray * 2.0 / math.cos(math.pi / 16),
                    ray * POCKET_RADIUS / max(abs(ray)),
                ]
            )
        sector(root, f"seat/{i}", [[*point, z] for point in points for z in (-1.5, 1.5)])


def pocket(w, name, x, y):
    for j in range(4):
        orientation = rot("z", 90 * j)
        for i in range(1, BORE_SIDES // 4):
            part(
                w,
                f"{name}/rim{j}/{i}",
                [x, y, 24.0],
                orientation,
                f"counterbore/{i}",
                "aluminum",
                mask=FIXED,
            )
        for i in range(4):
            part(
                w,
                f"{name}/seat{j}/{i}",
                [x, y, 20.5],
                orientation,
                f"seat/{i}",
                "aluminum",
                mask=FIXED,
            )


def plate(w, root):
    pocket_assets(root)
    box(w, "mat", [357.0, -30.0, 3.5], [332.0, 459.0, 7.0], "pine")
    box(w, "backer", [376.0, 0.0, 13.0], [190.0, 342.0, 12.0], "coal")
    # Flush heads in a machined strip. Bearing flats to either side are independent of the heads.
    box(w, "flat-A", [ROW - 35.0, 0.0, 22.5], [58.0, 321.0, 7.0], "aluminum", mu=0.12)
    box(w, "flat-B", [ROW + 35.0, 0.0, 22.5], [58.0, 321.0, 7.0], "aluminum", mu=0.12)
    box(w, "flat-C", [ROW + 95.0, 0.0, 22.5], [38.0, 321.0, 7.0], "aluminum")
    for lane in range(2):
        x = ROW + 70 * lane
        last = -160.5
        for i, y in enumerate(CENTERS):
            n = f"flush{lane}/{i}"
            box(
                w,
                n + "/land",
                [x, 0.5 * (y - 4.0 + last), 22.5],
                [12.0, y - 4.0 - last, 7.0],
                "aluminum",
            )
            for j in (-1, 1):
                box(
                    w,
                    n + "/strip" + str(j),
                    [x + 5.0 * j, y, 22.5],
                    [2.0, 8.0, 7.0],
                    "aluminum",
                )
            pocket(w, n, x, y)
            cyl(w, n, [x, y, 24.0], HEAD_RADIUS, 4.0, "brushed", mu=0.25)
            cyl(w, n + "/stem", [x, y, 20.5], 2.0, 3.0, "steel")
            last = y + 4.0
        box(
            w,
            f"runout{lane}",
            [x, (160.5 + last) * 0.5, 22.5],
            [12.0, 160.5 - last, 7.0],
            "aluminum",
        )
    box(w, "holder", RACK - EZ * 7.0, [62.0, 45.0, 14.0], "ink")
    cyl(w, "anchor", [491.0, -177.0, 47.0], 5.0, 80.0, "steel")
    cyl(w, "cable-stay", [491.0, -177.0, 90.0], 8.0, 6.0, "rubber")


def carriage(w, root, mu, shim, cable, shoe, tau, shear):
    b = free(w, "scanner", RACK, 0.048, [44.7, 25.4, 25.4], com=[1.0, 0.0, 13.0])
    box(b, "grip", [0, 0, 13.8], [24.0, 25.4, 21.6], "grey", mask=PART, mu=1.18)
    for i, n in enumerate(SHOES):
        x = 2 * i - 1
        box(b, n + "/cap", [x * 17.175, 0, 13.8], [10.35, 25.4, 21.6], "abs", mask=PART)
        a = body(
            b,
            n,
            [x * 14.0, 0.0, 0.0],
            mass=shoe,
            dims=(9.0, 19.0, 3.0),
            com=(0.0, 0.0, 1.1),
        )
        slide(
            a,
            n + "/flex",
            EZ,
            [-0.08, 1.05],
            k=925.0,
            c=1.4,
            rest=(1000.0 * 9.81 * shoe / 925.0) + (shim if i else 0.0),
        )
        box(
            a,
            n + "/shoe",
            [0.0, 0.0, 0.91],
            [10.0, 18.0, 1.82],
            "ivory",
            mask=PART,
            mu=mu,
            priority=3,
            solref=f"{tau} 1.08",
            solimp=".96 .994 .000064",
            friction=f"{mu} .00003 .000006",
        )
        # A polyethylene wear strip is much softer in shear. Set its tangential
        # relaxation independently of the normal contact.
        add(
            group(root, "contact"),
            "pair",
            geom1=n + "/shoe",
            geom2=("flat-B" if i else "flat-A"),
            condim=3,
            friction=f"{mu} {mu} .00002 .000005 .000005",
            solref=f"{tau} 1.08",
            solreffriction=f"{shear} 1",
            solimp=".96 .992 .000067",
        )
        cyl(a, n + "/coil", [0, 0, 1.925], 4.65, 0.21, "copper", mask=PART)
    box(b, "separator", [0, 0, 25.0], [2.8, 24.7, 0.8], "brushed", mask=PART)
    cyl(b, "exit", [25.35, 0.0, 16.0], 4.8, 6.0, "coal", X, mask=PART)
    cyl(b, "boot", [35.35, 0.0, 16.0], 3.4, 14.0, "rubber", X, mask=PART)
    lead(root, b, w, "probe", [42.35, 0.0, 16.0], [491.0, -177.0, 93.0], cable, 0.197)


class Instrument(Apparatus):
    key = "S23"
    handles = ("grip",)
    monitor_pairs = {
        "dock": (("receive/shoe", "transmit/shoe"), "holder"),
        "left": ("transmit/shoe", "flat-A"),
        "right": ("receive/shoe", "flat-B"),
        "edge": (
            ("transmit/cap", "receive/cap", "grip", "boot", "exit"),
            ("flat-A", "flat-B", "flat-C"),
        ),
        "wrong_lane": (
            ("transmit/shoe", "receive/shoe"),
            ("flat-C",) + tuple("flush1/" + str(j) for j in range(7)),
        ),
    }
    fields = dict(
        x="mm",
        y="mm",
        z="mm",
        tilt="deg",
        heading="deg",
        pitch="mm",
        lx="mm",
        rx="mm",
        lz="mm",
        rz="mm",
        dx="mm/s",
        dy="mm/s",
    )

    def __init__(
        self,
        seed=0,
        *,
        mu=None,
        shim=0.0,
        cable=0.072,
        shoe=0.003,
        tau=0.0014,
        shear=0.045,
        defect_index=None,
        contrast=0.35,
    ):
        if defect_index is not None and (
            type(defect_index) is not int or not 0 <= defect_index < len(CENTERS)
        ):
            raise ValueError("defect_index must be None or a zero-based fastener index")
        if not 0.0 <= contrast <= 1.0:
            raise ValueError("invalid simulated contrast")
        self.defect_index = defect_index
        self.contrast = contrast
        self.shear = shear
        self.inertia = shoe
        self.tau = tau
        rng = np.random.default_rng(seed)
        self.mu = (0.11 if not seed else rng.uniform(0.090, 0.151)) if mu is None else mu
        self.shim = shim
        self.cable = cable
        self.configure(
            seed,
            dict(
                centres=CENTERS.tolist(),
                start=START,
                end=END,
                dock=RACK.tolist(),
                origin=ORIGIN.tolist(),
                height=12.5,
                pitch=28.0,
            ),
            friction=self.mu,
            shim=shim,
            lead=cable,
            shoe=shoe,
            tau=tau,
            shear=shear,
        )
        if defect_index is not None:
            self.layout["assembly"].update(defect_index=defect_index, contrast=contrast)

    def build(self, w, root):
        plate(w, root)
        carriage(w, root, self.mu, self.shim, self.cable, self.inertia, self.tau, self.shear)

    def measure(self, m, d, obs):
        p = self.pos(d, "scanner") - ORIGIN
        U = self.R(d, "scanner")
        x, y, h = p
        v = d.qvel[self.dof["scanner/free"] :][:3] * 1.0e3
        a, b = (self.xyz(d, n + "/shoe") - ORIGIN - U[:, 2] * 0.91 for n in SHOES)
        return dict(
            x=x,
            y=y,
            z=h,
            tilt=math.degrees(math.acos(np.clip(U[2, 2], -1, 1))),
            heading=math.degrees(math.atan2(U[1, 0], U[0, 0])),
            pitch=np.linalg.norm(a - b),
            lx=a[0],
            rx=b[0],
            lz=a[2],
            rz=b[2],
            dx=v[0],
            dy=v[1],
        )

    def indicate(self, m, d):
        r = self.read(m, d)
        return dict(
            left=round(r["left"], 2),
            right=round(r["right"], 2),
            **scan(r, CENTERS, HEAD_RADIUS, self.defect_index, self.contrast),
        )


def drive(
    s,
    g,
    *,
    offset=0.0,
    grip=23.44,
    pressure=0.42,
    rate=4.5,
    angle=0.0,
    jump=0.0,
    partial=False,
    hold=False,
):
    s.photo("head", "lane")
    p = np.array(g.dock) + EZ * g.height
    s.move(p + EZ * 48.0, 1.28, I, 34.0)
    s.move(p, 0.75)
    s.settle(0.28)
    s.pinch(25.86, 0.26)
    s.pinch(grip, 0.39, name="acquire")
    s.require_grip(25.10, 25.57)
    s.move(p + EZ * 38.0, 0.87)
    Q = rot("y", angle)
    start = g.start - 28.0
    end = g.end + 25.0 if not partial else g.centres[-2] + 2.0
    origin = np.array(g.origin) + EZ * g.height + EX * offset
    a = origin + EY * start
    s.move(a + EZ * 33.0, 1.23, Q)
    s.settle(0.29)
    s.move(a + EZ * 2.0, 0.68)
    s.move(a - EZ * pressure, 0.42)
    s.wait(0.18, "both")
    gauge = s.obs["display"]
    down = pressure
    if min(gauge["left"], gauge["right"]) < 0.08 and not angle:
        down += 0.15
        s.move(a - EZ * down, 0.23)
        s.wait(0.14, "seated")

    def sweep(t):
        y = start + t * (end - start)
        return origin + EY * y + EZ * (jump * math.exp(-0.5 * ((y - 30.0) / 6.0) ** 2) - down), Q

    s.track(rate, sweep, pre=0.88, corr=0.14, name="scan")
    s.wait(0.23, "runout")
    if not hold:
        s.move(origin + EY * end + EZ * 4.0, 0.43)
        s.move(origin + EY * end + EZ * 39.0, 0.70)
    s.wait(0.34, "clear")
    s.photo("head", "exit")


def score(trace, scene):
    v = evaluation(trace, scene)
    y = v["y"]
    grab = gripped(v, "grip")
    pressure = (v["left"] > 0.03) & (v["right"] > 0.03)
    both = pressure & grab
    valid = (
        both
        & (abs(v["x"]) <= 0.50)
        & (v["tilt"] <= 1.0)
        & (abs(v["heading"]) <= 1.0)
        & (abs(v["pitch"] - 28.0) <= 0.1)
    )
    v.require(v["edge"].max() < 0.005 and v["wrong_lane"].max() < 0.005, "fixture")
    v.require(v["dock"][0] > 0.02 and (both & (y < START)).any(), "start")
    touched = np.flatnonzero(both & (y < START))
    t0 = touched[0] if len(touched) else 0
    # Clock the whole pass independently of grip, shoe load or backtracking.
    # Count integrated intervals only. Still check the endpoint as a pose.
    idx = np.arange(len(y))
    entry = np.flatnonzero((idx >= t0) & (y >= START))
    begin = int(entry[0]) if len(entry) else v.N
    stop = np.flatnonzero((idx >= begin) & (y >= END))
    t1 = int(stop[0]) if len(stop) else v.N
    used = (idx >= begin) & (idx <= t1)
    v.require(len(entry) > 0 and len(stop) > 0, "short")
    v.require(grab[used].all(), "lost_grip")
    gaps = blocks((used & ~pressure)[:v.N])
    gap = max(((b - a) * v.ms for a, b in gaps), default=0.0)
    v.require(gap <= 10.0, "lift")
    v.require(abs(v["x"][used]).max(initial=0) <= 0.50, "lane")
    v.require(
        (v["tilt"][used].max(initial=0) <= 1.0) and abs(v["heading"][used]).max(initial=0) <= 1.0,
        "tilt",
    )
    # Union of continuous valid segments in millimetres, with no contribution for dwells.
    count = 0.0
    intervals = []
    for a, b in blocks(valid & (np.arange(len(y)) >= t0) & (np.arange(len(y)) <= t1), 2):
        intervals.append((max(START, y[a:b].min()), min(END, y[a:b].max())))
    cursor = START
    for a, b in sorted(intervals):
        count += max(0.0, b - max(a, cursor))
        cursor = max(cursor, b)
    cover = count / (END - START)
    v.require(cover >= 0.98, "coverage")
    passed = []
    for j, x in enumerate(CENTERS):
        candidates = np.flatnonzero(valid & used & (abs(y - x) < 0.75))
        if len(candidates) and (not passed or passed[-1] < candidates[0]):
            passed.append(int(candidates[0]))
        else:
            v.require(False, "window/" + str(j))
    v.require((valid & (y > END)).any(), "exit")
    ok, ms = v.terminal((v["z"] > 3.0) & (y > END) & grab, 150)
    v.require(ok, "raised")
    return certify(
        v,
        primary=cover,
        coverage=cover,
        hold_ms=ms,
        windows=len(passed),
        longest_ms=gap,
        grip_loss_ms=np.count_nonzero((used & ~grab)[:v.N]) * v.ms,
        lateral_mm=abs(v["x"][used]).max(initial=0.0),
        tilt_deg=v["tilt"][used].max(initial=0.0),
        left_N=v["left"][used].mean() if used.any() else 0.0,
        right_N=v["right"][used].mean() if used.any() else 0.0,
    )
