"""S14 probe seating with an uncalibrated geometric lift-off reading."""

import math
import numpy as np
from .platform import (
    body,
    free,
    box,
    cyl,
    slide,
    shaft,
    PART,
    EZ,
    EX,
    EY,
    X,
    I,
    rot,
    Apparatus,
    gripped,
    terminal,
    evaluation,
    certify,
    blocks,
)
from ..core import group, add, mm
from .micrometer import part, sector
from .responses import film
from .withdraw import withdraw

CENTER = np.array([355.0, -14.0, 21.0])
DOCK = np.array([327.0, -178.0, 42.0])
HEIGHT = 45.0
MEASURE = np.array(
    [
        [340.0, -69.0, 21.12],
        [353.0, -54.0, 21.12],
        [340.0, -39.0, 21.12],
        [352.0, 41.0, 21.0],
        [362.0, -70.0, 21.12],
    ]
)
CABLE = np.array([504.0, -76.0, 110.0])
RING = tuple(f"shoe/{j}" for j in range(8))
SHOE_RADIUS = 4.03
FOIL_CENTER = np.array([-3.0, -41.0])
FOIL_HALF = np.array([34.5, 36.0])
FOIL_HEIGHT = 0.120


def substrate(w):
    b = body(w, "stock", CENTER)
    box(b, "bench/pad", [0, 0, -10.5], [277.0, 259.0, 19.0], "ink")
    box(b, "bench/mat", [0.0, 0.0, -20.5], [264.0, 246.0, 1.0], "rubber")
    box(b, "carrier", [0.0, 0.0, -0.74], [250.0, 238.0, 0.52], "abs")
    # MK52 drawing, 252 x 241 mm, 5 mm corner radii. Exclude the notch margins from the working land.
    box(b, "steel", [0, 0, -0.24], [252.0, 222.0, 0.48], "brushed", mu=0.52)
    for side in (-1, 1):
        box(b, "sheet/rail" + str(side), [0.0, 113.25 * side, -0.24], [252.0, 4.5, 0.48], "brushed")
        box(b, "sheet/tail" + str(side), [0.0, 118.0 * side, -0.24], [242.0, 5.0, 0.48], "brushed")
        for j in (-1, 1):
            cyl(
                b,
                "sheet/rim" + str(side) + str(j),
                [121.0 * j, side * 115.5, -0.24],
                5.0,
                0.48,
                "brushed",
            )
        for s in (-1, 1):
            box(b, f"clip/{side}/{s}", [126.0 * s, side * 69.0, 1.25], [13.0, 22.0, 2.5], "blue")
            cyl(b, f"fastener/{side}/{s}", [131.0 * s, side * 69.0, 3.15], 2.32, 1.3, "steel")
    box(
        b, "foil", [*FOIL_CENTER, FOIL_HEIGHT / 2], [*(2 * FOIL_HALF), FOIL_HEIGHT], "film", mu=0.54
    )
    box(b, "foil/flag", [-4.0, -81.0, 0.125], [51.0, 8.0, 0.25], "amber")
    box(b, "foil/bar", [28.0, -41.0, 1.1], [4.0, 65.0, 2.0], "blue")
    cyl(w, "park", DOCK - 6.0 * EZ, 19.0, 12.0, "ink")
    cyl(w, "stow", DOCK - 21.0 * EZ, 13.0, 18.0, "brushed")
    cyl(w, "dock/foot", DOCK - 36.0 * EZ, 25.0, 12.0, "coal")
    cyl(w, "mast", CABLE - [0, 0, 55.0], 6.0, 110.0, "brushed")
    cyl(w, "mast/foot", CABLE - [0, 0, 105.0], 14.0, 10.0, "ink")
    box(w, "mast/cleat", CABLE + [0, 0, 4.0], [20.0, 14.0, 8.0], "coal")


def stylus(w, root, k):
    probe = free(w, "gauge", DOCK, 0.020, (15.0, 15.0, 39.0), com=(0, 0, 26.0))
    box(probe, "probe/grip", [0.0, 0.0, 27.0], [13.0, 15.0, 27.0], "coal", mask=PART, mu=1.30)
    cyl(probe, "probe/top", [0.0, 0.0, 42.75], 6.5, 4.5, "anodic", mask=PART)
    cyl(probe, "probe/cap", [0.0, 0.0, 12.0], 6.3, 3.0, "blue", mask=PART)
    cyl(probe, "probe/guide", [0.0, 0.0, 8.5], 5.0, 4.0, "brushed", mask=PART)
    cyl(probe, "probe/strain", [9.0, 0.0, 40.0], 2.0, 6.0, "rubber", X, mask=PART)
    stem = body(probe, "face", mass=0.003, com=(0.0, 0.0, 3.0), dims=(9.0, 9.0, 6.0))
    slide(stem, "compliance", EZ, [-0.005, 1.6], c=1.45, k=740.0, rest=-0.038)
    # The spring seat has a limited angular yield. Probe axis and tip orientation are checked separately.
    for letter, axis in (("x", EX), ("y", EY)):
        shaft(
            stem,
            "tip/" + letter,
            axis,
            [-0.195, 0.195],
            p=(0.0, 0.0, 3.0),
            c=0.00065,
            k=0.21,
            inertia=1.1e-6,
        )
    cyl(stem, "probe/tip", [0.0, 0.0, 3.7], 4.15, 3.0, "satin", mask=PART)
    cyl(stem, "probe/pole", [0.0, 0.0, 1.13], 1.38, 2.14, "optic", mask=PART)
    # A narrow magnetic pole remains recessed. Eight independent lands interrogate four quadrants.
    points = []
    for z in (0.0, 2.2):
        for a in (-22.5, 22.5):
            points.append(rot("z", a) @ [2.65, 0.0, z])
        for a in np.linspace(-22.5, 22.5, 17):
            points.append(rot("z", a) @ [SHOE_RADIUS, 0.0, z])
    sector(root, "annular-pad", points)
    for j, g in enumerate(RING):
        part(
            stem,
            g,
            [0.0, 0.0, 0.0],
            rot("z", 45.0 * j),
            "annular-pad",
            "steel",
            mu=0.52,
            solref=".002 1.15",
        )
    add(probe, "site", name="strain", pos=mm([12, 0, 40.0]), size=".0006", rgba="0 0 0 0")
    add(w, "site", name="support", pos=mm(CABLE), size=".0006", rgba="0 0 0 0")
    # Weak strain relief. Free length is taken up by the service loop seen in the studio.
    line = add(
        group(root, "tendon"),
        "spatial",
        name="flex",
        stiffness=k,
        damping=0.018,
        width=".001",
        springlength=".02 .182",
        rgba=".08 .09 .11 1",
    )
    add(line, "site", site="strain")
    add(line, "site", site="support")


def shoe_clearance(p, normal):
    # Conservative lower bound over the entire tilted ring. A partial overlap
    # with the foil is referenced to its upper face, not the steel below.
    offset = np.maximum(np.abs(p[:2] - CENTER[:2] - FOIL_CENTER) - FOIL_HALF, 0.0)
    surface = CENTER[2] + (FOIL_HEIGHT if offset @ offset <= SHOE_RADIUS**2 else 0.0)
    return p[2] - surface - SHOE_RADIUS * math.hypot(normal[0], normal[1])


class Instrument(Apparatus):
    key = "S14"
    handles = ("probe/grip",)
    monitor_pairs = {"dock": (RING, "park")}
    for i in range(4):
        for n in ("steel", "foil"):
            monitor_pairs[n + str(i)] = (RING[2 * i : 2 * i + 2], n)
    fields = dict(
        px="mm",
        py="mm",
        pz="mm",
        tip="mm",
        angle="deg",
        foil_N="N",
        steel_N="N",
        contact="N",
        min_N="N",
        count="1",
        axis_deg="deg",
        strain="N",
        clearance="mm",
    )

    def __init__(self, seed=0, *, k=None):
        self.stiffness = (
            (0.32 if not seed else float(np.random.default_rng(seed).uniform(0.22, 0.52)))
            if k is None
            else k
        )
        self.configure(
            seed,
            dict(dock=DOCK.tolist(), points=MEASURE.tolist(), length=HEIGHT),
            stiffness=self.stiffness,
        )

    def build(self, w, root):
        substrate(w)
        stylus(w, root, self.stiffness)

    def measure(self, m, d, obs):
        p = self.pos(d, "face")
        u = self.R(d, "face")[:, 2]
        a = math.degrees(math.acos(np.clip(u[2], -1.0, 1.0)))
        sheet = [obs["steel" + str(i)] for i in range(4)]
        film = [obs["foil" + str(i)] for i in range(4)]
        allforces = [x + y for x, y in zip(sheet, film)]
        return dict(
            px=p[0],
            py=p[1],
            pz=p[2],
            angle=a,
            tip=self.mm(d, "compliance"),
            axis_deg=math.degrees(math.acos(np.clip(self.R(d, "gauge")[2, 2], -1.0, 1.0))),
            contact=sum(allforces),
            min_N=min(allforces),
            count=sum(f > 0.002 for f in allforces),
            foil_N=sum(film),
            steel_N=sum(sheet),
            strain=self.stiffness * max(0.0, d.ten_length[m.tendon("flex").id] - 0.182),
            clearance=shoe_clearance(p, u),
        )

    def indicate(self, m, d):
        row = self.read(m, d)
        return dict(
            seated=bool(row["tip"] > 0.17),
            thickness_um=film(row, CENTER[2]),
        )


def drive(
    s,
    g,
    *,
    probe=0.58,
    depth=0.0,
    grasp=13.35,
    tilt=0.0,
    amount=5,
    misplace=0.0,
    raise_mm=6.5,
    repeat=False,
):
    pickup = np.array(g.dock) + [0, 0, 21.0]
    s.photo("head", "dock")
    s.move(pickup + EZ * 51.0, 1.17, I, 25.0)
    s.move(pickup, 0.68)
    s.settle(0.22)
    s.pinch(15.32, 0.25)
    s.pinch(grasp, 0.38, name="carried")
    s.require_grip(14.8, 15.16)
    s.move(pickup + [0, 0, 23.0], 0.65)
    s.photo("wrist", "grip")
    readings = []
    q = rot("y", tilt)
    for i, target in enumerate(g.points[:amount]):
        bottom = np.array(target) + [misplace if i == 2 else 0.0, 0.0, 0.0]
        if repeat and i == 1:
            bottom = np.array(g.points[0])
        p = bottom + 21.0 * q[:, 2]
        above = p + [0.0, 0.0, raise_mm]
        if not i:
            s.move(above + [0, 0, 32.0], 1.38, q)
            s.move(above, 0.64)
        else:
            s.move(above, 0.44 + 0.005 * np.linalg.norm(s.targets[0][0] - above), q)
        s.settle(0.19)
        s.move(p + 0.40 * EZ, 0.34)
        s.move(p - probe * EZ, 0.35)
        s.wait(0.11)
        if not s.obs["display"]["seated"]:
            s.move(p - EZ * (probe + 0.30), 0.25)
            s.wait(0.08)
        response = s.obs["display"]["seated"]
        s.note("sample", ordinal=i, contact=response)
        s.wait(0.28)
        readings.append(response)
        s.move(p + EZ * 0.84, 0.58)
        s.wait(0.09)
        s.move(above, 0.44)
        s.wait(0.16)
        s.note("air", open=not s.obs["display"]["seated"])
    s.move(s.targets[0][0] + EZ * 38.0, 0.63, I)
    s.move(pickup + EZ * 23.0, 1.36, I)
    s.move(pickup + EZ * 0.6, 0.57)
    s.move(pickup - EZ * 0.16, 0.27)
    s.wait(0.2)
    s.pinch(26.0, 0.28, name="returned")
    s.move(pickup + EZ * 48.0, 0.58)
    # Stay at least 24 mm above the docked probe during the lateral exit.
    withdraw(s, 0, [348.0, -175.0, 146.0], 0.68, 48.0, g.dock[2] + HEIGHT + 24.0)
    s.wait(0.48, name="clear")
    s.photo("head", "meter")
    s.note("sequence", seated=readings)


def score(trace, scene):
    v = evaluation(trace, scene)
    held = gripped(v, "probe/grip")
    # Count each visit once, including bounce as the sprung foot unloads.
    # A new acquisition cannot start until the whole probe has cleared 2 mm.
    spans = []
    for start, stop in blocks(v["clearance"] < 2.0):
        active = np.flatnonzero(v["contact"][start:stop] > 0.015)
        if len(active):
            spans.append((start + int(active[0]), start + int(active[-1]) + 1))
    v.require(len(spans) == 5, "count")
    v.require((v["dock"][0] > 0.045) and np.ptp(v["strain"]) > 0.002, "no_load")
    maxdrift = 0.0
    worst = 0.0
    angle = 0.0
    previous = None
    results = []
    for i, (a, b) in enumerate(spans):
        if i >= len(MEASURE):
            break
        if previous is not None:
            v.require(v["clearance"][previous:a].max(initial=0.0) >= 2.0, "retouch")
        previous = b
        channel = "steel_N" if i == 3 else "foil_N"
        v.require(np.min(v[channel][a:b][v["contact"][a:b] > 0.015]) > 0.01, "zone")
        x = v["px"][a:b]
        y = v["py"][a:b]
        lateral = math.hypot(np.ptp(x), np.ptp(y))
        d = np.max(np.hypot(x - MEASURE[i, 0], y - MEASURE[i, 1]))
        valid = held[a:b] & (v["count"][a:b] == 4) & (v["min_N"][a:b] > 0.002)
        period = max([0.0] + [(j - k) * v.ms for k, j in blocks(valid)])
        v.require(period >= 200.0, "quadrants")
        maxdrift = max(maxdrift, lateral)
        worst = max(worst, d)
        angle = max(angle, v["angle"][a:b].max(), v["axis_deg"][a:b].max())
        results.append(dict(ms=period, x=x.mean(), y=y.mean(), force_N=v["contact"][a:b].mean()))
    v.require(worst <= 0.50, "mark")
    v.require(maxdrift <= 0.10, "drag")
    v.require(angle <= 2.0, "tilt")
    dock = terminal(v, (v["dock"] > 0.05) & (v["angle"] < 2.5), 220, "park")
    return certify(
        v,
        primary=angle,
        hold_ms=dock,
        error_mm=worst,
        drift_mm=maxdrift,
        spots=results,
        peak_N=v["contact"].max(),
    )
