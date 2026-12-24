"""S16 paired contact on an unpowered, separately addressed KiCad test coupon."""

import math
import numpy as np
from .platform import (
    body,
    free,
    box,
    cyl,
    ball,
    ring,
    slide,
    PART,
    EZ,
    I,
    X,
    Apparatus,
    gripped,
    terminal,
    evaluation,
    certify,
    blocks,
)
from ..core import add, group, mm
from . import display
from .responses import two_wire

PAD = 23.675
FIELD = np.array([[341.0, 95.0, PAD], [333.0, -95.0, PAD]])
DOCK = np.array([[326.0, 206.0, 23.0], [326.0, -206.0, 23.0]])
METER = np.array([512.0, 0.0, 39.5])
IDS = ("positive", "common")
COLORS = ("red", "ink")
PITCH = 3.3
NODES = tuple((i, j) for i in range(-2, 3) for j in range(-1, 2))


def point(side, n):
    i, j = NODES[n]
    return FIELD[side] + [PITCH * i, PITCH * j, 0.0]


def pad_key(k, n):
    return k + "/pad" + str(n)


FIDUCIALS = tuple(name + "/fiducial" + str(j) for name in IDS for j in (-1, 1))


def panel(w):
    box(w, "ESD", [373.0, 0.0, 3.0], [346.0, 516.0, 6.0], "ink")
    box(w, "cradle", [343.0, 0.0, 10.0], [137.0, 287.0, 8.0], "brushed")
    for i in (-1, 1):
        for j in (-1, 1):
            cyl(w, f"riser{i}{j}", [343.0 + i * 53.0, j * 130.0, 18.02], 4.55, 8.04, "brass")
            cyl(w, f"screw{i}{j}", [343.0 + i * 53.0, j * 130.0, 24.43], 2.85, 1.58, "steel")
    box(w, "mask", [343.0, 0.0, 22.84], [122.0, 275.0, 1.60], "board")
    for k, name in enumerate(IDS):
        for z in range(len(NODES)):
            p = point(k, z)
            cyl(
                w,
                pad_key(name, z),
                p - [0.0, 0.0, 0.0175],
                1.0,
                0.035,
                "gold",
                mu=0.50,
                priority=2,
                solref=".0013 1.2",
                solimp=".989 .999 .00003",
            )
        for i in (-1, 1):
            u = FIELD[k] + [14.0, i * 14.0, -0.017]
            cyl(w, name + "/fiducial" + str(i), u, 1.6, 0.034, "bright")
    box(w, "shunt", [370.0, 0.0, 29.0], [32.0, 34.0, 10.72], "coal")
    box(w, "socket", [396.0, 0.0, 35.0], [16.0, 57.0, 22.72], "blue")
    # Passive DMM panel and guarded jacks, unpowered board. No mains circuit.
    box(w, "meter/base", [486.0, 0.0, 12.0], [120.0, 158.0, 12.0], "rubber")
    box(w, "meter/shell", [461.0, 0.0, 29.25], [49.0, 111.0, 21.5], "amber")
    display.hardware(w, METER, 4, 1, scale=1.03)
    cyl(w, "meter/switch", [461.0, 0.0, 43.0], 18.0, 6.0, "ink")
    box(w, "meter/pointer", [461.0, 0.0, 48.0], [29.0, 8.0, 4.0], "grey")
    for k, (side, c) in enumerate(((1, "red"), (-1, "ink"))):
        cyl(w, f"jack{k}", [461.0, side * 38.0, 42.0], 7.0, 4.0, c)
        cyl(w, f"plug{k}", [461.0, side * 38.0, 50.0], 4.5, 12.0, "anodic")
        p = DOCK[k]
        base = body(w, IDS[k] + "/dock", p)
        box(base, IDS[k] + "/tray", [0.0, 0.0, -13.0], [60.0, 60.0, 8.0], "coal")
        for j in (-1, 1):
            box(
                base,
                IDS[k] + "/tower" + str(j),
                [j * 13.0, 0.0, 10.5],
                [7.0, 24.0, 39.0],
                "brushed",
            )
        ring(base, IDS[k] + "/rest", [0.0, 0.0, 30.0], 7.1, 16.0, 4.0, "ink", n=12)
        cyl(w, f"tie/{k}", [501.0, 188.0 * side, 63.0], 4.5, 114.0, "satin")
        box(w, f"tie/top{k}", [501.0, 188.0 * side, 122.0], [18.0, 15.0, 4.0], "coal")


def lead(root, b, w, id, p, routing, k=0.20, length=0.16):
    add(b, "site", name=id + "/out", pos=mm(p), size=".0008", rgba="0 0 0 0")
    add(w, "site", name=id + "/support", pos=mm(routing), size=".0008", rgba="0 0 0 0")
    pair = add(
        group(root, "tendon"),
        "spatial",
        name=id + "/cable",
        stiffness=k,
        damping=0.019,
        width=".0009",
        springlength=f".015 {length}",
        rgba=".08 .09 .11 1",
    )
    for tag in ("out", "support"):
        add(pair, "site", site=id + "/" + tag)


def probe(root, w, id, c, p, route, k):
    grip = free(w, id, p, 0.027, (17.0, 17.0, 78.0), com=[0, 0, 55.0])
    # A yielding sleeve on the test fixture isolates vertical loads from the fingers.
    cyl(grip, id + "/finger-guard", [0, 0, 34.5], 12.0, 5.0, c, mask=PART)
    cyl(grip, id + "/band", [0, 0, 40.0], 8.0, 6.0, "rubber", mask=PART)
    box(grip, id + "/grip", [0, 0, 63.5], [13.0, 14.0, 41.0], c, mask=PART, mu=1.1)
    cyl(grip, id + "/cap", [0, 0, 88.0], 6.45, 8.0, "rubber", mask=PART)
    cyl(grip, id + "/boot", [0, 0, 98.0], 4.8, 12.0, c, mask=PART)
    cyl(grip, id + "/relief", [6.0, 0.0, 100.0], 2.05, 7.0, "rubber", X, mask=PART)
    pen = body(grip, id + "/needle", mass=0.009, com=[0, 0, 22.0], dims=(9.0, 9.0, 30.0))
    slide(pen, id + "/travel", EZ, [-0.16, 1.32], k=970.0, rest=0.088, c=1.25)
    cyl(pen, id + "/insulation", [0, 0, 20.5], 5.5, 20.0, c, mask=PART)
    cyl(pen, id + "/safety", [0.0, 0.0, 10.0], 3.8, 1.0, "coal", mask=PART)
    cyl(pen, id + "/side", [0, 0, 5.1], 0.63, 8.8, "steel", mask=PART)
    cyl(pen, id + "/point", [0, 0, 0.4675], 0.213, 0.465, "gold", mask=PART)
    ball(pen, id + "/tip", [0, 0, 0.235], 0.235, "steel", mask=PART, mu=0.47, solref=".0013 1.25")
    lead(root, grip, w, id, [9.5, 0.0, 100.0], route, k)


class Instrument(Apparatus):
    key = "S16"
    handles = tuple(k + "/grip" for k in IDS)
    fields = {n + str(i): "mm" for i in range(2) for n in ("x", "y", "z", "radius", "tip")}

    def __init__(self, seed=0, *, targets=None, stiffness=0.23):
        rng = np.random.default_rng(seed)
        self.ids = (
            ([7, 7] if seed == 0 else [int(x) for x in rng.choice(len(NODES), size=2)])
            if targets is None
            else targets
        )
        self.points = [point(k, n) for k, n in enumerate(self.ids)]
        self.k = stiffness
        self.monitor_pairs = {}
        for i, key in enumerate(IDS):
            pad = pad_key(key, self.ids[i])
            rivals = [pad_key(k, n) for k in IDS for n in range(len(NODES)) if pad_key(k, n) != pad]
            rivals.extend(FIDUCIALS)
            self.monitor_pairs.update(
                {
                    "correct" + str(i): (key + "/tip", pad),
                    "miss" + str(i): (key + "/tip", rivals + ["mask"]),
                    "body" + str(i): (
                        [key + "/" + x for x in ("point", "side", "safety", "insulation")],
                        rivals + [pad, "mask"],
                    ),
                    "dock" + str(i): (
                        key + "/finger-guard",
                        [key + f"/rest/{i:02}" for i in range(12)],
                    ),
                }
            )
        self.configure(
            seed,
            dict(
                docks=DOCK.tolist(),
                pads=[p.tolist() for p in self.points],
                names=list(IDS),
                addresses=self.ids,
                meter=METER.tolist(),
            ),
            lead_stiffness=stiffness,
        )

    def build(self, w, root):
        panel(w)
        for i, k in enumerate(IDS):
            probe(root, w, k, COLORS[i], DOCK[i], [501.0, 188.0 * (1 - 2 * i), 124.0], self.k)

    def measure(self, m, d, obs):
        row = {}
        for i, k in enumerate(IDS):
            p = self.xyz(d, k + "/tip")
            x, y, z = p
            row.update(
                {
                    "x" + str(i): x,
                    "y" + str(i): y,
                    "z" + str(i): z - 0.235,
                    "radius" + str(i): math.hypot(x - self.points[i][0], y - self.points[i][1]),
                    "tip" + str(i): self.mm(d, k + "/travel"),
                }
            )
        return row

    def indicate(self, m, d):
        # The buffered resistance check is made only between the named test pads.
        return two_wire(self.read(m, d))

    def active(self, m, d):
        value = self.indicate(m, d)["resistance_ohm"]
        if value is not None:
            return display.names(f"{round(value * 1000):04d}")
        # The simulator uses a four-place seven-segment panel. Show OL without
        # a decimal point on an open circuit. The numeric signal is unchanged.
        return (
            display.names(" 0  ") | {f"segment/meter/2{c}" for c in "def"} | {"blank/meter/decimal"}
        )


def drive(s, g, *, overlap=True, offset=0.0, pressure=0.39, grip=12.2, wrong=False):
    docks = np.array(g.docks)
    targets = np.array(g.pads)
    targets[0, 0] += offset
    if wrong:
        targets[1, 1] += PITCH
    u = 55.0 * EZ
    s.photo("head", "panel")

    def high(i):
        return docks[i] + u + EZ * 51.0

    def pos(i):
        return targets[i] + u

    def record():
        b = s.obs["display"]["beep"]
        s.note("continuity", closed=b)
        return b

    def test(i):
        p = pos(i)
        s.move(p + EZ * 0.72, 0.52, I, i=i)
        s.move(p - EZ * pressure, 0.43, I, i=i)
        s.wait(0.22, name="test-" + g.names[i])

    def retreat(i):
        s.move(pos(i) + EZ * 1.25, 0.49, I, i=i)
        s.wait(0.12)
        s.move(pos(i) + EZ * 48.0, 0.65, I, i=i)

    # The dock ring has 7.1 mm inner radius and the probe sleeve is
    # 5.5 mm in radius. Allow 0.2 mm for pickup error and cable loading.
    # Predict lateral lag from the measured lift at the same dock, using
    # the sleeve centre 35 mm below the nominal TCP, never the object state.
    def lift(i):
        start, orientation = s.targets[i]
        peak = 0.0

        def sample(t):
            nonlocal peak
            xyz, frame = s.pose(i)
            sleeve = xyz - 35.0 * frame[:, 2]
            peak = max(peak, float(np.linalg.norm((sleeve - docks[i])[:2])))
            return start + t * (high(i) - start), orientation

        s.path(0.76, sample, i=i)
        # Same smoothstep profile. Scale the outgoing peak by the ratio
        # of peak speeds for the 51 mm lift and 49.5 mm return.
        predicted = peak * (49.5 / 51.0) * (0.76 / 0.68)
        duration = 1.05 if predicted > 7.1 - 5.5 - 0.2 else 0.68
        s.note("dock-lag", arm=i, estimate_mm=predicted, descent_s=duration)
        return duration

    descent = {}
    for i in (0, 1):
        # The upper strain relief ends 104 mm above the dock. Clear it
        # with both finger guards before approaching along the probe axis.
        s.move(high(i) + EZ * 15.0, 0.91, I, 34.0, i=i)
        s.move(docks[i] + u, 0.65, i=i)
        s.settle(0.24, i)
        s.pinch(14.41, 0.22, i)
        s.pinch(grip, 0.33, i, "pickup")
        s.require_grip(13.81, 14.12, i)
        descent[i] = lift(i)
        s.wait(0.14)
        s.move(pos(i) + EZ * 48.0, 1.10, i=i)
        s.move(pos(i) + EZ * 8.0, 0.66, i=i)
        s.settle(0.22, i, "address")
        s.photo(("left_wrist", "right_wrist")[i], "target")
    test(0)
    record()
    if not overlap:
        retreat(0)
    test(1)
    if not record() and overlap and not wrong and offset == 0.0:
        s.move(pos(1) - EZ * (pressure + 0.11), 0.27, i=1)
        record()
    s.wait(0.42, name="test")
    s.photo("head", "display")
    retreat(1)
    if overlap:
        retreat(0)
    for i in (1, 0):
        s.move(high(i), 1.10, i=i)
        s.move(docks[i] + u + EZ * 1.5, descent[i], i=i)
        s.move(docks[i] + u, 0.37, i=i)
        s.wait(0.18)
        s.pinch(25.0, 0.35, i, "stow")
        s.move(high(i), 0.73, i=i)
        s.move([368.0, (1 - 2 * i) * 193.0, 140.0], 0.77, I, 48.0, i=i)
    s.wait(0.54, name="clear")


def score(trace, scene):
    v = evaluation(trace, scene)
    active = np.ones(v.N + 1, dtype=bool)
    park = active.copy()
    radial = []
    slip = []
    peak = []
    for i, key in enumerate(IDS):
        j = str(i)
        h = gripped(v, key + "/grip", i)
        v.require(not (v["body" + j] > 0.002).any(), "sleeve" + j)
        v.require(not (v["miss" + j] > 0.002).any(), "wrong_pad" + j)
        f = v["correct" + j]
        on = f > 0.006
        err = float(v["radius" + j][on].max(initial=0.0))
        drift = 0.0
        if on.any():
            x, y = v["x" + j][on], v["y" + j][on]
            drift = math.hypot(np.ptp(x), np.ptp(y))
        v.require(err <= 0.65, "radius" + j)
        v.require(drift <= 0.15, "drift" + j)
        v.require(f.max() <= 1.0, "force" + j)
        v.require(
            (v["dock" + j][0] > 0.02) and (v["z" + j][h].max(initial=0.0) > DOCK[i, 2] + 36.0),
            "pickup" + j,
        )
        active &= (f >= 0.10) & (f <= 1.0) & h & (v["radius" + j] <= 0.65)
        park &= (v["dock" + j] > 0.02) & (f < 0.001)
        radial.append(err)
        slip.append(drift)
        peak.append(f.max())
    dwell = max([0.0] + [(b - a) * v.ms for a, b in blocks(active)])
    v.require(dwell >= 250.0, "overlap")
    ms = terminal(v, park, 220, "dock")
    return certify(
        v,
        primary=max(radial),
        hold_ms=dwell,
        at_rest_ms=ms,
        offset_mm=radial,
        slip_mm=slip,
        peak_N=peak,
    )
