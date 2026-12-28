"""S15 double-column height gauge on a sliding three-point shoe, NIST test coupon."""

from pathlib import Path
import numpy as np
import math
from .platform import (
    body,
    box,
    cyl,
    slide,
    shaft,
    ratio,
    EX,
    EY,
    EZ,
    I,
    Y,
    rot,
    PART,
    Apparatus,
    evaluation,
    certify,
    terminal,
    blocks,
)
from .dials import socket, thread, Turn
from ..core import add, group, mm

T = rot("z", -135.0)
C = np.array([364.0, 30.0, 21.0])
L = math.sqrt(2.0) * 50.0
TOPS = {
    13: (-37.0, 17.0),
    14: (-17.0, 37.0),
    15: (-27.0, 17.0),
    16: (-17.0, 27.0),
    17: (-17.0, 17.0),
}
SPOTS = {k: C + T @ [u, v, float(k)] for k, (u, v) in TOPS.items()}
BASE = SPOTS[15] + [133.0, 0.0, -15.0]
DIR = SPOTS[16][1] - SPOTS[15][1]
WHEEL = np.array([325.0, -114.0, 111.0])
PADDLE = np.array([437.0, -132.0, 94.0])
ZERO = np.array([334.0, 165.0, 92.0])
PITCH = 115.0
FOOT = ((-57.0, -34.0), (-57.0, 34.0), (55.0, 0.0))
CLAMP = 0.125
ZERO_HOLD_MS = 100
TIMING_REVISION = "s15-clock-v2"


def coupon(w, root):
    box(w, "granite", [424.0, 0.0, 10.5], [436.0, 458.0, 21.0], "abs")
    b = body(w, "NIST", C, T)
    # NIST Test Artifact online.STL, public domain. Transform from the original print coordinate system.
    add(
        group(root, "asset"),
        "mesh",
        name="NIST-2014",
        file=str(Path(__file__).with_name("NIST-2014.stl")),
        scale=".001 .001 .001",
    )
    add(
        b,
        "geom",
        name="NIST/print",
        type="mesh",
        mesh="NIST-2014",
        pos=mm([-L, -L, 0.0]),
        material="lab-brushed",
        group=2,
        contype=0,
        conaffinity=0,
        density=0,
    )
    box(b, "NIST/block", [0, 0, 5.0], [100.0, 100.0, 10.0], "satin", rot("z", 45.0), show=False)
    for k, (x, y) in TOPS.items():
        box(
            b,
            "NIST/" + str(k),
            [x, y, (10.0 + k) * 0.5],
            [10.0, 10.0, k - 10.0],
            "brushed",
            show=False,
        )
    for j in (0, 1):
        for u in (-50.0, -40.0, -30.0, -20.0, 20.0, 30.0, 40.0, 50.0):
            cyl(
                b,
                f"post/{j}/{u}",
                [0.0, u, 13.5] if j else [u, 0.0, 13.5],
                2.0,
                7.0,
                "brushed",
                show=False,
            )
    cyl(b, "NIST/bore", [0.0, 0.0, 13.5], 10.0, 7.0, "brushed", show=False)
    # The shallow roughness marks outside the travel corridor stay on the optical mesh.


def stand(w, root, clear):
    b = body(w, "column", BASE, mass=3.71, com=(0.0, 0.0, 89.0), dims=(134.0, 91.0, 273.0))
    slide(b, "base/y", EY, [-29.0, 17.0], c=3.0)
    slide(b, "base/z", EZ, [-0.2, 0.38], c=25.0)
    shaft(b, "base/pitch", EY, [-0.6, 0.6], c=0.035)
    shaft(b, "base/roll", EX, [-0.6, 0.6], c=0.035)
    for i, (x, y) in enumerate(FOOT):
        cyl(
            b,
            "sole/" + str(i),
            [x, y, 1.75],
            8.0,
            3.5,
            "steel",
            mask=PART,
            priority=2,
            mu=0.064,
            solref=".0015 1.4",
        )
    box(b, "base", [0.0, 0.0, 13.0], [135.0, 91.0, 19.0], "grey", mask=PART)
    box(b, "cast/sole", [3.0, 0.0, 33.75], [120.0, 68.0, 22.5], "brushed", mask=PART)
    for j in (-1, 1):
        cyl(b, f"column/{j}", [j * 16.5, 0.0, 250.0], 7.5, 410.0, "steel", mask=PART)
    box(b, "cap", [0.0, 0.0, 462.5], [68.0, 34.0, 15.0], "grey", mask=PART)
    handle = PADDLE - BASE
    box(
        b,
        "base/arm",
        [-35.0, (handle[1] - 47.0) * 0.5, 14.0],
        [17.0, -handle[1] - 43.0, 14.0],
        "brushed",
        mask=PART,
    )
    box(
        b,
        "base/lug",
        [(handle[0] - 27.0) * 0.5, handle[1], 14.0],
        [-27.0 - handle[0], 18.0, 14.0],
        "steel",
        mask=PART,
    )
    cyl(b, "base/post", handle - 31.5 * EZ, 8.5, 40.0, "coal", mask=PART)
    box(b, "grip", handle, [19.0, 18.0, 23.0], "pine", mask=PART, mu=1.25)
    # Split nut and guide bushing, with a counterbalance on the vertical rack.
    z = 15.0 + clear
    slider = body(
        b, "gauge", [-133.0, 0.0, z], mass=0.476, com=(112.0, 0.0, 75.0), dims=(112.0, 66.0, 89.0)
    )
    slide(slider, "gauge/z", EZ, [-8.0, 265.0], c=1.85, k=14.0, rest=333.0)
    box(slider, "head/cast", [133.0, -22.0, 88.0], [106.5, 26.0, 63.0], "satin", mask=PART)
    box(slider, "head/back", [133.0, 15.0, 88.0], [95.0, 10.0, 52.0], "grey", mask=PART)
    for j in (-1, 1):
        box(
            slider,
            "head/strap" + str(j),
            [133.0 + j * 36.0, 0.0, 88.0],
            [14.0, 21.0, 50.0],
            "brushed",
            mask=PART,
        )
    cyl(slider, "head/dial", [110.0, -41.0, 88.0], 24.0, 12.0, "ink", Y, mask=PART)
    cyl(slider, "head/glass", [110.0, -47.5, 88.0], 21.5, 1.0, "blue", Y, mask=PART)
    for j in (-1, 1):
        box(
            slider,
            "window/" + str(j),
            [159.0, -36.0, 88.0 + j * 12.0],
            [39.0, 2.0, 16.0],
            "ink",
            mask=PART,
        )
    box(slider, "head/jib", [79.0, -17.0, 65.0], [28.0, 24.0, 12.0], "steel", mask=PART)
    box(slider, "head/stem", [70.0, -8.0, 44.0], [10.0, 12.0, 33.0], "satin", mask=PART)
    box(slider, "head/clamp", [65.0, 0.0, 26.0], [17.0, 17.0, 12.0], "grey", mask=PART)
    box(slider, "beam", [34.0, 0.0, 23.0], [51.0, 9.0, 6.0], "steel", mask=PART)
    box(slider, "tip/guide", [8.0, 0.0, 15.0], [7.0, 9.0, 21.0], "brushed", mask=PART)
    shoe = body(slider, "toe", mass=0.009, dims=(11.0, 8.0, 5.0), com=(4.0, 0.0, 2.0))
    slide(shoe, "feel", EZ, [-0.014, 0.45], k=3700.0, c=5.2, rest=0.024)
    box(shoe, "tip/flank", [4.0, 0.0, 2.7], [13.0, 4.0, 2.4], "bright", mask=PART)
    box(
        shoe, "tip/sole", [0.0, 0.0, 0.75], [3.6, 3.6, 1.5], "steel", mask=PART, solref=".0016 1.12"
    )
    # The dial is geared. A separate raw counter and zero event are observable.
    hand = body(
        slider, "needle", [110.0, -48.6, 88.0], mass=0.00011, dims=(1.0, 1.0, 19.0), com=[0, 0, 7.0]
    )
    shaft(hand, "dial", EY, c=0.00000005)
    box(hand, "needle", [0, 0, 6.5], [0.62, 0.58, 22.0], "paper", mask=PART)
    ratio(root, "dial", "gauge/z", 2000.0 * math.pi, tau=0.0019)
    socket(w, "rack", WHEEL, h=21.0, drag=0.0085, c=0.00085)
    thread(root, "rack", "gauge/z", PITCH)


def keypad(w):
    box(w, "reset/block", ZERO - [0, 0, 41.5], [58.0, 46.0, 59.0], "coal")
    driver = body(w, "button", ZERO, mass=0.014, dims=(31, 17, 8))
    slide(driver, "key/z", EZ, [-2.3, 0.012], c=4.0, k=260.0, rest=0.15)
    box(driver, "reset/press", [0, 0, 8.5], [21.0, 18.0, 24.0], "sea", mask=PART, mu=1.3)
    for j, name in zip((-1, 1), ("up", "down")):
        key = body(
            w, "reset/" + name, ZERO + [j * 8.0, 0.0, -6.2], mass=0.004, dims=(6.0, 6.0, 4.0)
        )
        slide(key, "key/" + name, EZ, [-1.98, 0.013], k=330.0, rest=0.24, c=3.0)
        cyl(key, "key/" + name, [0, 0, 0], 3.43, 4.6, "bright", mask=PART)


class Instrument(Apparatus):
    key = "S15"
    handles = ("rack/grip", "grip", "reset/press")
    monitor_pairs = {
        "pad0": ("sole/0", "granite"),
        "pad1": ("sole/1", "granite"),
        "pad2": ("sole/2", "granite"),
        "up": ("key/up", "reset/press"),
        "down": ("key/down", "reset/press"),
        "snag": ("tip/flank", tuple("NIST/" + str(j) for j in TOPS)),
        **{"land" + str(j): ("tip/sole", "NIST/" + str(j)) for j in TOPS},
    }
    fields = dict(
        gauge="mm",
        dial_mm="mm",
        press="mm",
        high="mm",
        clear="mm",
        lift="mm",
        travel="mm",
        speed="mm/s",
        yaw="deg",
        edge15="mm",
        edge16="mm",
        zeroA="mm",
        zeroB="mm",
        slide="mm",
        deflection="mm",
    )

    def __init__(self, seed=0, *, start=None):
        self.initial_gap = (
            (2.87 if not seed else float(np.random.default_rng(seed).uniform(2.38, 3.35)))
            if start is None
            else start
        )
        self.configure(
            seed,
            dict(
                wheel=WHEEL.tolist(), grip=PADDLE.tolist(), key=ZERO.tolist(), span=DIR, pitch=PITCH
            ),
            initial_gap=self.initial_gap,
        )

    def build(self, w, root):
        coupon(w, root)
        stand(w, root, self.initial_gap)
        keypad(w)

    def ready(self, m, d):
        self._press_time = None
        self._reference = None
        self._latched = False
        self._last_clock = None

    def update_zero(self, clock, pressed, raw):
        # Re-reading a sample or requesting extra images cannot advance the timer.
        if self._last_clock is not None and clock < self._last_clock:
            self._reference = self._press_time = None
            self._latched = False
        self._last_clock = clock
        if not pressed:
            self._press_time = None
            self._latched = False
        elif self._press_time is None:
            self._press_time = clock
        elif not self._latched and clock - self._press_time >= ZERO_HOLD_MS / 1000 - 1e-10:
            self._reference = raw
            self._latched = True

    def measure(self, m, d, obs):
        self.update_zero(
            float(d.time),
            -self.mm(d, "key/up") > 0.81 and -self.mm(d, "key/down") > 0.81
            and obs["up"] > 0.05 and obs["down"] > 0.05,
            15.0 + self.initial_gap + self.deg(d, "dial") / 360.0,
        )
        tip = self.xyz(d, "tip/sole")
        # Project the four bottom corners into the actual step frame. Tilt
        # changes both the lowest point during transfer and edge clearance.
        basis = self.U(d, "tip/sole")
        half = 1000.0 * m.geom_size[self.geom["tip/sole"]]
        bottom = tip - half[2] * basis[:, 2]
        h = bottom[2] - C[2]
        lower = h - np.abs(basis[2, :2]) @ half[:2]
        span = np.abs(T[:, :2].T @ basis[:, :2]) @ half[:2]
        base = self.pos(d, "column")[2] - BASE[2]
        Q = self.R(d, "column")
        zmax = max(base + Q[2, 0] * x + Q[2, 1] * y for x in (-67.5, 67.5) for y in (-45.5, 45.5))
        edges = []
        for k in (15, 16):
            offset = np.abs(T[:, :2].T @ (bottom - SPOTS[k]))
            width = m.geom_size[self.geom["NIST/" + str(k)], :2] * 1000.0
            edges.append(np.min(width - offset - span))
        return dict(
            gauge=15.0 + self.initial_gap + self.mm(d, "gauge/z"),
            dial_mm=15.0 + self.initial_gap + self.deg(d, "dial") / 360.0,
            high=h,
            clear=lower - max(TOPS),
            lift=zmax,
            travel=self.mm(d, "base/y"),
            speed=d.qvel[self.dof["base/y"]] * 1000.0,
            yaw=self.deg(d, "rack"),
            edge15=edges[0],
            edge16=edges[1],
            press=-self.mm(d, "key/z"),
            zeroA=-self.mm(d, "key/up"),
            zeroB=-self.mm(d, "key/down"),
            slide=self.mm(d, "gauge/z"),
            deflection=self.mm(d, "feel"),
        )

    def indicate(self, m, d):
        raw = 15.0 + self.initial_gap + self.deg(d, "dial") / 360.0
        return dict(
            scale=round(raw, 2),
            zeroed=self._reference is not None,
            relative_mm=None if self._reference is None else round(raw - self._reference, 2),
            drum=round(self.deg(d, "rack"), 2),
            witness=bool(self.mm(d, "feel") > 0.065),
            up=bool(-self.mm(d, "key/up") > 0.81),
            down=bool(-self.mm(d, "key/down") > 0.81),
        )


def drive(s, g, *, zero=True, back=True, span=0.0, double=False, press=1.63, offset=0.125):
    rate = g.pitch / 1000.0
    wheel = Turn(s, {"rack": g.wheel}, h=181.0)
    s.photo("head", "setup")

    def meter(tag):
        d = s.obs["display"]
        s.note(tag, **d)
        return d["scale"]

    def press_both():
        point = np.array(g.key) + [0.0, 0.0, 0.92]
        s.move(point + EZ * 76.0, 1.72, I, 27.0)
        s.move(point, 0.64)
        s.settle(0.22)
        s.pinch(18.43, 0.25)
        s.pinch(16.1, 0.33, name="reset-grip")
        s.require_grip(17.8, 18.2)
        s.move(point - EZ * press, 0.36)
        s.wait(0.18)
        meter("zero")
        s.pinch(27.0, 0.32)
        s.wait(0.12)
        s.move(point + EZ * 9.0, 0.32)
        s.move(point + EZ * 88.0, 0.67)

    def engage(z):
        wheel.enter("rack", read=s.obs["display"]["drum"])
        c = meter("scale")
        # The nominal tread locates the search window, never the measured contact value.
        wheel.turn((z + 0.23 - c) / rate, rate=0.92)
        for j in range(6):
            if s.obs["display"]["witness"]:
                break
            wheel.turn(-0.117 / rate)
        if not s.obs["display"]["witness"]:
            raise ValueError("no seating indication")
        wheel.exit()
        s.wait(0.25)
        return meter("loaded")

    def away():
        height = meter("before-lift")
        wheel.index("rack", (18.16 - height) / rate, read=s.obs["display"]["drum"])
        if s.obs["display"]["witness"]:
            raise ValueError("edge still on part")

    def slide(y0, y1):
        p = np.array(g.grip) - EZ * 7.2 + EY * y0
        s.move(p + [0, 0, 93.0], 1.04, I, 28.0)
        s.move(p, 0.64)
        s.settle(0.24)
        s.pinch(18.45, 0.23)
        s.pinch(16.3, 0.31, name="clamp")
        s.require_grip(17.80, 18.15)
        # Limit acceleration of the loaded slide. On an oblique installation
        # the moving column otherwise drives the trailing pad into its grip.
        s.move(p + EY * (y1 - y0), 1.30)
        s.settle(0.24, name="transfer")
        s.pinch(27.0, 0.27)
        s.move(s.targets[0][0] + EZ * 95.0, 0.76)

    ref = engage(15.0)
    if zero:
        press_both()
    away()
    slide(0.0, g.span + span)
    other = engage(16.0)
    if double:
        press_both()
    if back:
        away()
        slide(g.span + span, 0.0)
        final = engage(15.0)
        s.note("difference", step=other - ref, closure=final - ref)
    wheel.park()


def score(trace, scene):
    v = evaluation(trace, scene)
    a = (v["zeroA"] > 0.81) & (v["up"] > 0.05)
    b = (v["zeroB"] > 0.81) & (v["down"] > 0.05)
    # update_zero starts a timer on the first pressed sample. At 2 kHz it
    # needs a still-pressed 201st sample to latch 100 ms later. Neither the
    # release sample nor the zero-duration guard can supply that reading.
    latch_delay = v.steps(ZERO_HOLD_MS)
    reset = blocks((a & b)[:v.N], latch_delay + 1)
    v.require(
        len(reset) == 1 and len(blocks(a, v.steps(30))) == 1 and len(blocks(b, v.steps(30))) == 1,
        "zero",
    )
    v.require(v["lift"].max() <= 0.05, "sole")
    v.require(not v["snag"].any(), "blade")
    v.require(not any(np.any(v["land" + str(k)] > 0.04) for k in (13, 14, 17)), "adjacent")
    v.require(abs(v["dial_mm"] - v["gauge"]).max() <= 0.02, "gear")
    moving = abs(v["speed"]) > 0.10
    creep = max(
        (np.ptp(v["travel"][a:b]) for a, b in blocks(v["clear"] <= 0.08)),
        default=0.0,
    )
    v.require(moving.any() and (v["clear"][moving] > 0.08).all() and creep <= 0.01, "scrape")
    on = (v["pads"] == 0) & (abs(v["speed"]) < 0.1)
    tracks = {}
    for k in (15, 16):
        valid = (
            (v["land" + str(k)] > 0.07)
            & (v["edge" + str(k)] >= 0.30)
            & (v["deflection"] > 0.045)
            & (abs(v["high"] - k) < 0.02)
        )
        # Preserve the seated midpoint convention for archived metrology.
        # A valid endpoint may close a window but carries no duration.
        tracks[k] = [
            (start, stop)
            for start, stop in blocks(on & valid)
            if min(stop, v.N) - start >= v.steps(200)
        ]
        if reset and k == 15:
            v.require(valid[reset[0][0] : reset[0][1]].all(), "not_on_datum")
    selected = []
    for k in (15, 16, 15):
        found = [(a, b) for a, b in tracks[k] if not selected or a > selected[-1][1]]
        if not found:
            break
        selected.append(found[0])
    v.require(len(selected) == 3, "sequence")
    measured = closure = 0.0
    zero = relative = None
    if len(selected) == 3 and reset:
        v.require(selected[0][0] < reset[0][0] < selected[1][0], "zero_order")
        zero = v["dial_mm"][reset[0][0] + latch_delay]
        relative = v["dial_mm"][-1] - zero
        v.require(abs(relative) <= 0.02, "zero_return")
    if len(selected) == 3:
        vals = [v["dial_mm"][(i + j) // 2] for i, j in selected]
        measured = vals[1] - vals[0]
        closure = vals[2] - vals[0]
        v.require(abs(measured - 1.0) <= 0.05, "height")
        v.require(abs(closure) <= 0.02, "closure")
    ms = terminal(v, (v["land15"] > 0.07) & (v["edge15"] >= 0.30), 200)
    return certify(
        v,
        primary=abs(measured - 1.0),
        step=measured,
        closure=closure,
        hold_ms=ms,
        foot_mm=v["lift"].max(),
        timing_revision=TIMING_REVISION,
        last_seat_at_guard=bool(selected and selected[-1][1] == v.N + 1),
        seated_ms=[(min(j, v.N) - i) * v.ms for i, j in selected],
        reset_count=len(reset),
        zero_reference_mm=zero,
        returned_relative_mm=relative,
        low_clearance_travel_mm=creep,
        span=np.ptp(v["travel"]),
    )
