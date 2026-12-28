"""S20. A free 2.2 x .62 mm ceramic tip and an independent trimmer. No gear constraint."""

import math
import numpy as np
from .platform import (
    body,
    free,
    box,
    cyl,
    ring,
    shaft,
    PART,
    I,
    EX,
    EZ,
    X,
    Y,
    rot,
    Apparatus,
    gripped,
    evaluation,
    certify,
)
from .micrometer import part, sector

DOCK = np.array([326.0, -135.0, 44.0])
AXIS = np.array([393.0, 62.0, 51.0])
ENGAGE = 1.0
NECK = 1.52
MAX_TRIM = 50.0
GAIN = 0.0074
WALLS = ("rotor/endA", "rotor/endB")
GUIDES = tuple("throat/%02d" % j for j in range(18))
WIDTH = 240
BAND = 46.0
DIV = 60.0
TC = 0.168
PITCH = 0.86
TIP = "screwdriver/edge"
RACK = tuple("rack/lip/%02d" % j for j in range(12))


def deck(w):
    box(w, "ESD", [376.0, 0.0, 3.5], [350.0, 392.0, 7.0], "pine")
    box(w, "tray", [326.0, -135.0, 12.0], [68.0, 72.0, 10.0], "coal")
    for j in (-1, 1):
        box(w, "rack/boss" + str(j), DOCK + [j * 10.0, 0.0, -6.0], [7.0, 12.0, 42.0], "ivory")
    ring(w, "rack/lip", DOCK + [0.0, 0.0, 16.5], 4.0, 15.0, 3.0, "brushed", n=12)
    x, y, z = AXIS
    box(w, "vise/base", [x, y, 14.0], [105.0, 140.0, 14.0], "coal")
    box(w, "vise/bed", [x, y, 29.0], [65.0, 76.0, 16.0], "aluminum")
    for j in (-1, 1):
        box(w, "vise/jaw" + str(j), [x + 18 * j, y, 40.0], [14.0, 44.0, 6.0], "ink")
        cyl(w, "vise/bolt" + str(j), [x + 18 * j, y, 43.5], 3.0, 1.0, "steel")
    # Probe compensator box and a cable relief. The exposed screw is not a PCB
    # trimmer from the probe manufacturer. Interface dimensions belong to this test jig.
    box(w, "compensator", [x, y, 43.3], [21.0, 43.0, 12.6], "grey")
    for sign in (-1, 1):
        cyl(
            w,
            f"rf{sign}",
            [x, y + 26.0 * sign, 43.5],
            (6.0 if sign < 0 else 4.7),
            9.0,
            "brushed",
            Y,
        )
    cyl(w, "insulation", AXIS - [0.0, 0.0, 1.29], 3.45, 0.22, "paper")
    ring(w, "throat", AXIS + [0.0, 0.0, 0.95], NECK, 3.45, 2.15, "coal", n=18)
    # True front envelope, feet, channel bosses and coax sockets guard reach on the far side.
    for j in (-1, 1):
        box(w, "stand" + str(j), [665.0, 137.0 * j, 6.0], [111.0, 24.0, 12.0], "rubber")
    box(w, "scope/case", [665.0, 0.0, 112.0], [139.0, 361.0, 200.0], "ivory")
    box(w, "scope/front", [589.0, 0.0, 112.0], [13.0, 358.0, 196.0], "abs")
    box(w, "scope/glass", [581.0, 62.0, 122.0], [3.0, 195.0, 124.0], "ink")
    for j, y0 in enumerate((-123.0, -53.0, 17.0, 87.0)):
        cyl(w, f"input/{j}", [574.0, y0, 36.0], 6.65, 17.0, "brushed", X)
    for j in range(4):
        for k in range(2):
            cyl(
                w, f"key/{k}/{j}", [574.0, -76.0 - k * 61.0, 77.0 + j * 37.0], 10.5, 17.0, "grey", X
            )


def screw(w, root, drag):
    b = body(w, "rotor", AXIS, mass=0.00077, dims=(3.0, 3.0, 3.0), com=(0, 0, -1.0))
    shaft(b, "angle", limits=[-MAX_TRIM, MAX_TRIM], drag=drag, c=1.3e-5, inertia=1.1e-8)
    cyl(b, "rotor/floor", [0, 0, -1.082], 1.467, 0.164, "steel", mask=PART, mu=0.34)
    ang = math.degrees(math.asin(PITCH / 2 / 1.467))
    pts = [
        [1.467 * math.cos(math.radians(i)), 1.467 * math.sin(math.radians(i)), z]
        for z in [-ENGAGE, 0.0]
        for i in np.linspace(ang, 180 - ang, 73)
    ]
    sector(root, "brass-half", pts)
    for j, n in enumerate(WALLS):
        part(b, n, [0.0, 0.0, 0.0], rot("z", j * 180.0), "brass-half", "brass", mu=0.36)


def wrench(w):
    b = free(w, "screwdriver", DOCK, 0.019, (14.0, 14.0, 92.0), com=[0.0, 0.0, 53.0])
    box(
        b,
        TIP,
        [0.0, 0.0, 1.64],
        [2.20, 0.62, 3.28],
        "ceramic",
        mask=PART,
        mu=0.36,
        priority=2,
        solref=".001 1.12",
        solimp=".987 .999 .000028",
        friction=".36 .000002 .0000005",
    )
    cyl(b, "screwdriver/rod", [0.0, 0.0, 10.64], 1.32, 14.72, "ceramic", mask=PART)
    cyl(b, "screwdriver/lip", [0.0, 0.0, 19.75], 9.25, 3.5, "blue", mask=PART)
    cyl(b, "screwdriver/socket", [0.0, 0.0, 29.75], 6.25, 16.5, "grey", mask=PART)
    box(b, "screwdriver/handle", [0.0, 0.0, 59.0], [17.0, 17.0, 42.0], "blue", mask=PART, mu=1.15)
    cyl(b, "screwdriver/ferrule", [0.0, 0.0, 82.0], 7.0, 4.0, "ink", mask=PART)
    cyl(b, "screwdriver/cap", [0.0, 0.0, 86.0], 7.5, 4.0, "ivory", mask=PART)


def trigger_phase(time_s, timestep_s):
    """Derive both the counter and the 1 kHz trigger edge from the solver tick."""
    # MuJoCo accumulates floating-point seconds. After many steps 0.5 ms
    # edges can be just below the transition. Recover the integer tick first.
    tick = round(time_s / timestep_s)
    cycle, phase_ns = divmod(tick * round(timestep_s * 1e9), 1_000_000)
    return cycle, phase_ns / 1_000_000


def voltage(t, amp, offset):
    # Exact response of the high-pass error branch of a periodically excited divider.
    # Time unit = one full square-wave period. Both half-cycles contain residual tail.
    phase = np.mod(t, 1.0)
    state = phase < 0.5
    e = offset * np.exp(-np.mod(phase, 0.5) / TC) / (1.0 + math.exp(-0.5 / TC))
    return amp * np.where(state, 1.0 + e, -e)


def web(amp, offset):
    t = (np.arange(WIDTH) - 8.0) / DIV
    rows = 120.0 + BAND - 2 * BAND * voltage(t, amp, offset)
    y = np.arange(WIDTH)[:, None]
    screen = 16.0 + 8.0 * (np.arange(WIDTH) % 24 == 0) + 8.0 * (y % 24 == 0)
    screen += 207.0 * np.exp(-((y - rows) ** 2) / 1.7)
    transient = np.mod(np.arange(WIDTH) - 8, 30) == 0
    screen[:, transient] += 45.0 * ((y > 120.0 - BAND) & (y < 120.0 + BAND)) * min(amp, 1.0)
    return np.clip(np.rint(screen), 0, 255).astype("uint8")


class Instrument(Apparatus):
    key = "S20"
    handles = ("screwdriver/handle",)
    ports = ("scope", "boresight")
    monitor_pairs = {
        "wall_a": (TIP, WALLS[0]),
        "wall_b": (TIP, WALLS[1]),
        "bottom": (TIP, "rotor/floor"),
        "scuff": ((TIP, "screwdriver/rod"), GUIDES),
        "rack": ("screwdriver/lip", RACK),
    }
    fields = dict(
        x="mm",
        y="mm",
        z="mm",
        ecc="mm",
        angle="deg",
        tilt="deg",
        yaw="deg",
        filling="ratio",
        residual="ratio",
        overshoot="ratio",
        plateau="ratio",
        cycle="count",
        vmax="V",
        vmin="V",
        output="V",
    )

    def __init__(self, seed=0, *, trim=None, amp=1.0, drag=0.000086):
        rng = np.random.default_rng(seed)
        self.bias = (
            (18.36 if seed == 0 else rng.choice([-1.0, 1.0]) * rng.uniform(12.0, 26.0))
            if trim is None
            else trim
        )
        self.amp = amp
        self.drag = drag
        self.configure(
            seed,
            dict(
                dock=DOCK.tolist(),
                target=AXIS.tolist(),
                width=17.0,
                slack=6.5,
                gain=GAIN,
                px_mm=95.0,
                handle=51.6,
            ),
            trim=self.bias,
            amplitude=amp,
            drag=drag,
        )

    def build(self, w, root):
        deck(w)
        screw(w, root, self.drag)
        wrench(w)

    def measure(self, m, d, obs):
        x, y, z = self.pos(d, "screwdriver") - AXIS
        U = self.R(d, "screwdriver")
        # The slot has a flat floor. A tilted blade can ground one corner
        # while its centre is still inside the allowed insertion range.
        half = m.geom_size[self.geom[TIP], :2] * 1000.0
        corner_rise = np.abs(U[2, :2]) @ half
        a = self.deg(d, "angle")
        yaw = math.degrees(math.atan2(U[1, 0], U[0, 0]))
        e = GAIN * (a - self.bias)
        b = math.exp(-0.5 / TC)
        # Scope trigger is 1 kHz. Integrate two exact half-period responses per millisecond,
        # including the unobserved peak at the edge and the late plateau.
        peak = e / (1.0 + b)
        late = peak * b
        cycle, phase = trigger_phase(d.time, m.opt.timestep)
        instant = self.amp * float(
            (1.0 if phase < 0.5 else 0.0)
            + (1.0 if phase < 0.5 else -1.0) * peak * math.exp(-(phase % 0.5) / TC)
        )
        return dict(
            x=x,
            y=y,
            z=z,
            ecc=math.hypot(x, y),
            angle=a,
            tilt=math.degrees(math.acos(np.clip(U[2, 2], -1.0, 1.0))),
            yaw=yaw,
            filling=(-z - corner_rise) / ENGAGE,
            residual=e,
            overshoot=max(peak, 0.0),
            plateau=abs(peak - late),
            cycle=cycle,
            vmax=self.amp * (1.0 + late),
            vmin=-self.amp * late,
            output=instant,
        )

    def expose(self, m, d, cam):
        if cam == "scope":
            return web(self.amp, GAIN * (self.deg(d, "angle") - self.bias)), dict(
                name=cam, period_us=1000
            )
        # Telecentric inspection of the tool centre relative to the mouth of the socket.
        x, y, z = self.pos(d, "screwdriver") - AXIS
        px, py = np.meshgrid(np.arange(240.0) - 119.5, np.arange(240.0) - 119.5)
        sig = (px - 95.0 * x) ** 2 + (py - 95.0 * y) ** 2
        img = 20.0 + 202.0 * np.exp(-sig / (2 * 2.3**2))
        img += 35.0 * (np.abs(np.hypot(px, py) - 98.0) < 0.8)
        return np.uint8(np.rint(img)), dict(name=cam, scale=95.0)


def monitor(s, g):
    a, _ = s.photo("scope", "low-frequency")

    def volt(span):
        u = a[:, [j + span for j in (8, 68, 128)]].astype(float)
        w = np.maximum(0.0, u - 47.0)
        if w.sum() < 22.0:
            raise RuntimeError("channel lost")
        return (120.0 + BAND - (np.arange(240.0) @ w).sum() / w.sum()) / (2 * BAND)

    p = volt(1)
    late = volt(29)
    q = volt(59)
    normalized = (p - late) / max(0.6, late - q)
    deg = (
        normalized
        * (1 + math.exp(-0.5 / TC))
        / (math.exp(-1 / DIV / TC) - math.exp(-29.0 / DIV / TC))
        / g.gain
    )
    s.note("read-screen", early=p, late=late, baseline=q, error_deg=deg)
    return deg


def drive(s, g, *, depth=0.80, lateral=0.0, turn=True, fail_flat=False, offset=0.0, gap=15.58):
    s.photo("head", "probe")
    p = np.array(g.dock) + EZ * g.handle
    axis = np.array(g.target) + EZ * g.handle
    if fail_flat:
        s.photo("scope", "idle")
        s.wait(0.4, "no-excitation")
        return
    est = monitor(s, g)
    s.move(p + EZ * 55.0, 1.14, I, 29.0)
    s.move(p, 0.66)
    s.settle(0.24)
    s.pinch(17.42, 0.27)
    s.pinch(gap, 0.35)
    s.require_grip(16.78, 17.16)
    s.move(p + EZ * 38.0, 0.75)
    s.move(axis + EZ * 38.0, 1.48)
    s.settle(0.22)
    s.move(axis + EZ * 2.6, 0.76)
    s.settle(0.26)
    pose = axis + EZ * 2.6
    for j in range(3):
        img, _ = s.photo("boresight", "align")
        w = np.maximum(0.0, img.astype(float) - 65.0)
        if w.sum() < 1:
            raise RuntimeError("bit outside alignment aperture")
        c = np.arange(240.0) - 119.5
        a = np.array([(w @ c).sum(), (c @ w).sum(), 0.0]) / w.sum() / g.px_mm
        s.note("eccentricity", observed=a.tolist())
        if np.linalg.norm(a) < 0.018:
            break
        pose -= a
        s.move(pose, 0.27)
        s.settle(0.20)
    pose += EX * lateral
    s.move(pose - EZ * 2.35, 0.36)
    end = pose - EZ * (2.6 + depth)
    s.move(end, 0.42)
    s.settle(0.22, name="seated")
    theta = 0.0
    if turn:
        for j in range(3):
            d = np.sign(-est) * g.slack - 0.72 * est if not j else -est + offset
            start = theta
            theta += np.clip(d, -35.0, 35.0)
            s.path(
                0.53 + 0.025 * abs(theta - start),
                lambda t: (end, rot("z", start + (theta - start) * t)),
            )
            s.settle(0.23, name="driven")
            est = monitor(s, g)
            if j and (offset or abs(est) < 0.64):
                break
        # Remove torque within the open flanks before leaving the slot.
        s.move(end, 0.43, rot("z", theta - 4.5 * np.sign(theta)))
        s.settle(0.27, name="unloaded")
    s.move(end + EZ * 1.6, 0.74)
    s.move(end + EZ * 4.5, 0.38)
    s.move(end + EZ * 40.0, 0.76)
    s.wait(0.37, "released")
    monitor(s, g)
    s.photo("head", "withdrawn")


def score(trace, scene):
    v = evaluation(trace, scene)
    increments = np.diff(v["angle"], prepend=v["angle"][0])
    applied = abs(increments) > 0.000015
    hold = gripped(v, "screwdriver/handle")
    contact = v["wall_a"] + v["wall_b"] > 0.00035
    active = applied & contact & hold
    v.require(v["rack"][0] > 0.04 and hold.any(), "no_pickup")
    v.require(max(v["plateau"][0], v["overshoot"][0]) > 0.02, "initial")
    v.require(v["scuff"].max() <= 0.005, "shell")
    # Motion outside the held, loaded slot contributes no angular travel.
    # Summing signed travel prevents tiny oscillations counting as a full turn.
    driven = np.cumsum(np.where(active, increments, 0.0))
    travel = np.ptp(driven)
    v.require(travel >= 2.0 and active.any(), "no_drive")
    if active.any():
        v.require(v["ecc"][active].max() <= 0.15, "axis")
        v.require(v["filling"][active].min() >= 0.60, "shallow")
        # Opposite corners are symmetric about the measured blade centre.
        deepest = -2.0 * v["z"][active] / ENGAGE - v["filling"][active]
        v.require(deepest.max() <= 1.03, "grounding")
    v.require((v["vmax"] - v["vmin"]).min() > 0.65, "level")
    out = (v["z"] > 3.0) & (v["wall_a"] + v["wall_b"] < 1.0e-5)
    v.require(v.terminal(out, 250)[0], "withdrawal")
    valid = (v["plateau"] <= 0.02) & (v["overshoot"] <= 0.02) & out
    ok, ms = v.terminal(valid, 250)
    full_periods = max(0.0, v["cycle"][-1] - v["cycle"][-min(v.N, int(ms / v.ms) + 1)] - 1)
    drift = np.ptp(v["angle"][-v.steps(250) - 1 :])
    v.require(ok and full_periods >= 5, "waveform")
    v.require(drift <= 0.5, "backlash")
    return certify(
        v,
        primary=100 * max(v["plateau"][-1], v["overshoot"][-1]),
        hold_ms=ms,
        drive_ms=active[:v.N].sum() * v.ms,
        driven_degrees=travel,
        cycles=full_periods,
        overshoot=100 * v["overshoot"][-1],
        plateau=100 * v["plateau"][-1],
        drift_deg=drift,
        final_deg=v["angle"][-1],
        filling=v["filling"][active].min(initial=1.0),
        offset_mm=v["ecc"][active].max(initial=0.0),
    )
