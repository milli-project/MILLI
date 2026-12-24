"""S17. Spring hook on a 1 mm wire loop. An independent stand applies a 0.10 N pull."""

from .platform import (
    body,
    box,
    cyl,
    ball,
    ring,
    slide,
    PART,
    EY,
    EZ,
    X,
    Y,
    I,
    Apparatus,
    certify,
    evaluation,
    blocks,
    gripped,
    terminal,
)
from ..core import group, add
import numpy as np
import math

PIN = np.array([324.0, 0.0, 76.0])
ORIGIN = PIN + [0.0, 4.9, -1.47]
LEFT = ORIGIN + [0.0, 111.0, 17.0]
RIGHT = ORIGIN + [0.0, -112.0, -3.0]
END = -0.235
CATCH = -0.322
WIRE = 0.5
DEFLECT = 2.35
RAILS = ["tip", "lip", "floor", "nose"]
NEIGHBOR = ("neighbor",) + tuple(
    f"neighbor/{sign}/{piece}" for sign in (-1, 1) for piece in ("pin", "radius", "fillet")
)


def board(w, delta):
    b = body(w, "isolation", PIN + [0, delta, 0.0])
    box(b, "plate", [0, 0, -69.0], [154.0, 328.0, 14.0], "coal")
    box(b, "standoff", [0.0, 0.0, -40.0], [66.0, 55.0, 44.0], "brushed")
    box(b, "bent-flange", [0.0, 0.0, -16.0], [59.0, 45.0, 4.0], "satin")
    for a in (-1, 1):
        for c in (-1, 1):
            cyl(b, f"insulator/{a}/{c}", [20.0 * a, 13.0 * c, -11.0], 3.25, 6.0, "brass")
    box(b, "testboard", [0, 0, -7.2], [54.0, 38.0, 1.6], "board")
    for key, y in (("loop", 0.0), ("neighbor", -8.0)):
        for a in (-1, 1):
            label = f"{key}/{a}"
            cyl(b, label + "/pin", [a * 2.54, y, -3.3], WIRE, 6.2, "satin")
            cyl(b, label + "/fillet", [2.54 * a, y, -6.23], 1.375, 0.34, "bright")
            ball(b, label + "/radius", [2.54 * a, y, -0.14], WIRE, "steel")
        cyl(b, key, [0.0, y, 0.0], WIRE, 5.08, "steel", X, mu=0.35)
    # Fixed bench bearings are well outside the wire-loop clearance envelope.
    box(b, "mast", [0.0, 136.0, -39.0], [49.0, 22.0, 46.0], "grey")
    box(b, "guide-mount", [0.0, 136.0, -17.0], [57.0, 29.0, 4.0], "blue")
    for s in (-1, 1):
        cyl(b, "guide/" + str(s), [s * 20.0, 136.0, -1.0], 3.0, 28.0, "steel")


def probe(w, root, k, limit):
    b = body(w, "barrel", ORIGIN, mass=0.054, dims=(23.0, 146.0, 31.0), com=[0, 85.0, 0])
    # Axial stage runs freely under the test load, the orthogonal slide has a spring counterbalance.
    slide(b, "axial", EY, [-12.0, 6.0], c=0.12, drag=0.003)
    slide(b, "vertical", EZ, [-0.85, 4.0], c=3.0, drag=0.024, k=8.0, rest=100.8)
    box(b, "tail", [0.0, 131.0, 1.0], [28.0, 14.0, 18.0], "ink", mask=PART)
    box(b, "barrel/grip", [0.0, 111.0, 25.0], [17.0, 18.0, 28.0], "coal", mask=PART, mu=1.21)
    box(b, "bridge", [0.0, 113.0, 0.5], [9.0, 22.0, 8.0], "ink", mask=PART)
    box(b, "riser", [0.0, 111.0, 7.75], [8.0, 9.0, 6.5], "steel", mask=PART)
    cyl(b, "barrel/tube", [0.0, 83.0, 0.0], 6.5, 38.0, "anodic", Y, mask=PART)
    cyl(b, "barrel/blue", [0.0, 62.0, 0.0], 7.25, 4.0, "blue", Y, mask=PART)
    cyl(b, "barrel/safety", [0.0, 55.0, 0.0], 9.0, 10.0, "rubber", Y, mask=PART)
    cyl(b, "barrel/neck", [0.0, 44.0, 0.0], 4.25, 12.0, "coal", Y, mask=PART)
    cyl(b, "barrel/stem", [0.0, 23.0, -0.705], 0.33, 30.0, "satin", Y, mask=PART)
    # Section in the yz plane. The return lip overhangs the wire, but clears the upper hemisphere.
    box(b, "shank", [0.0, 5.0, -0.705], [1.08, 6.0, 0.42], "steel", mask=PART)
    box(b, "floor", [0.0, 0.54, -0.715], [1.10, 2.96, 0.43], "bright", mask=PART, mu=0.41)
    box(b, "tip", [0.0, -0.715, -0.06], [1.1, 0.430, 0.88], "steel", mask=PART, mu=0.32)
    box(b, "lip", [0.0, -0.626, 0.495], [1.1, 0.608, 0.23], "steel", mask=PART, mu=0.32)
    sleeve = body(b, "sleeve", mass=0.027, dims=(27.0, 168.0, 17.0), com=[18.0, -31.0, 4.0])
    slide(sleeve, "retract", EY, [0.0, limit], k=k, rest=-0.55, c=0.74)
    # The insulating closure has its own sliding axis, travel stop and independent contact trace.
    box(sleeve, "nose", [0.0, END + 1.12, 0.105], [1.66, 2.24, 0.75], "coal", mask=PART, mu=0.37)
    ring(sleeve, "nozzle", [0.0, 5.0, 0.0], 1.21, 1.53, 6.0, "coal", Y, n=12, mask=PART)
    ring(sleeve, "barrel/cone", [0.0, 14.0, 0.0], 1.22, 3.6, 12.0, "anodic", Y, n=12, mask=PART)
    ring(sleeve, "collar", [0.0, 24.0, 0.0], 1.24, 8.5, 8.0, "blue", Y, n=16, mask=PART)
    # Offset fork extension gives two stock PiPER wrist cameras clearance over the 5.08 mm loop.
    box(sleeve, "yoke/rib", [19.0, 24.0, 0.0], [22.0, 6.0, 7.0], "ink", mask=PART)
    box(sleeve, "yoke/link", [32.0, -44.0, 0.0], [5.0, 142.0, 8.0], "brushed", mask=PART)
    box(sleeve, "yoke/ear", [19.0, -112.0, 0.0], [22.0, 6.0, 7.0], "ink", mask=PART)
    box(sleeve, "sleeve/grip", [0.0, -112.0, 5.0], [17.0, 18.0, 28.0], "blue", mask=PART, mu=1.21)
    add(
        group(root, "actuator"),
        "motor",
        name="wire-proof",
        joint="axial",
        ctrllimited="true",
        ctrlrange="0 .1",
        gear="1",
    )


class Instrument(Apparatus):
    key = "S17"
    handles = ("barrel/grip", "sleeve/grip")
    ports = ("inspection",)
    proof_load = 0.10
    fields = dict(
        y="mm",
        z="mm",
        retraction="mm",
        opening="mm",
        escape="mm",
        retention="mm",
        lift="mm",
        pull="N",
        depth_y="mm",
        floor_gap="mm",
        speed="mm/s",
        clear="mm",
    )
    monitor_pairs = {
        **{name + "_N": (name, "loop") for name in RAILS},
        "other_N": (RAILS + ["shank"] + ["nozzle/%02d" % j for j in range(12)], NEIGHBOR),
    }

    def __init__(self, seed=0, *, k=None, delta=None, limit=3.12):
        rng = np.random.default_rng(seed)
        self.shift = (
            (0.0 if not seed else float(rng.uniform(-0.34, 0.34))) if delta is None else delta
        )
        self.k = (245.0 if not seed else float(rng.uniform(215.0, 279.0))) if k is None else k
        self.limit = limit
        self.configure(
            seed,
            dict(barrel=LEFT.tolist(), sleeve=RIGHT.tolist(), scale=18.0, wire_diameter=1.0),
            offset=self.shift,
            limit=limit,
            stiffness=self.k,
        )

    def build(self, w, root):
        board(w, self.shift)
        probe(w, root, self.k, self.limit)

    def ready(self, m, d):
        self.aux = np.array([m.actuator("wire-proof").id])

    def measure(self, m, d, obs):
        y = 4.9 + self.mm(d, "axial") - self.shift
        z = -1.47 + self.mm(d, "vertical")
        r = self.mm(d, "retract")
        aperture = r + END - CATCH
        return dict(
            y=y,
            z=z,
            retraction=r,
            opening=aperture - 1.0,
            escape=aperture,
            retention=1.0 - aperture,
            lift=self.mm(d, "vertical"),
            pull=d.actuator_force[self.aux[0]],
            depth_y=y + END + r,
            floor_gap=-z,
            speed=d.qvel[self.dof["axial"]] * 1000.0,
            clear=-0.50 - (z + 0.61),
        )

    def expose(self, m, d, cam):
        r = self.measure(m, d, {})
        y, x = np.mgrid[0:240, 0:240]
        x = (x - 119.5) / 18.0
        y = (119.5 - y) / 18.0
        a = np.full(x.shape, 28.0)
        u = x - r["y"]
        v = y - r["z"]
        for left, right, lower, upper in [
            (-0.94, 2.0, -0.93, -0.50),
            (-0.93, -0.5, -0.5, 0.38),
            (-0.93, -0.322, 0.38, 0.61),
            (END + r["retraction"], END + 2.24 + r["retraction"], -0.27, 0.48),
        ]:
            a[(u >= left) & (u <= right) & (v >= lower) & (v <= upper)] = 136.0
        a[(x * x + y * y) < 0.25] = 228.0
        return np.uint8(a), dict(name=cam, px_mm=18.0)


def image(s):
    a, c = s.photo("inspection", "cross-section")
    y, x = np.nonzero(a == 136)
    v, h = np.nonzero(a > 190)
    if not (len(x) and len(v)):
        raise ValueError("hook or loop outside the optical comparator")
    dz = (v.mean() - y.max() - 0.5) / c["px_mm"] + 0.93
    dy = (x.min() - h.mean() - 0.5) / c["px_mm"] + 0.94
    s.note("throat", y=dy, z=dz)
    return dy, dz


def drive(s, g, *, retract=DEFLECT, go=True, pull=True, bias=0.0, up=0.017, grip=16.4):
    barrel, sleeve = np.array(g.barrel), np.array(g.sleeve)
    s.photo("head", "board")
    for i, p in enumerate((barrel, sleeve)):
        s.move(p + EZ * 41.0, 0.96, I, 28.0, i=i)
        s.move(p, 0.61, i=i)
        s.settle(0.24, i)
        s.pinch(18.43, 0.22, i)
        s.pinch(grip, 0.37, i, "clamped")
        s.require_grip(17.83, 18.22, i)
    s.move(sleeve + retract * EY, 0.64, i=1)
    s.wait(0.21, name="uncapped")
    y, z = image(s)

    def together(p, q, t, tag):
        from ..core import ease

        u, v = s.targets[0][0], s.targets[1][0]
        n = round(t * s.hz)
        for i in range(1, n + 1):
            a = ease(i / n)
            s.cart(0, u + (p - u) * a, I)
            s.cart(1, v + (q - v) * a, I)
            s.tick()
        s.wait(0.14, name=tag)

    d = (-y + bias) * EY if go else -0.25 * EY
    together(barrel + d, sleeve + d + retract * EY, 0.89, "pass")
    y, z = image(s)
    if go:
        d = d + EZ * (up - z)
        together(barrel + d, sleeve + d + retract * EY, 0.71, "seat")
        image(s)
    s.pinch(28.0, 0.46, 1, "spring")
    s.wait(0.24)
    s.move(s.targets[1][0] + EZ * 44.0, 0.58, i=1)
    s.pinch(28.0, 0.39, 0, "hands-off")
    s.move(s.targets[0][0] + EZ * 44.0, 0.59, i=0)

    def park(i, target, duration):
        # After release keep the tips above the work while retreating. A
        # rotated fixture can put the original park point past the elbow stop.
        from engine.milli_robots.motion import ReachError
        from ..core import ease

        start = s.targets[i][0]
        n = round(duration * s.hz)
        sign = 1 - 2 * i
        for end in (target, [355., sign * 175., 134.], [351., sign * 171., 112.]):
            q = s.q[i].copy()
            try:
                for t in np.arange(1, n + 1) / n:
                    p = start + (end - start) * ease(t)
                    q = s.chains[i].solve(0.001 * p, I, q)
            except ReachError:
                continue
            s.move(end, duration, I, 48.0, i=i)
            return
        raise ReachError("no clear park point for hook proof test")

    park(1, [365.0, -191.0, 142.0], 1.04)
    park(0, [364.0, 192.0, 142.0], 1.02)
    s.wait(0.32, name="stabilized")
    s.photo("inspection", "before")
    if pull:
        s.challenge()
    s.wait(0.42, name="clear")
    s.photo("inspection", "after")


def score(trace, scene):
    v = evaluation(trace, scene)
    hands = gripped(v, "barrel/grip", 0) & gripped(v, "sleeve/grip", 1)
    window = v["opening"] >= 0.15
    open0 = blocks((v["y"] > 2.0) & hands & window, v.steps(60))
    under = blocks((abs(v["y"]) < 0.35) & (v["clear"] > 0.08) & window & hands, v.steps(50))
    entered = blocks((abs(v["y"]) < 0.29) & (abs(v["z"]) < 0.14) & window & hands, v.steps(40))
    v.require(
        bool(open0 and under and entered) and open0[0][0] < under[0][0] < entered[0][0], "traversal"
    )
    v.require(not (v["other_N"] > 0.001).any(), "neighbor")
    captured = (
        (v["retention"] >= 0.10)
        & (v["nose_N"] > 0.02)
        & (v["tip_N"] + v["lip_N"] > 0.02)
        & (abs(v["y"]) < 0.30)
        & (abs(v["z"]) < 0.30)
    )
    # The terminal sample carries no time. A minimum dwell and a complete
    # 24-command challenge with its release ramp are separate requirements.
    load = v["pull"][:v.N]
    proof = blocks(load >= 0.09999, v.steps(100))
    v.require(len(proof) == 1, "proof")
    expected = np.repeat(
        [0.25, 0.5, 0.75] + [1.0] * 16 + [0.75, 0.5, 0.25, 0.0, 0.0], v.steps(20)
    ) * scene.proof_load
    first = np.flatnonzero(abs(load) > 1e-7)
    onset = int(first[0]) if len(first) else v.N
    release = onset + len(expected)
    cycle_ok = (
        onset % v.steps(20) == 0
        and release <= v.N
        and np.allclose(load[onset:release], expected, rtol=0.0, atol=1e-7)
        and not (abs(v["pull"][release:]) > 1e-7).any()
    )
    v.require(cycle_ok, "proof_cycle")
    slip = 0.0
    for a, b in proof:
        start = max(0, onset - v.steps(250))
        stop = min(v.N, max(b, release))
        v.require(onset - start >= v.steps(250) and (v["pads"][start:stop] == 0).all(), "assistance")
        v.require(captured[start:stop].all(), "escaped")
        slip = max(slip, math.hypot(np.ptp(v["y"][start:stop]), np.ptp(v["z"][start:stop])))
    v.require(slip <= 0.30, "movement")
    ms = terminal(v, captured & (abs(v["pull"]) <= 1e-7), 250)
    return certify(
        v,
        primary=slip,
        hold_ms=ms,
        force=v["pull"].max(),
        proof_ms=max(((b - a) * v.ms for a, b in proof), default=0.0),
        cycle_complete=bool(cycle_ok),
        retention=v["retention"][-1],
        maximum_extra=v["opening"].max(),
        tip_N=v["tip_N"][-1],
        lip_N=v["lip_N"][-1],
        nose_N=v["nose_N"][-1],
        center_mm=[v["y"][-1], v["z"][-1]],
    )
