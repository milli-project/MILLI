"""S13. Mitutoyo type flat-anvil gauge with a lifted spindle and sprung PCB sled."""

import numpy as np
import math
from .platform import (
    body,
    box,
    cyl,
    slide,
    shaft,
    ratio,
    PART,
    FIXED,
    X,
    I,
    EX,
    EY,
    EZ,
    rot,
    Apparatus,
    terminal,
    evaluation,
    certify,
    gripped,
    blocks,
)
from .micrometer import sector, part

# Mechanical drilling in mm from PCBRuler.kicad_pcb c6d54311.
# (C) J. Boehmer / JBtronics, distributed by tuxey. Board title block states CC BY 3.0.
DRILL = np.array(
    [
        [119.65, 122.3, 0.5],
        [119.65, 123.3, 0.5],
        [119.7, 112.3, 0.8],
        [119.7, 114.3, 0.8],
        [119.7, 117.53, 0.65],
        [119.7, 118.8, 0.65],
        [119.7, 106.63499999999999, 1],
        [119.7, 109.175, 1],
        [89.49812, 110.31874, 0.3],
        [89.49812, 111.82496, 0.35],
        [89.49812, 120.81402, 0.76],
        [89.49812, 122.31262, 0.8],
        [89.49812, 123.82392, 1],
        [89.49812, 113.31848, 0.4],
        [89.49812, 117.81682, 0.6],
        [89.49812, 114.82216, 0.45],
        [89.49812, 119.31796, 0.7],
        [89.49812, 116.31822, 0.5],
    ]
)
NOMINAL = np.array([104.0, 112.0])
ORIGIN = np.array([328.0, 0.0, 0.0])
Z = 43.0
UP = 137.0
STROKE = 46.0
SUPPORT = 0.070
P = ORIGIN + [0.0, -STROKE, Z + SUPPORT]
PAD = ORIGIN + [0.0, -STROKE - 102.0, Z + 18.0]
LEVER = ORIGIN + [0.0, 97.0, UP - 11.0]


def coupon(w, root, h):
    drive = body(w, "shuttle", P, mass=0.084, dims=(54.0, 95.0, 18.0), com=(0.0, -58.0, 4.0))
    slide(drive, "insert", EY, [-7.0, 66.0], c=0.60, drag=0.23)
    box(drive, "clip/tab", [0, -102, 19.0], [18.0, 16.0, 26.0], "pine", mask=PART, mu=1.15)
    box(drive, "clip/guide", [0, -85, 4.6], [28.0, 52.0, 2.8], "coal", mask=PART)
    box(drive, "clip/foot", [0, -85, -3.6], [28.0, 52.0, 3.0], "brushed", mask=PART)
    for j in (-1, 1):
        box(drive, "clip/end" + str(j), [j * 21.0, -70, 0.08], [5.0, 20.0, 12.0], "coal", mask=PART)
    b = body(drive, "coupon", mass=0.014, dims=(32.0, 100.0, 2.0), com=[2.0, -31.0, 0.8])
    # A vertical spring in the insulated clip lets the board seat flat on the bottom face.
    slide(b, "float", EZ, [-0.17, 0.17], k=3000.0, rest=0.046, c=6.0)
    box(b, "clip/jaw-top", [1.0, -70.0, h + 0.52], [25.0, 14.0, 1.04], "rubber", mask=PART)
    box(b, "clip/jaw-bottom", [1.0, -70.0, -0.55], [25.0, 14.0, 1.1], "rubber", mask=PART)
    names = []

    def tile(u0, u1, v0=98.0, v1=130.0):
        if u1 < u0 + 0.0001 or v1 < v0 + 0.0001:
            return
        key = "pcb/land" + str(len(names))
        box(
            b,
            key,
            [(v0 + v1) * 0.5 - 112.0, 104.0 - (u0 + u1) * 0.5, h * 0.5],
            [v1 - v0, u1 - u0, h],
            "board",
            mask=PART,
        )
        names.append(key)

    tile(85.0, 88.8)
    tile(90.2, 119.0)
    tile(120.4, 185.0)
    for row, (u0, u1) in enumerate(((88.8, 90.2), (119.0, 120.4))):
        top = 98.0
        for u, v, d in sorted(DRILL[(DRILL[:, 0] > u0) & (DRILL[:, 0] < u1)], key=lambda r: r[1]):
            a = min(0.615, (v - top) * 0.90)
            left = min(0.61, u - u0, u1 - u)
            a = min(a, left)
            if a <= d * 0.5:
                raise ValueError((u, v, d, a))
            tile(u0, u1, top, v - a)
            tile(u0, u - a, v - a, v + a)
            tile(u + a, u1, v - a, v + a)
            # Tile the square through the corners. Each convex wedge has a single
            # bore chord so the hull cannot cap the opening. Max radial loss 2.41 µm.
            n = "drill/" + str(len(names))
            rays = np.linspace(0.0, np.pi / 2, 9)
            unit = np.column_stack((np.cos(rays), np.sin(rays)))
            outer = a * unit / unit.max(axis=1, keepdims=True)
            inner = 0.5 * d * unit
            for side in range(8):
                g = n + "/" + str(side)
                corners = (outer[side], outer[side + 1], inner[side + 1], inner[side])
                sector(root, g, [(x, y, z) for z in (0.0, h) for x, y in corners])
                for j in range(4):
                    key = g + "/" + str(j)
                    part(b, key, [v - 112.0, 104.0 - u, 0.0], rot("z", 90 * j), g, "board", mu=0.45)
                    names.append(key)
            top = v + a
        tile(u0, u1, top, 130.0)
    return names


def fixture(w, root):
    b = body(w, "gauge", ORIGIN)
    box(b, "plate", [0.0, -36.0, 6.0], [138.0, 290.0, 12.0], "abs")
    for k in (-1, 1):
        box(b, "runner/" + str(k), [k * 26.8, -108.0, 24.5], [6.0, 159.0, 25.0], "coal")
        box(b, "slideway/" + str(k), [k * 26.8, -108.0, 38.0], [6.0, 159.0, 2.0], "steel")
    box(b, "vise", [0.0, 48.0, 18.0], [38.0, 60.0, 12.0], "ink")
    box(b, "handle", [0.0, 58.0, 29.0], [20.0, 54.0, 10.0], "coal")
    box(b, "arc", [0.0, 37.0, 51.0], [14.0, 14.0, 36.0], "coal")
    box(b, "grip", [0.0, 80.0, 52.0], [15.0, 10.0, 38.0], "coal")
    box(b, "bridge", [0.0, 60.0, 70.0], [14.0, 50.0, 8.0], "coal")
    box(b, "lower", [0.0, 14.5, 29.0], [12.0, 33.0, 10.0], "coal")
    cyl(b, "seat", [0.0, 0.0, 36.5], 5.0, 5.0, "steel")
    sector(
        root,
        "anvil-disc",
        [rot("z", t * 3.75) @ [5.0, 0.0, z] for z in (-2.0, 2.0) for t in range(96)],
    )
    part(
        b,
        "lower/face",
        [0.0, 0.0, 41.0],
        I,
        "anvil-disc",
        "ceramic",
        mask=FIXED,
        solref=".0024 1.15",
    )
    for k in (-1, 1):
        box(b, "throat/" + str(k), [k * 6.0, 17.0, 70.0], [5.0, 40.0, 12.0], "coal")
    cyl(b, "case", [-17.0, 0, 104.0], 28.8, 24.0, "ink", X)
    cyl(b, "bezel", [-30.8, 0, 104.0], 29.8, 3.6, "anodic", X)
    cyl(b, "dial", [-33.0, 0, 104.0], 26.5, 0.8, "paper", X)
    cyl(b, "pivot", [0.0, 37.0, UP], 3.2, 26.0, "steel", X)
    for k in (-1, 1):
        box(b, "pivot/ear" + str(k), [k * 11.0, 37.0, 105.0], [4.0, 10.0, 67.0], "coal")
    rod = body(w, "stem", ORIGIN, mass=0.029, dims=(7.0, 8.0, 100.0), com=(0.0, 0.0, 89.0))
    slide(rod, "reading", EZ, [-0.12, 10.0], c=2.4, k=69.0, rest=-7.8)
    cyl(
        rod,
        "upper/face",
        [0, 0, Z + 2.0],
        5.0,
        4.0,
        "ceramic",
        mask=PART,
        solref=".0024 1.15",
        priority=1,
    )
    cyl(rod, "shaft", [0, 0, (47.0 + UP + 3.24) / 2], 2.22, UP + 3.24 - 47.0, "steel", mask=PART)
    cyl(rod, "shoulder", [0, 0, UP + 4.24], 8.5, 2.0, "brushed", mask=PART)
    cyl(rod, "stop-nut", [0, 0, UP + 6.24], 4.0, 2.0, "gold", mask=PART)
    lever = body(
        w,
        "yoke",
        ORIGIN + [0.0, 37.0, UP],
        mass=0.016,
        dims=(19.0, 101.0, 7.0),
        com=(0.0, 12.0, -3.0),
    )
    shaft(lever, "lift", EX, [-13.0, 0.06], k=0.065, rest=4.5, c=0.00032)
    # Split fork avoids the centre shaft and pushes only the collar.
    for k in (-1, 1):
        cyl(lever, "fork/" + str(k), [k * 5.6, -37.0, 0], 3.0, 3.2, "steel", X, mask=PART)
        box(lever, "tine/" + str(k), [k * 5.6, -19.0, 0], [2.8, 30.0, 4.0], "steel", mask=PART)
    box(lever, "pull", [0.0, 25.0, -4.8], [13.0, 44.0, 4.0], "brushed", rot("x", -11.0), mask=PART)
    box(lever, "lever/key", [0.0, 60.0, -11.0], [14.0, 6.0, 5.0], "pine", mask=PART)
    hand = body(
        w,
        "needle",
        ORIGIN + [-34.2, 0.0, 104.0],
        mass=0.00024,
        dims=(1.0, 2.0, 24.0),
        com=[0, 0, 7.5],
    )
    shaft(hand, "dial", EX, c=0.00000012)
    box(hand, "pointer", [0, 0, 8.0], [0.6, 0.61, 31.0], "ink", mask=PART)
    cyl(hand, "needle/axis", [-0.7, 0.0, 0.0], 1.55, 0.8, "brass", X, mask=PART)
    ratio(root, "dial", "reading", 2000.0 * math.pi, tau=0.002)


class Instrument(Apparatus):
    key = "S13"
    handles = ("lever/key", "clip/tab")
    fields = dict(
        mm="mm",
        travel="mm",
        lever_deg="deg",
        dial_mm="mm",
        speed="mm/s",
        clearance="mm",
        margin="mm",
        edge="mm",
        drill="mm",
        bottom="mm",
        gap="mm",
        target="mm",
        zero="bit",
    )

    def __init__(self, seed=0, *, h=None):
        rng = np.random.default_rng(seed)
        self.h = (1.6 if not seed else float(rng.uniform(1.48, 1.72))) if h is None else float(h)
        self.configure(
            seed,
            dict(actuator=LEVER.tolist(), clip=PAD.tolist(), stroke=STROKE),
            coupon_gauge_mm=self.h,
        )

    def build(self, w, root):
        fixture(w, root)
        plate = coupon(w, root, self.h)
        self.monitor_pairs = {
            "upper_N": ("upper/face", plate),
            "lower_N": ("lower/face", plate),
            "bare": ("upper/face", "lower/face"),
            "fork_N": (("fork/1", "fork/-1"), "shoulder"),
        }

    def measure(self, m, d, obs):
        travel = self.mm(d, "insert")
        u = travel - STROKE + 104.0
        v = 112.0
        edge = min(185.0 - u, u - 85.0, 130.0 - v, v - 98.0) - 5.0
        drill = float(np.min(np.hypot(DRILL[:, 0] - u, DRILL[:, 1] - v) - 0.5 * DRILL[:, 2])) - 5.0
        dz = SUPPORT + self.mm(d, "float")
        read = self.mm(d, "reading")
        return dict(
            mm=read,
            travel=travel,
            lever_deg=-self.deg(d, "lift"),
            dial_mm=self.deg(d, "dial") / 360.0,
            speed=1000.0 * d.qvel[self.dof["insert"]],
            clearance=read - (dz + self.h),
            margin=min(edge, drill),
            edge=edge,
            drill=drill,
            bottom=dz,
            gap=abs(read - self.h),
            target=abs(u - 104.0),
            zero=int((obs.get("bare", 0.0) > 0.01) and abs(read) <= 0.01),
        )

    def indicate(self, m, d):
        return dict(dial=round(self.deg(d, "dial") / 360.0, 2))


def drive(s, g, *, drop=5.9, at=0.0, remain=0.0, second=True, lift=0.48, gap=14.65, offset=-2.4):
    s.photo("head", "start")
    trigger = np.array(g.actuator) + [0.0, offset, 8.57]
    p = np.array(g.clip)

    def read(tag):
        s.note(tag, value=s.obs["display"]["dial"])
        return s.obs["display"]["dial"]

    def push(h, duration, tag):
        s.move(trigger - [0, 0, h], duration, I, 1.6, i=0)
        s.wait(0.19, tag)
        return read("gauge")

    s.move(trigger + [0, 0, 8.0], 1.12, I, 1.6, i=0)
    s.settle(0.22, 0)
    s.move(p + [0, 0, 40.0], 1.0, I, 25.0, i=1)
    s.move(p, 0.56, i=1)
    s.settle(0.22, 1)
    s.pinch(16.43, 0.24, 1)
    s.pinch(gap, 0.34, 1, "held")
    s.require_grip(15.86, 16.20, 1)
    zero = read("zero")
    height = push(drop, 0.89, "lift")
    if height < 2.4:
        drop += 1.8
        height = push(drop, 0.41, "relift")
    s.photo("right_wrist", "feed")
    s.move(p + EY * (g.stroke + at), 1.12, I, i=1)
    s.settle(0.22, 1, "position")
    push(remain if remain else -2.5, 1.46, "seat")
    s.wait(0.34)
    thick = read("measurement") - zero
    if second:
        shift = push(drop, 0.89, "reopen")
        if shift < thick + lift:
            raise ValueError("measuring foot is not free")
        s.move(p, 1.23, I, i=1)
        s.settle(0.20, 1, "away")
        push(-3.0, 1.42, "empty")
    s.pinch(28.0, 0.26, 1, "released")
    s.move(p + EZ * 43.0 if second else p + EZ * 43.0 + EY * (g.stroke + at), 0.66, i=1)
    s.move([365.0, -185.0, 137.0], 0.85, I, 46.0, i=1)
    s.move([357.0, 196.0, 145.0], 1.03, I, 46.0, i=0)
    s.wait(0.42, name="clear")
    read("zero-check")


def score(trace, scene):
    v = evaluation(trace, scene)
    gr = gripped(v, "clip/tab", 1)
    lifted = (
        ((v["held/lever/key"].astype(int) & 3) > 0) & (v["fork_N"] > 0.03) & (v["clearance"] > 0.42)
    )
    throat = v["travel"] > STROKE - 24.0
    crossings = throat & (abs(v["speed"]) > 0.10)
    v.require(crossings.any() and np.all(lifted[crossings] & gr[crossings]), "drag")
    # A slow scrape can evade a velocity-only test. Only 10 um of elastic
    # settling is allowed in any uninterrupted low-clearance interval.
    creep = max(
        (np.ptp(v["travel"][a:b]) for a, b in blocks(throat & (v["clearance"] <= 0.42))),
        default=0.0,
    )
    v.require(creep <= 0.01, "drag")
    valid = (
        (v["upper_N"] > 0.04)
        & (v["lower_N"] > 0.04)
        & (v["upper_N"] <= 1.4)
        & (v["fork_N"] < 0.008)
    )
    valid &= (
        (v["gap"] <= 0.03) & (v["margin"] >= 0.5) & (v["target"] <= 0.55) & (abs(v["speed"]) < 0.3)
    )
    hits = blocks(valid & gr, v.steps(250))
    v.require(bool(hits), "land")
    v.require(len(blocks(lifted, v.steps(150))) >= 2, "no_second_lift")
    v.require(abs(v["mm"] - v["dial_mm"]).max() < 0.012, "needle")
    contact = (v["upper_N"] > 0.025) & (v["lower_N"] > 0.025)
    if contact.any():
        v.require(v["margin"][contact].min() >= 0.5, "near_hole")
    i = (hits[0][0] + hits[0][1]) // 2 if hits else int(np.argmax(v["upper_N"]))
    if hits:
        a, b = hits[0]
        v.require(
            lifted[:a].any() and lifted[b:].any() and (v["speed"][b:] < -2.0).any(), "withdrawal"
        )
        v.require(np.ptp(v["mm"][a:b]) <= 0.01, "settling")
    ms = terminal(
        v, (v["zero"] > 0) & (v["travel"] < 1.0) & (abs(v["dial_mm"]) <= 0.01), 200, "zero_check"
    )
    return certify(
        v,
        primary=v["gap"][i],
        reading=v["dial_mm"][i],
        low_clearance_travel_mm=creep,
        upper_N=v["upper_N"][i],
        lower_N=v["lower_N"][i],
        drill_mm=v["drill"][i],
        edge_mm=v["edge"][i],
        empty=v["dial_mm"][-1],
        hold_ms=ms,
        seated_ms=max([0.0] + [(b - a) * v.ms for a, b in hits]),
    )
