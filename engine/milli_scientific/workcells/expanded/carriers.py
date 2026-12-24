"""S02. Two free sample carriers and opposing spring shoes in a double-beam holder."""

from .platform import (
    Apparatus,
    free,
    body,
    box,
    cyl,
    slide,
    X,
    Y,
    I,
    EX,
    PART,
    FIXED,
    HANDS,
    evaluation,
    gripped,
    certify,
    terminal,
    angle,
)
from ..camera import project
import numpy as np
from ..core import add, group, mm


def rail_cross_section(root):
    # Six-sided entry profile, 1.0 x 2.2 lower lead-in. Mesh carries no unobserved proxy.
    profile = [(-2, 0), (2, 0), (3, 2.2), (3, 36), (-3, 36), (-3, 2.2)]
    pts = np.array([[x, y, z] for y in (-2.0, 2.0) for x, z in profile])
    add(group(root, "asset"), "mesh", name="cassette-upright", vertex=mm(pts.ravel()))


RACK = np.array([[307.0, -69.0, 9.0], [307.0, 69.0, 9.0]])
SLOTS = np.array([[485.0, -56.0, 18.0], [485.0, 56.0, 18.0]])
KINDS = ("sample", "reference")
H = 53.0
R = 16.0


def tag(a, k):
    return a + "/" + k


def cassette(w, k, p):
    b = free(w, k, p, 0.062, (8, 35, 58), (0, 0, 26.0))
    kw = dict(mask=PART, mu=0.32)
    for d, j in [(-1, "left"), (1, "right")]:
        add(
            b,
            "geom",
            name=tag(k, j),
            pos=mm([0, d * 16, 0]),
            type="mesh",
            mesh="cassette-upright",
            material="lab-coal",
            density="0",
            group=1,
            contype=PART,
            conaffinity=HANDS | FIXED | PART,
            solref=".001 1.25",
            solimp=".978 .998 .000035",
            friction=".32 .00008 .000008",
        )
    for z, j in [(3.85, "lower"), (32.5, "upper")]:
        box(b, tag(k, j), [0, 0, z], [6, 28, 6.3 if j == "lower" else 7], "anodic", **kw)
    box(b, k + "/glass", [0, 0, 18], [1.8, 28, 22], "film" if k == "sample" else "optic", **kw)
    box(b, k + "/grip", [0, 0, 46], [17, 16, 20], "pine", mask=PART, mu=1.25, condim=4)
    # The two anodised inlays are the human and machine-readable identity marks.
    box(
        b,
        k + "/badge",
        [0, 0, 56.09],
        [13, 12, 0.18],
        "orange" if k == "sample" else "blue",
        mask=0,
    )
    for i in range(1 if k == "sample" else 2):
        box(b, k + f"/stroke{i}", [0, -2 + 4 * i, 56.21], [8, 1.4, 0.06], "paper", mask=0)


def holder(w, k, p, shim):
    x, y, z = p
    h = body(w, "fixture-" + k, p)
    # The shoulders sit in 0.7 mm recesses. Split the top skin so their
    # underside is supported without sharing volume with the base.
    box(h, k + "/base", [0, 0, -3.35], [31, 58, 5.1], "anodic")
    box(h, k + "/deck-centre", [0, 0, -0.45], [9, 27, 0.7], "anodic")
    for side in (-1, 1):
        box(h, k + f"/deck-side{side}", [10 * side, 0, -0.45], [11, 58, 0.7], "anodic")
        box(h, k + f"/deck-end{side}", [0, 23.75 * side, -0.45], [9, 10.5, 0.7], "anodic")
    for t, knee in [(-1, "left"), (1, "right")]:
        lift = shim if t == 1 else 0.0
        if lift > 0:
            box(h, k + "/shim-" + knee, [0, 16 * t, lift / 2 - 0.8], [9, 5, lift], "steel")
        box(h, k + "/ledge-" + knee, [0, 16 * t, lift - 0.4], [9, 5, 0.8], "steel")
        box(h, k + "/guide-" + knee, [0, 20.85 * t, 13.8], [14, 4.7, 27.6], "anodic")
        for u in (-1, 1):
            # Leave an open channel for the full stroke of the spring tail.
            # Keep the 7.2 mm throat and the original outer envelope.
            way = k + f"/way{t}{u}"
            box(h, way, [u * 4.65, t * 16.7, 11.2], [2.1, 3.6, 21.8], "coal")
            box(h, way + "-heel", [u * 6.4, t * 16.7, 5.1], [1.4, 3.6, 9.6], "coal")
            box(h, way + "-rib", [u * 6.4, t * 18.1, 16], [1.4, 0.8, 12.2], "coal")
            # One floating shoe on each side. A rounded nose opens on the leading edge.
            name = k + f"/leaf{t}{u}"
            b = body(w, name, p + [u * 4.52, 16 * t, 24], mass=0.003, dims=(6, 5, 20))
            slide(b, name, EX * u, [-0.12, 0.95], k=165, c=0.32, inertia=0.0008)
            cyl(b, name, [0, 0, 0], 1.8, 3.6, "brass", Y, mask=PART, mu=0.20)
            box(b, name + "-tail", [u * 1.6, 0, -6.8], [0.38, 3.25, 14.5], "satin", mask=PART)
    for d in [-1, 1]:
        cyl(w, k + "/window" + str(d), [x + d * 40, y, z + 18], 11, 2, "optic", X)
        cyl(w, k + "/baffle" + str(d), [x + d * 45, y, z + 18], 15, 8, "anodic", X)
        box(w, k + "/wall" + str(d), [x + d * 55, y, 24], [12, 78, 48], "coal")


class Instrument(Apparatus):
    key = "S02"
    revision = "scientific-30.2-carrier"
    handles = tuple(k + "/grip" for k in KINDS)

    def __init__(self, seed=0, *, exchange=None, shim=0.0, mask_mm=0.0):
        if not np.isfinite(shim) or shim < 0:
            raise ValueError("shim thickness must be finite and nonnegative")
        rng = np.random.default_rng(seed)
        self.swap = bool((rng.integers(2) if seed else False) if exchange is None else exchange)
        self.shim, self.mask = shim, mask_mm
        self.configure(
            seed,
            dict(feed=RACK.tolist(), seats=SLOTS.tolist()),
            exchange=self.swap,
            shim=shim,
            offset=mask_mm,
        )
        self.fields = {
            k + "/" + n: u
            for k in KINDS
            for n, u in [
                ("err", "mm"),
                ("gapL", "mm"),
                ("gapR", "mm"),
                ("tilt", "deg"),
                ("margin", "mm"),
                ("flex", "mm"),
                ("z", "mm"),
                ("direction", "1"),
            ]
        }
        self.monitor_pairs = {}
        # A tilted or swapped cassette must not load its glass on either slot.
        guards = [
            slot + "/" + part
            for slot in KINDS
            for part in (
                "base",
                "deck-centre",
                *(f"deck-{part}{sign}" for part in ("side", "end") for sign in (-1, 1)),
                *(("shim-right",) if shim > 0 and slot == KINDS[1] else ()),
                "ledge-left",
                "ledge-right",
                "guide-left",
                "guide-right",
                *(
                    f"{stem}{t}{u}{end}"
                    for t in (-1, 1)
                    for u in (-1, 1)
                    for stem, ends in (("way", ("", "-heel", "-rib")), ("leaf", ("", "-tail")))
                    for end in ends
                ),
            )
        ]
        for k in KINDS:
            self.monitor_pairs[k + "/glass-load"] = (k + "/glass", guards)
            for side in ("left", "right"):
                self.monitor_pairs[k + "/support-" + side] = (k + "/" + side, k + "/ledge-" + side)
            for t in (-1, 1):
                for u in (-1, 1):
                    self.monitor_pairs[k + f"/push{t}{u}"] = (
                        k + ("/left" if t < 0 else "/right"),
                        k + f"/leaf{t}{u}",
                    )

    def build(self, w, root):
        rail_cross_section(root)
        box(w, "s02-staging", [307, 0, 4.5], [58, 200, 9], "rubber")
        box(w, "s02-chamber", [485, 0, 3.5], [164, 219, 7], "anodic")
        for x in (421, 549):
            box(w, "s02-flange" + str(x), [x, 0, 22], [6, 216, 30], "ivory")
        for n, k in enumerate(KINDS):
            cassette(w, k, RACK[n ^ self.swap] + [0, 0, 0.05])
            y = SLOTS[n][1]
            for j in (-1, 1):
                box(w, k + "/rail" + str(j), [485, y + j * 19, 9.5], [96, 5, 5], "steel")
            holder(w, k, SLOTS[n], self.shim if n else 0.0)
            for j in (-1, 1):
                box(
                    w,
                    k + "/mask-side" + str(j),
                    [510, y + self.mask + j * 11, 36],
                    [1.0, 8, 30],
                    "anodic",
                )
                box(
                    w,
                    k + "/mask-end" + str(j),
                    [510, y + self.mask, 36 + j * 11],
                    [1.0, 14, 8],
                    "anodic",
                )

    def measure(self, m, d, obs):
        values = {}
        for n, k in enumerate(KINDS):
            p = self.pos(d, k)
            A = self.R(d, k)
            delta = p - SLOTS[n]
            local = A.T @ (-delta + np.array([0.0, self.mask, 18.0]))
            e, f = local[1], local[2] - 18
            # Rectangular beam. Include axial walk across the 6 mm mask.
            margin = min(14.0 - abs(e) - 4.0, 11.0 - abs(f) - 5.0) - 3 * np.linalg.norm(A[0, 1:])
            margin = min(margin, 3.0 - abs(self.mask), 2.0)
            values.update(
                {
                    k + "/err": np.hypot(*delta[:2]),
                    k + "/gapL": delta[2] - 16 * A[2, 1],
                    k + "/gapR": delta[2] + 16 * A[2, 1] - (self.shim if n else 0),
                    k + "/tilt": angle(A[0, 0]),
                    k + "/direction": A[2, 2],
                    k + "/margin": margin,
                    k + "/z": p[2],
                    k + "/flex": min(
                        self.mm(d, k + f"/leaf{t}{u}") for t in (-1, 1) for u in (-1, 1)
                    ),
                }
            )
        return values


def identify(rgb, lens, p):
    u, v = np.rint(project(lens, p + [0, 0, 56.0])).astype(int)
    block = rgb[v - 7 : v + 8, u - 7 : u + 8].astype(float)
    a = block[:, :, 0] - block[:, :, 2]
    red = int((a > 62).sum())
    blue = int((a < -54).sum())
    if max(red, blue) < 8 or not (red > 2 * blue or blue > 2 * red):
        raise RuntimeError(("unreadable frame", u, v, red, blue))
    import cv2

    ink = (np.min(block, axis=2) > 174).astype("uint8")
    count, _, stats, _ = cv2.connectedComponentsWithStats(ink, connectivity=8)
    marks = sum(1 for q in stats[1:] if q[4] >= 4 and q[3] >= 4)
    expected = 1 if red > blue else 2
    if marks != expected:
        raise RuntimeError(("frame code", marks, expected, stats.tolist()))
    return marks - 1, [int(u), int(v), red, blue, marks]


def drive(s, g, *, swap=False, raise_mm=0.0, grip=14.7, drop=0.12):
    feed = np.array(g.feed)
    rgb, lens = s.photo("head", "rack")
    order = [identify(rgb, lens, p) for p in feed]
    if sorted(i[0] for i in order) != [0, 1]:
        raise RuntimeError(order)
    s.note("identified", crops=order)
    for n, seat in enumerate(g.seats):
        p = feed[[i[0] for i in order].index(n ^ swap)]
        z = H - 12.2
        pick = p + [0, 0, z]
        target = np.array(seat) + [0, 0, z]
        s.move([*p[:2], 120], 0.85, I, 27.0, name="approach")
        s.move(pick, 0.55)
        s.settle(0.22)
        s.pinch(16.45, 0.28)
        s.pinch(grip, 0.40, name="grip")
        s.require_grip(15.7, 16.3)
        s.move([*p[:2], 122], 0.65, name="raised")
        s.wait(0.16)
        s.move([*target[:2], 122], 1.06, name="above")
        s.settle(0.30)
        s.move(target + [0, 0, 32], 0.52)
        s.settle(0.24, name="guided")
        s.move(target + [0, 0, 18], 0.52, name="flex")
        s.move(target + [0, 0, 1.3 + raise_mm], 0.54)
        s.move(target + [0, 0, drop + raise_mm], 0.24)
        s.settle(0.19, name="seated")
        s.pinch(28, 0.24, name="released")
        s.move([*target[:2], 130], 0.57)
        s.wait(0.18)
        s.bias[0][:] = 0.0
    s.move([280.0, -165.0, 170.0], 1.2, I, 48.0)
    s.wait(0.42, name="clear")
    s.photo("head", "paired")


def score(trace, scene):
    v = evaluation(trace, scene)
    allok = v["pads"] == 0
    readings = []
    last = -1
    for k in KINDS:
        v.require(np.max(v[k + "/glass-load"]) <= 1e-6, k + "/glass_contact")
        held = gripped(v, k + "/grip")
        i = np.flatnonzero(held)
        v.require(len(i) >= v.steps(150) and i[0] > last, k + "/bilateral_order")
        if len(i):
            last = i[-1]
            v.require(v[k + "/z"][held].max() > 47, k + "/lift_clear")
        gap = np.maximum(abs(v[k + "/gapL"]), abs(v[k + "/gapR"]))
        normal = v[k + "/tilt"]
        force = np.minimum.reduce([v[k + f"/push{t}{u}"] for t in (-1, 1) for u in (-1, 1)])
        weight = np.minimum(v[k + "/support-left"], v[k + "/support-right"])
        ok = (
            (gap <= 0.20)
            & (normal <= 0.5)
            & (v[k + "/margin"] >= 0.50)
            & (v[k + "/direction"] > 0.99)
            & (v[k + "/err"] <= 0.65)
        )
        v.require(ok[-1], k + "/axis_or_gap")
        pressed = (force > 0.003) & (weight > 0.05) & (v[k + "/flex"] > 0.08)
        v.require(pressed[-1], k + "/both_seats_and_shoes")
        v.require(np.any(held & (v[k + "/flex"] > 0.08)), k + "/open_spring")
        allok &= ok & pressed
        readings.append(
            dict(
                frame=k,
                peak_glass_N=v[k + "/glass-load"].max(),
                gap_mm=float(gap[-1]),
                angle_deg=float(normal[-1]),
                beam_clearance_mm=float(v[k + "/margin"][-1]),
                shoe_N=float(force[-1]),
                ledge_N=float(weight[-1]),
            )
        )
    ms = terminal(v, allok, 300)
    return certify(v, hold_ms=ms, frames=readings, primary=max(x["gap_mm"] for x in readings))
