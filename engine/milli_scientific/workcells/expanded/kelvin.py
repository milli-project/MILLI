"""S18. Two floating four-wire clamps. Pinch the tails to spread each pair of jaws."""

import math
import numpy as np
from .platform import (
    body,
    box,
    cyl,
    shaft,
    ratio,
    PART,
    I,
    EZ,
    EX,
    X,
    rot,
    Apparatus,
    evaluation,
    certify,
    terminal,
    blocks,
)
from ..core import add
from .multimeter import lead
from .responses import four_wire

HEADS = ("high", "low")
ENAMEL = ("red", "coal")
R = 2.50
REST = np.array([[317.0, -166.0, 57.0], [317.0, 166.0, 57.0]])
BINDING = np.array([[427.0, -65.0, 56.0], [427.0, 65.0, 56.0]])
SIDES = (-1, 1)


def branch(k, j):
    return k + ("/source" if j < 0 else "/sense")


def clamp(w, root, key, pos, color, pivot, route, k, insulator):
    # Keep the 6 g rotating stock separate from the two hinged jaws.
    # Infer its tensor from the three coaxial cylinders at one effective density.
    shaft_r, length, cap_r, step = 3.8, 26.0, 2.78, 1.0
    volume_mm3 = math.pi * (shaft_r**2 * length + 2 * cap_r**2 * step)
    density = 0.006 * 1e9 / volume_mm3
    b = body(w, key, pos)
    add(b, "freejoint", name=key + "/free")
    cyl(b, key + "/pin", [0, 0, 0], shaft_r, length, "brushed", X, mask=PART, density=density)
    for s in SIDES:
        p = [s * (length + step) / 2, 0.0, 0.0]
        cyl(b, key + f"/cap{s}", p, cap_r, step, "gold", X, mask=PART, density=density)
    # Left and right tails share a cross pin. The insulated carrier indexes the equalizer.
    for j in SIDES:
        tag = branch(key, j)
        a = body(b, tag, mass=0.009, dims=(12.0, 12.0, 57.0), com=(0.0, j * 6.0, 5.0))
        shaft(a, tag + "/pivot", EX * j, [0.35, 13.5], k=k, rest=-1.65, c=0.00135)
        box(
            a,
            tag + "/grip",
            [0.0, j * 12.0, 24.0],
            [14.0, 5.6, 20.0],
            color,
            rot("x", -10.5 * j),
            mask=PART,
            mu=1.32,
        )
        box(
            a,
            tag + "/lug",
            [0.0, j * 8.0, 9.0],
            [11.0, 4.6, 14.0],
            "ink",
            rot("x", -28.0 * j),
            mask=PART,
        )
        box(
            a,
            tag + "/lower",
            [0.0, j * 5.25, -9.0],
            [10.0, 4.4, 14.0],
            color,
            rot("x", 4.0 * j),
            mask=PART,
        )
        box(a, tag + "/jaw", [0.0, j * 4.25, -21.0], [8.8, 3.8, 10.0], "coal", mask=PART)
        # Electrically isolated lands. The same terminal must touch both jaw inserts.
        # Twin angled faces of one folded gold leaf. Four lines of contact support the pin.
        for n in SIDES:
            center = np.array([n * 1.61, j * 1.50, -21.0])
            Q = rot("x", -3.255 * j) @ rot("z", -j * n * 23.0)
            thick = 0.10 if tag == insulator else 0.0
            if thick:
                box(
                    a,
                    tag + "/oxide" + str(n),
                    center - j * Q[:, 1] * (0.6 - 0.5 * thick),
                    [3.04, thick, 8.2],
                    "grey",
                    Q,
                    mask=PART,
                    mu=0.87,
                    solref=".0013 1.18",
                    solimp=".987 .999 .00005",
                )
            box(
                a,
                tag + "/contact" + str(n),
                center + j * Q[:, 1] * (0.5 * thick),
                [3.04, 1.20 - thick, 8.2],
                "gold",
                Q,
                mask=PART,
                mu=0.87,
                solref=".0013 1.18",
                solimp=".987 .999 .00005",
            )
        cyl(a, tag + "/eyelet", [0.0, j * 8.36, 25.0], 2.0, 2.1, "brass", rot("x", 90.0), mask=PART)
    ratio(root, branch(key, -1) + "/pivot", branch(key, 1) + "/pivot", 1.0, tau=0.003)
    lead(root, b, w, key, [11.0, 0.0, 0.0], route, pivot, 0.155)


def terminal_block(w):
    box(w, "rubber/mat", [414.0, 0.0, 4.0], [360.0, 440.0, 8.0], "ink")
    box(w, "jig", [427.0, 0.0, 12.5], [90.0, 191.0, 9.0], "anodic")
    box(w, "resistance", [427.0, 0.0, 21.0], [44.0, 67.0, 8.0], "brushed")
    for i, key in enumerate(HEADS):
        x, y, h = BINDING[i]
        box(w, key + "/strip", [x, y * 0.73, 19.5], [36.0, 46.0, 5.0], "copper")
        cyl(w, key + "/insulator", [x, y, 25.5], 9.0, 7.0, "coal")
        cyl(w, key + "/terminal", [x, y, 37.5], R, 17.0, "bright", mu=0.83)
        cyl(w, key + "/adjacent", [x + 22.0, y, 31.5], R, 29.0, "brushed")
        u, v, z = REST[i]
        box(w, key + "/base", [u, v, 13.0], [56.0, 48.0, 10.0], "abs")
        # Two shelves support only the hinge ends. Nothing is kinematically attached.
        for sign in SIDES:
            box(
                w,
                key + "/saddle" + str(sign),
                [u + sign * 10.5, v, 35.60],
                [3.8, 13.0, 35.20],
                "coal",
            )
        x2, y2 = 484.0, v
        cyl(w, key + "/post", [x2, y2, 40.0], 5.0, 64.0, "brushed")
        cyl(w, key + "/gland", [x2, y2, 73.5], 7.0, 3.0, "ink")


class Instrument(Apparatus):
    key = "S18"
    handles = tuple(branch(k, j) + "/grip" for k in HEADS for j in SIDES)
    monitor_pairs = {}
    fields = {}
    for i, k in enumerate(HEADS):
        monitor_pairs[k + "/rest"] = (k + "/pin", (k + "/saddle1", k + "/saddle-1"))
        fields.update(
            {
                k + "/x": "mm",
                k + "/y": "mm",
                k + "/z": "mm",
                k + "/gap": "mm",
                k + "/angle": "deg",
                k + "/low": "mm",
                k + "/high": "mm",
                k + "/mid": "mm",
            }
        )
        for j in SIDES:
            label = branch(k, j)
            lands = (label + "/contact1", label + "/contact-1")
            monitor_pairs[label] = (lands, k + "/terminal")
            monitor_pairs[label + "/fault"] = (
                lands,
                (
                    k + "/adjacent",
                    HEADS[1 - i] + "/adjacent",
                    HEADS[1 - i] + "/terminal",
                    k + "/insulator",
                ),
            )

    def __init__(self, seed=0, *, stiffness=None, insulator=None, park_guides=True):
        self.insulator = insulator
        if type(park_guides) is not bool:
            raise ValueError("park_guides must be a boolean")
        self.park_guides = park_guides
        rng = np.random.default_rng(seed)
        self.k = (
            (0.375 if not seed else rng.uniform(0.345, 0.407)) if stiffness is None else stiffness
        )
        self.configure(
            seed,
            dict(rack=REST.tolist(), posts=BINDING.tolist(), diameter=5.0, labels=list(HEADS)),
            spring=self.k,
            insulator=insulator,
        )
        if self.park_guides:
            self.layout["assembly"]["park_guides"] = "S18-park-guides-2"

    def build(self, w, root):
        terminal_block(w)
        for i, key in enumerate(HEADS):
            clamp(
                w,
                root,
                key,
                REST[i],
                ENAMEL[i],
                0.083,
                [484.0, REST[i, 1], 75.0],
                self.k,
                self.insulator,
            )

        # Older replay wrappers can still append the identical physical guides.
        if self.park_guides and "rack18" not in self.layout:
            for name, (x, y, _) in zip(HEADS, REST):
                for side in SIDES:
                    box(
                        w,
                        f"{name}/park_stop{side}",
                        [x, y + side * (12.53 + 4.5 / 2), (18.0 + 69.60) / 2],
                        [8.0, 4.5, 69.60 - 18.0],
                        "brushed",
                    )

    def ready(self, m, d):
        self.inserts = {}
        for k in HEADS:
            for j in SIDES:
                tag = branch(k, j)
                materials = ("contact", "oxide") if self.insulator == tag else ("contact",)
                self.inserts[tag] = np.array(
                    [self.geom[tag + "/" + layer + str(n)] for layer in materials for n in SIDES]
                )

    def measure(self, m, d, obs):
        out = {}
        for i, k in enumerate(HEADS):
            p = self.pos(d, k)
            # Support functions of the actual oriented inserts (including the
            # insulating layer) along the jaw axis and the upright terminal.
            axis = self.R(d, k)[:, 1]
            inside = []
            centers = []
            low, high = math.inf, -math.inf
            for j in SIDES:
                ids = self.inserts[branch(k, j)]
                centers_mm = d.geom_xpos[ids] * 1000.0
                half = m.geom_size[ids] * 1000.0
                basis = d.geom_xmat[ids].reshape(-1, 3, 3)
                reach = np.sum(np.abs(axis @ basis) * half, axis=1)
                inside.append(np.min(j * ((centers_mm - p) @ axis) - reach))
                extent = np.sum(np.abs(basis[:, 2, :]) * half, axis=1)
                low = min(low, np.min(centers_mm[:, 2] - extent))
                high = max(high, np.max(centers_mm[:, 2] + extent))
                centers.append(np.mean(centers_mm[:2], axis=0))
            gap = sum(inside)
            mid = (centers[0] + centers[1]) * 0.5
            post = self.geom[k + "/terminal"]
            post_z = 1000.0 * d.geom_xpos[post, 2]
            post_half = 1000.0 * m.geom_size[post, 1]
            angle = math.degrees(math.acos(np.clip(self.R(d, k)[2, 2], -1, 1)))
            out.update(
                {
                    k + "/x": p[0],
                    k + "/y": p[1],
                    k + "/z": p[2],
                    k + "/gap": gap,
                    k + "/angle": angle,
                    k + "/mid": math.hypot(mid[0] - BINDING[i][0], mid[1] - BINDING[i][1]),
                    k + "/low": low - (post_z - post_half),
                    k + "/high": post_z + post_half - high,
                }
            )
        return out

    def indicate(self, m, d):
        tags = [branch(k, j) for k in HEADS for j in SIDES]
        return four_wire(self.read(m, d), tags, self.insulator)


def drive(
    s,
    g,
    *,
    close=23.0,
    takeup=30.65,
    slow=1.34,
    # Unload the spring progressively as the four contacts close on each post.
    release=2.15,
    extra=0.0,
    only=False,
    lateral=0.04,
    height=16.4,
    drop=0.80,
    delta1=-0.040,
    delta2=0.120,
    speed=1.0,
):
    s.photo("head", "leads")
    for i in range(1 if only else 2):
        p = np.array(g.rack[i]) + EZ * height
        target = (
            np.array(g.posts[i])
            + EZ * (height + drop + (extra if i == 1 else 0.0))
            + [lateral, delta2 if i else delta1, 0]
        )
        s.move(p + EZ * 59.0, 0.5 + 0.0034 * np.linalg.norm(s.targets[0][0] - p), I, 43.0)
        s.move(p, 0.64)
        s.settle(0.24)
        s.pinch(32.4, 0.30)
        s.pinch(takeup, 0.39)
        s.move(p + EZ * 5.0, 0.55)
        s.pinch(close, slow, name="compressed")
        s.require_grip(close + 0.12, close + 4.5)
        s.photo("wrist", "acquire")
        s.move(p + EZ * 49.0, 0.92 * speed)
        s.move(target + EZ * 49.0, 1.36 * speed)
        s.settle(0.20)
        s.move(target + EZ * 15.0, 0.83)
        s.move(target, 0.68)
        s.settle(0.23, name="over")
        s.pinch(30.0, release, name="close")
        s.pinch(43.0, 0.37, name="free")
        s.wait(0.27)
        s.note("paths", contacts=s.obs["display"]["paths"])
        s.move(target + EZ * 72.0, 0.90)
        if i == 0:
            s.move([300.0, -99.0, 177.0], 0.90, I, 42.0)
    s.move([278.0, -184.0, 184.0], 1.61, I, 45.0)
    s.wait(0.50, name="clear")
    s.photo("head", "all-four")


def score(trace, scene):
    v = evaluation(trace, scene)
    all_on = v["pads"] == 0
    slips = []
    margins = []
    engagements = []
    for i, k in enumerate(HEADS):
        cover = (v[k + "/low"] >= 0.5) & (v[k + "/high"] >= 0.5)
        paths = np.ones(v.N + 1, bool)
        hands = np.zeros(v.N + 1, np.int32)
        for j in SIDES:
            tag = branch(k, j)
            v.require(not (v[tag + "/fault"] > 0.005).any(), "short")
            paths &= v[tag] > 0.028
            hands |= v["held/" + tag + "/grip"].astype(int)
        exposure = (v[k + "/gap"] - 5.0 >= 0.30) & (hands == 3) & (v[k + "/mid"] < 0.8)
        v.require(exposure.any() and v[k + "/rest"][0] > 0.01, "missed_open" + k)
        seated = paths & cover & (hands == 0) & (v[k + "/angle"] < 4.0)
        all_on &= seated
        interval = blocks(seated, v.steps(300))
        slip = 0.0
        if interval:
            start = interval[0][0]
            slip = math.sqrt(sum(np.ptp(v[k + "/" + ch][start:]) ** 2 for ch in "xyz"))
            engagements.append(start)
            v.require(seated[start:].all(), "lost" + k)
        else:
            v.require(False, "unseated" + k)
        v.require(slip <= 0.30, "moved" + k)
        slips.append(slip)
        margins.append(min(v[k + "/low"][-1], v[k + "/high"][-1]))
    ms = terminal(v, all_on, 300, "four_contacts")
    return certify(
        v,
        primary=max(slips),
        hold_ms=ms,
        drift=slips,
        edges=margins,
        closed_ms=[q * v.ms for q in engagements],
        terminal_N=[v[branch(k, j)][-1] for k in HEADS for j in SIDES],
    )
