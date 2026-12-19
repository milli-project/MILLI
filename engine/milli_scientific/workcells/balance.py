"""S26. One free 100 g check weight, a compliant beam and five commanded locations."""

import numpy as np
from .core import Fixture, table, source, install, apply_pose, rot, IDENTITY, HANDS, FIXED, PART

SET = np.array([[0, 0], [25, -20], [25, 20], [-25, 20], [-25, -20]], dtype=float)


class Balance(Fixture):
    key = "S26"

    def __init__(self, seed=0, offset=None, **kw):
        self.seed = seed
        rng = np.random.default_rng(seed)
        self.center = np.array([380.0, 28.0, 0.0])
        self.R = rot("z", -90)
        order = np.r_[0, rng.permutation(np.arange(1, 5))] if seed else np.arange(5)
        self.points = SET[order]
        self.nominal = np.array([95.0, -28.0, 0.0])
        perturb = (
            (rng.uniform(-3.2, 3.2, 2) if seed else np.zeros(2))
            if offset is None
            else np.asarray(offset)
        )
        self.initial_pose = self.nominal + np.r_[perturb, 0.0]
        self.layout = dict(
            seed=seed,
            origin_mm=self.center.tolist(),
            R=self.R.tolist(),
            points_mm=self.points.tolist(),
            start_mm=self.initial_pose.tolist(),
        )

    def assemble(self, root):
        world = table(root, self.key)
        x = source("S26/scale.xml")
        install(root, x, ("asset", "equality", "contact", "tendon", "sensor"))
        defaults = {h.get("class"): h.find("geom").attrib for h in x.findall("./default/default")}
        for b in x.findall("worldbody/body"):
            free = b.get("name") == "weight"
            if free:
                from .core import mm

                b.set("pos", mm(self.initial_pose + [0, 0, 0.2]))
            for g in b.iter("geom"):
                kind = g.attrib.pop("class")
                g.attrib.update({**defaults[kind], **g.attrib})
                if g.get("name", "").startswith("LCD/"):
                    g.attrib.pop("rgba", None)
                if kind == "contact":
                    g.attrib.update(
                        contype=str(PART if free else FIXED),
                        conaffinity=str(HANDS | (FIXED if free else PART)),
                    )
            apply_pose(b, self.center, self.R)
            world.append(b)

    def bind(self, m, d, arms):
        super().bind(m, d, arms)
        self.mass = m.body("weight").id
        self.tray = m.body("bed").id
        self.foot = m.geom("weight/foot").id
        self.handle = m.geom("weight/handle").id
        self.cap = m.geom("weight/crown").id
        self.faces = np.array([m.geom(i).name.startswith("pan/face/") for i in range(m.ngeom)])
        self.bench = np.array([m.geom(i).name.startswith("desk") for i in range(m.ngeom)])
        self.v = m.jnt_dofadr[m.joint("weight/free").id]
        self.cell = m.jnt_qposadr[m.joint("cell/z").id]
        self.rp = [m.joint("cell/" + k).qposadr[0] for k in ("roll", "pitch")]
        self.units = dict(
            roll_deg="deg",
            pitch_deg="deg",
            x="mm",
            y="mm",
            bottom="mm",
            height="mm",
            tilt="deg",
            speed="mm/s",
            weigh="g",
            held="bit",
            fingers="bit",
            sole_N="N",
            desk_N="N",
            bad="1",
            wrong="1",
            indent="mm",
            grip_N="N",
            cap_N="N",
        )

    def read(self, m, d):
        R = d.xmat[self.tray].reshape(3, 3)
        U = d.xmat[self.mass].reshape(3, 3)
        world = d.xpos[self.mass]
        x, y, z = 1000 * ((world - d.xpos[self.tray]) @ R)
        tilt = np.degrees(np.arccos(np.clip(U[:, 2] @ R[:, 2], -1.0, 1.0)))
        bottom = z - 12.5 * np.sin(np.radians(tilt))
        speed = 1000 * np.linalg.norm(d.qvel[self.v : self.v + 3])
        held = fingers = wrong = bad = 0
        sole = ground = press = grip = cap = 0.0
        if d.ncon:
            pairs = d.contact.geom
            # Elliptic cone. The first row of each active contact is its normal force.
            addr = d.contact.efc_address
            force = (
                np.where(addr >= 0, d.efc_force[np.maximum(addr, 0)], 0.0)
                if d.nefc
                else np.zeros(d.ncon)
            )
            for a, b, f, depth in self.touches(m, d):
                if f < 1e-6:
                    continue
                fingers |= int(self.pads[a])
                if not self.pads[a] or b not in (self.handle, self.cap):
                    wrong = 1
                if b == self.handle:
                    held |= int(self.pads[a])
                    grip += f
                elif b == self.cap:
                    cap += f
            a, b = pairs.T
            left = self.body[a] == self.mass
            right = self.body[b] == self.mass
            obj = np.where(left, a, b)
            other = np.where(left, b, a)
            test = (left | right) & ~self.hands[other] & (force > 1.0e-6)
            if np.any(test):
                support = test & (obj == self.foot) & self.faces[other]
                desk = test & (obj == self.foot) & self.bench[other]
                bad = int(np.any(test & ~support & ~desk))
                sole = force[support].sum()
                ground = force[desk].sum()
                press = max(0.0, -1000 * d.contact.dist[test].min())
        return dict(
            roll_deg=np.degrees(d.qpos[self.rp[0]]),
            pitch_deg=np.degrees(d.qpos[self.rp[1]]),
            x=x,
            y=y,
            bottom=bottom,
            height=world[2] * 1000,
            tilt=tilt,
            speed=speed,
            weigh=-4.0e7 * d.qpos[self.cell] / 9.81,
            held=held,
            fingers=fingers,
            sole_N=sole,
            desk_N=ground,
            bad=bad,
            wrong=wrong,
            indent=press,
            grip_N=grip,
            cap_N=cap,
        )

    def status(self, m, d):
        p = 1000 * d.xpos[self.mass]
        local = self.R.T @ (p - self.center)
        axis = d.xmat[self.mass].reshape(3, 3)[:, 2]
        return f"foot {local.round(3)}, tilt {np.degrees(np.arccos(np.clip(axis[2], -1, 1))):.3f}, g {-d.joint('cell/z').qpos[0] * 4e7 / 9.81:.2f}"


def drive(s, scene, *, take=5, g=18.2, h=23.55, drop=0.065, unsafe_exit=False):
    from .weight_vision import locate

    start = scene.center + scene.R @ scene.nominal
    xy, diagnostics = locate(*s.photo("head", "mass-locate"), start)
    start[:2] = xy
    s.note("crown", xy_mm=xy, **diagnostics)
    if abs(s.grams()) > 0.8:
        raise RuntimeError("pan not at zero")
    s.move([*start[:2], 92], 0.8, IDENTITY, 30, name="approach")
    s.move([*start[:2], h], 0.65)
    s.settle(0.28, name="at-neck")
    for k, point in enumerate(scene.points[:take]):
        s.pinch(g, 0.2)
        s.require_grip(19.75, 20.10)
        p = scene.center + scene.R @ np.r_[point, 40.0]
        s.move([*start[:2], h + 58], 0.64 if not k else 0.4, name="lift")
        s.wait(0.1, name="raised")
        s.move([*p[:2], h + 58], 0.72 if not k else 0.60)
        s.settle(0.22, name="above")
        s.move([*p[:2], h + 40 + drop], 0.4)
        s.settle(0.24, name="seat")
        s.pinch(30, 0.18, name="released")
        s.move([*p[:2], h + 55], 0.32)
        # The controller can read the scale but not the mass transform or support force.
        window = []
        for _ in range(75):
            s.tick()
            window.append(s.grams())
            if len(window) >= 20 and max(abs(x - 100.0) for x in window[-20:]) < 0.5:
                break
        else:
            raise RuntimeError("no stable reading on scale")
        s.note("stable", grams=float(np.mean(window[-20:])), count=len(window))
        if k == take - 1:
            s.photo("head", "fifth-reading")
        start = p
        if k < take - 1:
            s.bias[0][:] = 0.0
            s.move([*p[:2], h + 40], 0.32)
            s.settle(0.22, name="next-grasp")
    if not unsafe_exit:
        s.move([*start[:2], 102.0], 0.38, gap=36)
        s.wait(0.12, name="above-cap")
    s.move([362, -146, 141], 1.0, gap=47)
    s.wait(0.5, name="clear")


def score(trace, scene):
    from .grading import Evidence, blocks

    v = Evidence(trace, scene.units)
    # Clusters consist of consecutive hands-off periods, not instructions or event tags.
    xyz = np.c_[v["x"], v["y"]]
    v.require(np.max(v["wrong"]) == 0, "off_handle_or_frame")
    v.require(np.max(v["bad"]) == 0, "nonsole_contact")
    v.require(np.max(v["indent"]) < 0.12, "excess_seating_depth")
    v.require(np.max(v["desk_N"][:100]) > 0.5, "not_started_on_pad")
    free = blocks(v["fingers"] == 0, v.steps(150))
    placed = [(a, b) for a, b in free if a > 0 and (v["sole_N"][a:b] > 0.1).any()]
    v.require(len(placed) == 5, "five_distinct_landings")
    v.require(
        len(set(map(tuple, scene.points))) == 5 and np.all(scene.points[0] == 0),
        "invalid_instruction",
    )
    v.require(sorted(map(tuple, scene.points)) == sorted(map(tuple, SET)), "quadrants")
    first = 0
    measures = []
    for i, (a, b) in enumerate(placed[:5]):
        target = scene.points[i]
        held = (v["held"][first:a] == 3) & (v["grip_N"][first:a] > 0.5)
        v.require(held.sum() >= v.steps(100), "bilateral_grasp")
        lifted = v["bottom"][first:a][held]
        clear = lifted.max(initial=-100)
        v.require(clear >= 3.0, "incomplete_lift")
        translating = v["speed"][first:a] > 3.0
        if i > 0:
            last = scene.points[i - 1]
            travel = np.linalg.norm(xyz[first:a] - last, axis=1)
            outside = np.minimum(travel, np.linalg.norm(xyz[first:a] - target, axis=1)) > 1.0
            v.require(
                not np.any((v["bottom"][first:a] < 3.0) & outside & translating),
                "dragged_between_positions",
            )
        err = np.linalg.norm(xyz[a:b] - target, axis=1)
        valid = (
            (v["sole_N"][a:b] > 0.85)
            & (v["desk_N"][a:b] == 0)
            & (err <= 0.75)
            & (v["tilt"][a:b] <= 1)
            & (v["speed"][a:b] <= 0.20)
            & (abs(v["weigh"][a:b] - 100.0) <= 0.5)
        )
        if i == 4:
            v.require(b == v.N + 1, "contact_after_last_release")
        v.require(not np.any(v["desk_N"][a:]), "returned_to_desk")
        # Require the full trailing stable run to the next contact or final endpoint.
        bad = np.flatnonzero(~valid)
        k = bad[-1] + 1 if len(bad) else 0
        start = a + int(k)
        count = min(b, v.N) - start
        v.require(count >= v.steps(400), f"point_{i}_not_stable")
        if start < b:
            slip = np.linalg.norm(xyz[start:b] - xyz[start], axis=1)
            v.require(slip.max() <= 0.10 + 1.0e-12, "slid")
            measures.append(
                dict(
                    target_mm=target,
                    release=a,
                    stable=start,
                    end=b,
                    hold_ms=count * v.ms,
                    clearance_mm=clear,
                    error_mm=err[k:].max(),
                    tilt_deg=v["tilt"][start:b].max(),
                    slip_mm=slip.max(),
                    speed_mm_s=v["speed"][start:b].max(),
                    bed_N=np.median(v["sole_N"][start:b]),
                    reading_g=np.median(v["weigh"][start:b]),
                    actual_mm=xyz[start:b].mean(axis=0),
                    grasp_ms=held.sum() * v.ms,
                )
            )
        first = b
    return v.finish(
        points=measures,
        peak_indentation_mm=v["indent"].max(),
        peak_cap_N=v["cap_N"].max(),
        peak_handle_N=v["grip_N"].max(),
    )
