"""S01. Bilateral grip on the land between the actual filter windows."""

import numpy as np
from functools import lru_cache
from .core import HERE
from .grading import Evidence, blocks
import mujoco as mj
from .core import Fixture, source, install, table, apply_pose, rot


def slot(k):
    return int((4 - k) % 6 + 1)


class Wheel(Fixture):
    key = "S01"
    robot = "panda"

    def __init__(self, seed=0, start=None, steps=None, spring=True, **kw):
        self.seed = seed
        rng = np.random.default_rng(seed)
        self.start = int(start if start is not None else (rng.integers(-2, 4) if seed else 0))
        self.steps = int(
            steps if steps is not None else (rng.choice([-2, -1, 1, 2]) if seed else 1)
        )
        assert abs(self.steps) in (1, 2, 3)
        self.target = slot(self.start + self.steps)
        self.C = np.array([383.0, 28.0, 134.0])
        self.R = rot("z", -90)
        self.spring = spring
        self.layout = dict(
            seed=seed,
            center_mm=self.C.tolist(),
            R=self.R.tolist(),
            start=slot(self.start),
            target=self.target,
            spring=spring,
        )

    def assemble(self, root):
        w = table(root, self.key, ".52 .54 .55 1")
        x = source("S01/wheel.xml")
        if not self.spring:
            x.find(".//joint[@name='s01_push']").set("stiffness", "0")
        install(root, x)
        base = x.find("worldbody/body")
        base.set("pos", "0 0 0")
        apply_pose(base, self.C, self.R)
        w.append(base)
        from .furniture import beamline

        beamline(base)
        # wheel.xml already owns the shoe, bracket (including bearing), post and sleeve.
        # Re-adding guards here would double-count finger contacts at the stand.

    def initial(self, m, d):
        d.joint("s01_spin").qpos[0] = np.radians(self.start * 60.0)

    def bind(self, m, d, arms):
        super().bind(m, d, arms)
        self.rotor = m.body("s01_wheel").id
        self.slot = m.site("s01_window" + str(self.target)).id
        self.ref = m.site("s01_aperture").id
        self.ball = m.geom("s01_ball").id
        self.anchor = m.body("s01_anchor").id
        self.frame = np.array([m.geom(i).name.startswith("s01_frame") for i in range(m.ngeom)])
        self.glass = np.array([m.geom(i).name.startswith("s01_glass") for i in range(m.ngeom)])
        self.units = dict(
            angle="deg",
            stroke="mm",
            err="mm",
            held="bit",
            hand="1",
            glass="1",
            illegal="1",
            radial="mm",
            ball_N="N",
            ball_mm="mm",
            grip_N="N",
        )

    def read(self, m, d):
        Q = self.R.T @ d.xmat[self.rotor].reshape(3, 3)
        angle = np.degrees(np.arctan2(Q[0, 2], Q[0, 0]))
        offset = np.linalg.norm(d.site_xpos[self.slot] - d.site_xpos[self.ref]) * 1000
        travel = 1000 * (d.xpos[self.anchor, 2] - d.geom_xpos[self.ball, 2]) - 11.271
        hand = glass = held = illegal = 0
        normal = depth = grip = 0.0
        radial = 99.0
        for k, (a, b) in enumerate(d.contact.geom):
            if self.ball in (a, b):
                mj.mj_contactForce(m, d, k, self.force)
                normal += self.force[0]
                depth = max(depth, -d.contact.dist[k] * 1000)
                continue
            if self.hands[b]:
                a, b = b, a
            if not self.hands[a]:
                continue
            if self.glass[b]:
                glass = 1
            mj.mj_contactForce(m, d, k, self.force)
            if self.force[0] < 1.0e-6:
                continue
            hand = 1
            if not self.frame[b] or self.pads[a] == 0:
                illegal = 1
            else:
                held |= int(self.pads[a])
                grip += self.force[0]
                q = (d.contact.pos[k] - d.xpos[self.anchor]) @ self.R
                radial = min(radial, 1000 * np.hypot(q[0], q[2]))
        return dict(
            angle=angle,
            stroke=travel,
            err=offset,
            held=held,
            hand=hand,
            glass=glass,
            illegal=illegal,
            radial=radial,
            ball_N=normal,
            ball_mm=depth,
            grip_N=grip,
        )

    def status(self, m, d):
        q = self.read(m, d)
        return "angle %.3f stroke %.4f err %.4f held %d normal %.2f N" % (
            q["angle"],
            q["stroke"],
            q["err"],
            q["held"],
            q["grip_N"],
        )


def inspection_pose(arm, start, center):
    """Choose a wrist view without sweeping through the mounted head camera.

    The inspection frame is expressed in the instrument frame. Rotating the
    entire camera/TCP pose about the wheel keeps the wheel centre on the same
    pixel. The routine only uses the arm's own geometry and known wheel centre.
    """
    from engine.milli_robots.motion import ReachError

    anchor = np.array([0.275, -0.012, 0.109])
    axes = rot("y", -95) @ rot("z", 180)
    nominal = np.array([0.042, 0.543, 0.284, -2.964, -2.840, 1.11, 0.747])
    elevated = np.array([0.0, -0.20, 0.35, -2.8, -2.65, 2.67, 0.35])
    pivot = center * 0.001
    m = arm.m
    d = mj.MjData(m)
    fixed = np.array([m.geom(i).name.startswith("head_") for i in range(m.ngeom)])
    # Search camera elevations first, then use redundancy to move the elbow.
    views = [
        (0, 0, 0), (10, 45, -15), (4, 47, -15), (10, 42, -25),
        (5, 40, -20), (0, 45, -25), (15, 50, -15), (-5, 35, 0),
        (4, 40, -20), (0, 35, -15), (0, 40, -5), (5, 45, -10),
    ]
    def candidates():
        for offset in (0.0, 0.35, -0.35, 0.7, -0.7):
            for yaw, pitch, roll in views:
                seed = (elevated if pitch else nominal).copy()
                seed[0] += offset
                yield yaw, pitch, roll, 0.0, seed
        # At the inner reach limit, shorten the horizontal standoff and
        # approach from higher up to keep the lens clear of the wheel.
        raised = np.array([-0.14, -0.25, 0.4, -2.68, -2.72, 3.11, 0.4])
        for yaw, pitch, roll, closer in [(-5, 55, -5, 0.018), (4, 47, -24, 0.008)]:
            for seed in (raised, elevated):
                yield yaw, pitch, roll, closer, seed

    for yaw, pitch, roll, closer, seed in candidates():
        turn = rot("z", yaw) @ rot("y", pitch) @ rot("x", roll)
        pos = pivot + turn @ (anchor - pivot + [closer, 0, 0]) if pitch else anchor
        try:
            q = arm.solve(pos, turn @ axes if pitch else axes, seed)
        except ReachError:
            continue
        for t in np.linspace(0.0, 1.0, 143):
            d.qpos[arm.qpos] = arm.drives(start + t * (q - start), 0.054 - 0.014 * t)
            mj.mj_fwdPosition(m, d)
            if d.ncon and fixed[d.contact.geom].any():
                break
        else:
            return q
    raise ReachError("No unobstructed Panda inspection path past the head camera")


def drive(
    s,
    scene,
    r=52.0,
    g=3.75,
    back=True,
    half=False,
    yaw=180,
    segments=2,
    duration=2.0,
    ff=1.0,
    corr=0.25,
    pre=1.0,
):
    B = scene.R
    C = scene.C
    from .wheel_vision import decode
    from .core import ease

    start_q = s.q[0].copy()
    a = s.chains[0]
    inspection = inspection_pose(a, start_q, C)
    home = s.targets[0]
    session = getattr(s, "session", None)
    mounting = session.instruction.get("installation") if session else None
    shifted = bool(mounting and mounting["spatial"])

    def inspect(tag):
        head, _ = decode(*s.photo(label="head-" + tag), C, B)
        s.bias[0][:] = 0.0
        route = [(inspection, 40.0), (start_q, 54.0)]
        # With a relocated base the post-release posture can be on a
        # different IK branch from standby. Rejoin the checked path.
        if tag == "end" and shifted:
            route.insert(0, (start_q, 54.0))
        for dest, g in route:
            q0 = s.q[0].copy()
            g0 = s.gap[0]
            for u in np.arange(1, 143) / 142:
                f = ease(u)
                s.joints[0] = s.q[0] = q0 * (1.0 - f) + f * dest
                s.gap[0] = g0 + f * (g - g0)
                s.tick()
            s.wait(0.26)
            if g == 40.0:
                wrist, match = decode(*s.photo("wrist", "index-" + tag), C, B)
                if head != wrist:
                    raise RuntimeError("inconsistent camera observations")
                s.note("two-view-" + tag, slot=wrist, confidence=match.max(axis=0))
        s.targets[0] = home
        return wrist, match

    start, similarity = inspect("start")
    s.note("read-engraving", slot=start, similarity=similarity)
    n = (start - scene.target) % 6
    # The target alone does not select a sense for a half-turn. Only for that tie
    # use the direction specified by the public task instruction.
    if n > 3 or (n == 3 and scene.steps < 0):
        n -= 6
    if not n:
        raise RuntimeError("already on target")
    sign = np.sign(n)

    def pose(theta, radius):
        A = B @ rot("y", theta)
        return C + radius * A[:, 2], A @ rot("z", yaw)

    a0 = -sign * 30.0
    s.move([310, -138, 211], 0.66, R=B @ rot("z", yaw), gap=31)
    s.move(C + [0, 0, 105], seconds=0.92, name="over")
    for k in range(abs(n)):
        p, R = pose(a0, 86.0)
        s.move(p, 0.55, R, gap=23, name="align")
        for j in range(segments):
            t0 = a0 + sign * 60.0 * j / segments
            t1 = a0 + sign * 60.0 * (j + 1) / segments
            p, R = pose(t0, r)
            s.move(p, 0.4, R, gap=14)
            s.settle(0.18, name="rim")
            s.pinch(6.49, 0.25)
            s.pinch(6.24, 0.18)
            s.pinch(g, 0.14, name="pinch")
            s.require_grip(5.8, 6.65)
            s.track(
                duration,
                lambda t: pose(t0 + (t1 - t0) * t, r),
                name="turn",
                ff=ff,
                corr=corr,
                pre=pre,
            )
            s.wait(0.22, "index")
            s.pinch(18, 0.22, name="unclamp")
            p, R = pose(t1, 83.0)
            s.move(p, 0.38, R)
            s.wait(0.20, "free")
            if half:
                break
        if half:
            break
        s.move(C + [0, 0, 110], 0.58, R=B @ rot("z", yaw), name="withdraw")
    if back and not half:
        if shifted:
            # Follow the unobstructed approach corridor in reverse. The old
            # absolute side waypoint can put the elbow into the camera mast.
            s.move([310, -138, 211], 1.04, gap=31)
            s.move(home[0], 0.78, R=home[1], gap=54, name="return")
        else:
            s.move([310, -143, 224], 1.04, gap=29)
            s.move([272, -167, 170], 0.78, R=np.eye(3), gap=45, name="return")
    s.wait(0.48, "clear")
    if back and not half:
        end, similarity = inspect("end")
        s.note("verify-engraving", slot=end, similarity=similarity)
        if end != scene.target:
            raise RuntimeError("wrong slot after release")


def projected_clearance(tris, center):
    p = tris[:, :, [0, 2]] - np.asarray(center)
    seg = np.roll(p, -1, axis=1) - p
    cross = p[:, :, 0] * seg[:, :, 1] - p[:, :, 1] * seg[:, :, 0]
    interior = (np.all(cross >= 0, axis=1) | np.all(cross <= 0, axis=1)) & (
        abs(cross.sum(1)) > 1.0e-8
    )
    if np.any(interior):
        return 0.0
    t = -(p * seg).sum(-1) / np.maximum((seg * seg).sum(-1), 1.0e-15)
    return float(np.min(np.linalg.norm(p + np.clip(t, 0, 1)[:, :, None] * seg, axis=2)))


@lru_cache(None)
def clearances():
    # Use the STEP facets (not a fitted circular surrogate) for the test cylinder.
    import trimesh

    meshes = [
        trimesh.load(HERE / "S01" / "meshes" / f"{k:02}.stl", process=False).triangles
        for k in range(12)
    ]
    axis = np.array([-44.0598220825195, 0.0, -25.4000005722046])
    fixed = min(projected_clearance(meshes[k], axis[[0, 2]]) for k in (0, 1, 2, 4, 5))
    result = []
    for n in range(6):
        c = (rot("y", -60 * n) @ axis)[[0, 2]]
        dynamic = min(projected_clearance(meshes[k], c) for k in (3, 6, 7, 8, 9, 10, 11))
        result.append(min(dynamic, fixed - 1.35))
    return np.array(result)


def score(trace, scene):
    v = Evidence(trace, scene.units)
    angle = np.degrees(np.unwrap(np.radians(v["angle"])))
    q = angle - angle[0]
    initial = round(angle[0] / 60.0)
    delta = (initial + scene.steps) * 60
    v.require(slot(initial) == slot(scene.start) and slot(initial) != scene.target, "start_phase")
    err = np.abs(angle - delta)
    v.require(np.max(v["glass"]) == 0, "touched_filter")
    v.require(np.max(v["illegal"]) == 0, "hand_outside_rim")
    v.require(np.min(v["radial"]) >= 40.0, "near_hub")
    v.require(np.max(v["ball_mm"]) <= 0.08 and np.max(v["ball_N"]) < 12.0, "plunger_overload")
    v.require(np.max(v["grip_N"]) < 24.0, "overgrip")
    v.require(np.all((v["stroke"] >= -0.38) & (v["stroke"] <= 1.35)), "travel_range")
    detents = []
    s = v["stroke"]
    grip = (v["held"] == 3) & (v["grip_N"] > 0.15)
    v.require(np.all(grip[s >= 0.60]), "unilateral_shoulder")
    direction = 1 if scene.steps > 0 else -1
    start = 0
    for k in range(1, abs(scene.steps) * 2 + 1):
        goal = 30.0 * k
        mid = (v["ball_N"] > 0) & (s >= 0.60) & (abs(direction * q - (goal - 15)) < 13) & grip
        seat = (
            (s <= 0.114) & (abs(direction * q - goal) < 0.5) & (v["ball_N"] > 0) & (v["hand"] == 0)
        )
        high = blocks(mid[start:], v.steps(20))
        if not v.require(bool(high), "no_loaded_shoulder"):
            break
        peak = start + high[0][0]
        low = blocks(seat[peak:], v.steps(70))
        if not v.require(bool(low), "no_free_return"):
            break
        k0 = low[0][0] + peak
        k1 = low[0][1] + peak
        tot = np.abs(np.diff(angle[start : k0 + 1]))
        paired = tot[grip[start:k0]].sum()
        v.require(paired > 26.0, "unsupported_rotation")
        detents.append(
            dict(
                shoulder=peak,
                release=k0,
                end=k1,
                deg=angle[k1 - 1],
                lift_mm=s[peak:k0].max(),
                seated_mm=s[k1 - 1],
                return_fraction=(0.69 - s[k1 - 1]) / 0.64,
                driven_deg=paired,
            )
        )
        start = k1 - 1
    v.require(len(detents) == 2 * abs(scene.steps), "missing_detents")
    # Distance to the projected union is 1-Lipschitz. Conservatively subtract
    # the entire displacement of the fixed-axis centre in the rotating frame.
    nom = clearances()[(initial + scene.steps) % 6]
    clear = nom - 2 * 50.87 * abs(np.sin(np.radians(err) * 0.5))
    ready = (
        (err <= 0.5)
        & (v["err"] <= 0.30)
        & (s <= 0.114)
        & (v["ball_N"] > 0.05)
        & (v["hand"] == 0)
        & (clear >= 11.0)
    )
    passed, duration = v.terminal(ready, 300)
    v.require(passed, "phase_light_or_latch")
    return v.finish(
        returns=detents,
        angle_deg=angle[-1],
        angle_error_deg=err[-1],
        offset_mm=v["err"][-1],
        free_ms=duration,
        stroke_mm=s[-1],
        peak_plunger_mm=np.max(v["ball_mm"]),
        peak_N=v["ball_N"].max(),
        min_optical_radius_mm=clear[-601:].min(),
        grip_radial_mm=v["radial"].min(),
    )
