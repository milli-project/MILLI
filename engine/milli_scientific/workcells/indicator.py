"""S11. Guided reference block, spring-loaded spindle and freely turning bezel."""

import numpy as np
import mujoco as mj
from .core import Fixture, source, install, table, apply_pose, rot, IDENTITY, add, mm
from engine.milli_scientific.monitor import Contact, Surface


def _contact_profiles(base):
    # Keep the angular valleys open. Each visible ridge transmits its own finger load.
    bezel = base.find(".//body[@name='s11_bezel']")
    template = bezel.find("geom[@name='s11_rim_hit0']")
    attributes = {
        key: template.get(key)
        for key in ("contype", "conaffinity", "friction", "condim", "solref", "solimp")
    }
    for geom in bezel.findall("geom"):
        name = geom.get("name", "")
        if name.startswith("s11_knurl"):
            geom.attrib.update(attributes)
        elif name.startswith("s11_rim_hit"):
            # Inscribe each strip inside the 28.26 mm root radius.
            point = np.fromstring(geom.get("pos"), sep=" ") * 1000
            point[[0, 2]] *= 26.46 / np.linalg.norm(point[[0, 2]])
            geom.attrib.update(pos=mm(point), size=mm([1.388, 3.45, 1.76]))

    # The guard uses the same convex frustum as the visible probe.
    cone = base.find(".//geom[@name='s11_cone_hit']")
    cone.attrib.pop("size")
    cone.attrib.update(type="mesh", mesh="s11_cone", pos="0 0 0")


class Indicator(Fixture):
    key = "S11"
    robot = "dual_piper"
    contacts = (
        Contact("s11_ball", "s11_block", 0.01, 1.4),
        Contact("s11_cone_hit", "s11_block", 0, 0, True),
        Contact("s11_spindle_hit", "s11_block", 0, 0, True),
        Contact("s11_socket_hit", "s11_block", 0, 0, True),
        Contact("s11_ball", "s11_granite_hit", 0, 0, True),
    )
    surfaces = (Surface("s11_block_view", "s11_granite_hit", 0.02),)

    def __init__(
        self,
        seed=0,
        x=350.0,
        y=26.0,
        yaw=-90.0,
        z=16.0,
        tall=False,
        phase=None,
        shoe=0.0012,
        beta=1.0,
        nose=0.0045,
        imp=0.996,
        **kw,
    ):
        self.seed = seed
        self.C = np.array([x, y, z])
        self.R = rot("z", yaw)
        self.dial = self.C + [0, 0, 74.35]
        self.tall = tall
        self.shoe, self.beta, self.nose_lag, self.imp = shoe, beta, nose, imp
        self.phase = (
            float(np.random.default_rng(seed).uniform(-12.0, 12.0) if seed else 0.0)
            if phase is None
            else float(phase)
        )
        self.layout = dict(
            seed=seed,
            shoe=shoe,
            beta=beta,
            nose=nose,
            imp=imp,
            origin_mm=self.C.tolist(),
            R=self.R.tolist(),
            phase=self.phase,
            tall=tall,
        )

    def assemble(self, root):
        w = table(root, self.key)
        x = source("S11/s11_tall.xml" if self.tall else "S11/s11.xml")
        install(root, x)
        base = x.find("worldbody/body[@name='s11_base']")
        for parent in list(base.iter()):
            for item in list(parent):
                if item.tag in ("camera", "light"):
                    parent.remove(item)
        _contact_profiles(base)
        apply_pose(base, self.C, self.R)
        w.append(base)
        from .furniture import solid, disc, INK, BRIGHT, GREY

        # Guided laboratory feed slide. Its nose starts .5 mm behind the free
        # face of the gauge block. No weld, joint or controller ties the two.
        fixed = add(base, "body", name="s11_slide_base")
        solid(fixed, "s11_rail_base", [157, 0, -8], [106, 47, 16], GREY)
        for side in [-1, 1]:
            solid(fixed, "s11_side" + str(side), [154, side * 11, 2.4], [110, 4, 4.8], INK)
            solid(
                fixed, "s11_side_cap" + str(side), [154, side * 10.1, 5.85], [110, 5.8, 2.1], BRIGHT
            )
            for a in [112, 195]:
                disc(
                    fixed, f"s11_screw_{side}_{a}", [a, side * 18, 0.32], 2.56, 0.64, INK, IDENTITY
                )
        feed = add(base, "body", name="s11_feed", pos=mm([175, 0, 0]))
        add(
            feed,
            "joint",
            name="s11_feed_x",
            type="slide",
            axis="1 0 0",
            range="-.050 .004",
            damping="1.1",
            frictionloss=".12",
        )
        add(
            feed,
            "inertial",
            pos=mm([-29, 0, 8]),
            mass=".067",
            diaginertia=".0000042 .000091 .000092",
        )
        for name, q, d, color in [
            ("nose", [-105, 0, 5.5], [6, 9, 5], INK),
            ("strip", [-58, 0, 5.5], [88, 9, 4.5], BRIGHT),
            ("sled", [0, 0, 2.5], [28, 16, 4.5], GREY),
            ("neck", [0, 0, 6.35], [23, 13, 3.2], GREY),
            ("tab", [0, 0, 18], [18, 14, 20], INK),
        ]:
            geom = solid(feed, "s11_feed_" + name, q, d, color)
            geom.attrib.update(
                contype="128",
                conaffinity="50",
                solref=".0012 1",
                solimp=".95 .997 .00008",
                friction=".35 .0001 .00001",
            )

        # The stage has only two translations. Use exactly its two planar
        # bearing patches for table and nose contacts. The parent gauge mesh
        # still covers the top bevels. Masks prevent double force paths.
        sample = base.find(".//body[@name='s11_sample']")
        granite = base.find(".//geom[@name='s11_granite_hit']")
        granite.attrib.update(contype="4096", conaffinity="8244")
        feed.find("geom[@name='s11_feed_nose']").attrib.update(conaffinity="16432")
        h = 11.0 if self.tall else 10.0
        for name, pt, sz, bit, against in (
            ("bottom", [0, 0, -0.5 * h + 0.1], [34.84, 11.84, 0.2], 8192, 4096),
            ("end", [17.4, 0, -0.15], [0.2, 12.0, h - 0.46], 16384, 128),
        ):
            q = solid(sample, "s11_" + name + "_patch", pt, sz, "0 0 0 0")
            q.attrib.update(contype=str(bit), conaffinity=str(against), group="3", mass="0")
        # The rail constrains rotation. Apply the sliding pair's Coulomb loss
        # on its sole horizontal DOF, avoiding artificial vertical feedback.
        sample.find("joint[@name='s11_insert']").attrib.update(
            frictionloss=".055", solreffriction=".001 1"
        )
        # Pair-specific compliance of the sliding foot and acetal nose.
        # These are separate from the steel probe's metrology contact.
        from .core import group

        for key, tc in (("s11_granite_hit", self.shoe), ("s11_feed_nose", self.nose_lag)):
            add(
                group(root, "contact"),
                "pair",
                geom1="s11_bottom_patch" if "granite" in key else "s11_end_patch",
                geom2=key,
                condim=1,
                solref=f"{tc} {self.beta}",
                solimp=f"{self.imp} .999 .00004",
                friction=".17 .17 .00002 .000005 .000005",
            )

    def initial(self, m, d):
        d.joint("s11_zero").qpos[:] = np.radians(self.phase)

    def bind(self, m, d, arms):
        super().bind(m, d, arms)
        self.carr = m.body("s11_carriage").id
        self.sample = m.body("s11_sample").id
        self.rim = m.body("s11_bezel").id
        self.main = m.body("s11_main").id
        self.tally = m.body("s11_turns").id
        self.handle = m.geom("s11_pull_hit").id
        self.tab = m.geom("s11_feed_tab").id
        self.nose = m.geom("s11_feed_nose").id
        self.carrier = m.body("s11_feed").id
        self.block = m.geom("s11_block").id
        self.base_face = m.geom("s11_bottom_patch").id
        self.end_face = m.geom("s11_end_patch").id
        self.ball = m.geom("s11_ball").id
        self.table = m.geom("s11_granite_hit").id
        self.units = dict(
            feed="mm",
            end_N="N",
            end_mm="mm",
            stroke="mm",
            x="mm",
            top="mm",
            face="1",
            ball_N="N",
            depth="mm",
            support="N",
            rim="deg",
            angle="deg",
            turns="deg",
            error="deg",
            lift="bit",
            push="bit",
            adjust="bit",
            wrong="1",
            hands="bit",
            load="N",
            separation="mm",
            bed_mm="mm",
        )

    def read(self, m, d):
        tip = (d.geom_xpos[self.ball, 2] - self.C[2] * 0.001) * 1000.0 - 1.5
        height = 11.0 if self.tall else 10.0
        p = self.R.T @ (1000 * d.xpos[self.sample] - self.C)
        top = p[2] + 0.5 * height

        def position(b):
            a = self.R.T @ d.xmat[b].reshape(3, 3)
            return np.degrees(np.arctan2(a[0, 2], a[0, 0]))

        r = position(self.rim)
        a = position(self.main)
        t = position(self.tally)
        feed = (self.R.T @ (1000 * d.xpos[self.carrier] - self.C))[0]
        end = penetration = 0.0
        hands = lift = push = adjust = wrong = 0
        normal = depth = load = support = bed = face = 0.0
        for k, (i, j) in enumerate(d.contact.geom):
            mj.mj_contactForce(m, d, k, self.force)
            f = self.force[0]
            if i == self.ball and j == self.block or i == self.block and j == self.ball:
                normal += f
                face = max(face, abs(d.contact.frame[k, 2]))
                depth = max(depth, -1000 * d.contact.dist[k])
            if i == self.table and j == self.base_face or i == self.base_face and j == self.table:
                support += f
                bed = max(bed, -1000 * d.contact.dist[k])
            if i == self.nose and j == self.end_face or i == self.end_face and j == self.nose:
                end += f
                penetration = max(penetration, -1000 * d.contact.dist[k])
            if f < 1.0e-6:
                continue
            if self.hands[j]:
                i, j = j, i
            if not self.hands[i]:
                continue
            bit = int(self.pads[i])
            hands |= bit
            load += f
            if j == self.handle and bit in (1, 2):
                lift |= bit
            elif j == self.tab and bit in (4, 8):
                push |= bit
            elif self.body[j] == self.rim and bit in (4, 8):
                adjust |= bit
            else:
                wrong = 1
        return dict(
            feed=feed,
            end_N=end,
            end_mm=penetration,
            stroke=tip - 9.15,
            x=p[0],
            top=top,
            face=face,
            ball_N=normal,
            depth=depth,
            support=support,
            rim=r,
            angle=a,
            turns=t,
            error=(a - r + 180) % 360 - 180,
            lift=lift,
            push=push,
            adjust=adjust,
            wrong=wrong,
            hands=hands,
            load=load,
            separation=tip - top,
            bed_mm=bed,
        )

    def status(self, m, d):
        v = self.read(m, d)
        return (
            "feed %.3f N %.3f " % (v["feed"], v["end_N"])
        ) + "s %.4f x %.3f f %.3f dial %.2f phi %.2f err %.2f hands=%d wrong=%d" % (
            v["stroke"],
            v["x"],
            v["ball_N"],
            v["angle"],
            v["rim"],
            v["error"],
            v["hands"],
            v["wrong"],
        )


def reachable(trial):
    """Preflight the two-arm route to the dial; never advance the instrument."""
    from copy import copy
    from engine.milli_robots.motion import ReachError

    m, d, scene = trial.m, copy(trial.d), trial.scene
    left, right = trial.arms

    def clear(q, gap):
        d.qpos[right.qpos] = right.drives(q, gap * 0.001)
        mj.mj_fwdPosition(m, d)
        return not scene.hands[d.contact.geom].any()

    def wrist(theta, depth, q):
        p = scene.dial + scene.R @ [0., -depth, 0.]
        R = scene.R @ rot("y", theta) @ rot("x", 60.) @ rot("z", 90.)
        return right.solve(0.001 * p, R, q)

    try:
        park = left.solve(np.array([.335, .185, .145]), IDENTITY, left.read(d)[:-1])
        d.qpos[left.qpos] = left.drives(park, .047)
        entry = right.solve(np.array([.355, -.188, .144]), IDENTITY, right.read(d)[:-1])
        read = wrist(0., 65., entry)
        for f in np.linspace(0., 1., 30):
            q = entry + (read - entry) * f + 4 * f * (1 - f) * np.array([0, .125, .125, 0, 0, 0])
            if not clear(q, 47. + 20. * f):
                return False
        # Both signs of a full 25-degree regrasp must admit a release
        # before the angle is known. The fingers are open throughout this check.
        for theta in (-14., 11.):
            q = read
            for distance in (53., 36., 19.):
                q = wrist(theta, distance, q)
                if not clear(q, 67.):
                    return False
    except ReachError:
        return False
    return True


def drive(
    s,
    scene,
    *,
    tilt=-7.0,
    stop=1.10,
    h=42.0,
    rise=3.0,
    gap=63.0,
    fuel=7.55,
    part=3,
    approach=1.09,
    landing=0.94,
    speed=1.4,
    second=0.84,
    angle_limit=25.0,
    angle_tilt=60.0,
    tolerance=0.65,
    bow=0.125,
):
    C = scene.C
    D = scene.dial
    B = scene.R
    mount = rot("y", tilt)

    def lift(repeat=False):
        s.bias[0][:] = 0.0
        z0 = 0.85 if repeat else 0.0
        s.move(D + [0.0, 0, 72.0], 0.94, mount, 21.0, i=0, name="top")
        s.move(D + [0, 0, h + z0], 0.42, gap=12.8, i=0)
        s.settle(0.28, 0, "knob")
        s.pinch(9.34, 0.16, 0)
        s.pinch(8.99, 0.18, 0)
        s.pinch(fuel, 0.14, 0, "knob-pinch")
        s.require_grip(8.95, 9.30, 0)
        s.move(D + [0, 0, h + rise], 0.42, i=0)
        s.settle(0.22, 0, "lift")

    def lower(repeat=False):
        release = second if repeat else landing
        guard = 0.995 if repeat else approach
        s.move(D + [0, 0, h + guard], 0.52, i=0)
        s.settle(0.24, 0)
        s.move(D + [0, 0, h + release], speed, i=0, name="lower")
        s.pinch(9.035, 0.32, 0)
        s.pinch(15.0, 0.26, 0, "second-reading" if repeat else "first-reading")
        s.move(D + [0, 0, 70.0], 0.52, gap=24, i=0)
        s.move([335, 185, 145], 0.92, R=IDENTITY, gap=47, i=0, name="left-clear")
        s.wait(0.20, "seated")

    def insert():
        def at(x, z):
            return C + B @ [x + 125.5, 0, z]

        R = B
        s.move(at(49.5, 82.0), 0.84, R, 28.0, i=1, name="feed-approach")
        s.move(at(49.5, 17.0), 0.54, gap=17.0, i=1)
        s.settle(0.26, 1, "feed-ready")
        s.pinch(14.2, 0.16, 1)
        s.pinch(13.95, 0.16, 1)
        s.pinch(12.0, 0.14, 1, "feed-pinch")
        s.require_grip(13.8, 14.2, 1)
        s.move(at(48.2, 17.0), 0.38, i=1, name="at-block")
        s.move(at(stop, 17.0), 1.28, i=1, name="inserted")
        s.wait(0.22, "inserted-relax")
        s.move(at(stop + 6.0, 17.0), 0.42, i=1, name="retract")
        s.pinch(22.0, 0.22, 1)
        s.move(at(stop + 6.0, 36.0), 0.44, i=1)
        s.move(at(58.0, 67.0), 0.56, i=1)
        s.move([355, -188, 144], 1.0, IDENTITY, 47, i=1, name="right-clear")

    lift()
    if part == 0:
        return
    insert()
    lower()

    if part == 1:
        return
    from .dial_vision import read_dial

    def pose(theta=0.0, depth=65.0):
        return D + B @ [0, -depth, 0], B @ rot("y", theta) @ rot("x", angle_tilt) @ rot("z", 90)

    entry = tuple(s.targets[1])
    entryq = s.q[1].copy()
    p, R = pose()
    readq = s.chains[1].solve(0.001 * p, R, entryq)
    s.bias[1][:] = 0.0

    def travel(to_front):
        # Bow the elbow path away from the glass. A straight line in joint
        # space would strike the free bezel before arriving at the read pose.
        q0 = s.q[1].copy()
        q1 = readq if to_front else entryq
        g = s.gap[1]
        for t in np.arange(1, 111) / 110:
            from .core import ease

            f = ease(t)
            path = q0 + (q1 - q0) * f + 4 * f * (1 - f) * np.array([0, bow, bow, 0, 0, 0])
            s.q[1] = s.joints[1] = path
            s.gap[1] = g + f * ((67 if to_front else 47) - g)
            s.tick()
        s.targets[1] = pose() if to_front else entry
        s.wait(0.24, "read-pose" if to_front else "withdraw")

    def read(tag):
        image, lens = s.photo("right_wrist", tag)
        result = read_dial(image, lens, D, B)
        s.note("needle-" + tag, **result)
        return result["offset_deg"]

    def goto(angle, depth, duration=0.54):
        q, M = pose(angle, depth)
        s.move(q, duration, M, 67.0, i=1)

    travel(True)
    for i in range(6):
        error = read(f"read{i}")
        if abs(error) <= tolerance:
            break
        delta = np.clip(error, -angle_limit, angle_limit)
        start = 11.0 if delta < 0 else -14.0
        s.note("angle-command", deg=delta)
        goto(start, 52.0)
        goto(start, 19.0)
        s.settle(0.22, 1, "aligned")
        s.pinch(57.25, 0.32, 1)
        s.pinch(56.85, 0.22, 1)
        s.pinch(55.25, 0.16, 1, "bezel-pinch")
        s.require_grip(56.45, 57.15, 1)
        s.track(
            max(1.0, abs(delta) * 0.062),
            lambda t: pose(start + delta * t, 19.0),
            1,
            "rotate",
            corr=0.35,
            pre=1.0,
        )
        s.wait(0.2, "bezel-stop")
        s.pinch(66.0, 0.36, 1, "unclamp")
        s.bias[1][:] = 0.0
        goto(start + delta, 53.0)
        goto(0.0, 65.0)
        s.wait(0.24, "second-look")
    else:
        raise RuntimeError("visual servo timeout")
    travel(False)
    if part == 2:
        return
    lift(True)
    lower(True)
    s.wait(0.36, "clear")
    travel(True)
    read("retest")
    travel(False)
    s.wait(0.48, "complete")


def score(trace, scene):
    from .grading import Evidence, blocks

    v = Evidence(trace, scene.units)
    free = v["hands"] == 0
    grip = v["lift"] == 3
    feed = v["push"] == 12
    rim = v["adjust"] == 12
    face = (
        (v["face"] > 0.999)
        & (np.abs(v["x"]) <= 17.12)
        & (v["ball_N"] > 0.30)
        & (v["support"] > 0.45)
    )
    front = (
        (v["stroke"] >= 0.5)
        & (v["stroke"] <= 1.5)
        & (np.abs(v["stroke"] - (v["top"] - 9.15)) <= 0.02)
    )
    front &= np.abs(v["turns"] + 36 * v["stroke"]) < 0.8
    seated = front & face & free
    zero = np.abs(v["error"]) <= 1.8
    v.require(v["wrong"].max() == 0, "instrument_or_arm_contact")
    v.require(np.max(v["ball_N"]) <= 1.4 and np.max(v["depth"]) <= 0.01, "probe_overload")
    v.require(np.max(v["bed_mm"]) <= 0.02, "inside_granite")
    v.require(np.max(v["end_mm"]) <= 0.05, "feed_interference")
    v.require(np.ptp(v["x"]) > 43 and v["x"][0] > 44, "no_transfer")
    moving = np.r_[False, np.abs(np.diff(v["x"])) > 0.001]
    bilateral = grip & feed & (v["end_N"] > 0.001)
    total = np.abs(np.diff(v["x"]))
    driven = total[bilateral[:-1]].sum()
    v.require(driven > 43 and np.sum(bilateral) > v.steps(500), "unsupported_feed")
    v.require(np.all(grip[moving]) and np.all(v["separation"][moving] >= 0.5), "feed_before_lift")
    v.require(np.all(v["face"][v["ball_N"] > 0.005] > 0.999), "bevel_contact")
    v.require(not (v["end_N"][-1] > 0.0001), "pusher_not_withdrawn")
    landings = blocks(face, v.steps(120))
    v.require(len(landings) == 2, "two_seatings")
    v.require(np.any(rim), "bezel_not_grasped")
    ok, duration = v.terminal(seated & zero, 300)
    v.require(ok, "repeat_or_zero")
    v.require(abs(v["error"][0]) < 180.0, "scale")
    events = {}
    if len(landings) >= 2:
        (a, b), (c, d) = landings[:2]
        turns = np.flatnonzero(v["adjust"] > 0)
        v.require(len(turns) > 0 and turns[0] > a and turns[-1] < b, "adjustment_out_of_order")
        if len(turns):
            initial = np.flatnonzero(seated[: turns[0]])
            v.require(
                len(initial) >= v.steps(120) and abs(v["error"][initial[-1]]) > 1.8, "first_read"
            )
        first = blocks((seated & zero)[a:b], v.steps(300))
        gap = np.flatnonzero(grip[b:c] & (v["separation"][b:c] >= 0.5))
        v.require(len(gap) > v.steps(100), "no_relift")
        v.require(np.all(v["adjust"][b:] == 0) and np.ptp(v["rim"][b:]) < 0.2, "retouched_bezel")
        v.require(np.max(np.abs(v["x"][a:] - v["x"][a])) < 0.10, "sample_drift")
        v.require(len(first) > 0, "missing_zero")
        v.require(np.max(v["stroke"][a:b][v["lift"][a:b] == 0], initial=-1) <= 1.50, "preload")
        events.update(
            first_contact=a,
            second_contact=c,
            clearance_mm=v["separation"][b:c].max(initial=0.0),
            first_break=b,
            final_error_deg=abs(v["error"][-1]),
            reading_mm=v["stroke"][-1],
            loads_N=[np.median(v["ball_N"][a:b]), np.median(v["ball_N"][c:d])],
        )
        if first:
            h, k = first[-1]
            first_read = np.median(v["stroke"][a + h : a + k])
            second = np.median(v["stroke"][-601:])
            v.require(abs(first_read - second) <= 0.01 + 1.0e-12, "repeatability")
            events.update(
                zero_hold_ms=(k - h) * 0.5,
                first_zero=a + h,
                first_mm=first_read,
                repeat_mm=second,
                repeat_error_mm=abs(first_read - second),
            )
    return v.finish(
        peak_N=v["ball_N"].max(),
        peak_overlap_mm=v["depth"].max(),
        peak_slide_N=v["end_N"].max(),
        driven_mm=driven,
        final_x_mm=v["x"][-1],
        hold_ms=duration,
        **events,
    )
