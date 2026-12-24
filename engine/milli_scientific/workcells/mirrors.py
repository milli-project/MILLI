"""S05. Two independent 45-degree UC2 mirror mounts, passive M3 adjustments."""

import numpy as np
import mujoco as mj
from .core import add, Fixture, source, install, table, rot, mm, quat, IDENTITY, HANDS, FIXED, PART
from .furniture import disc, post, INK, PINE, GLASS

NAMES = ("datum", "yaw", "pitch")
AXES = ("yaw", "pitch")
SCREWS = ("A/yaw", "A/pitch", "B/yaw", "B/pitch")
LEAD = 0.50  # mm / turn
PITCH = LEAD / (2 * np.pi)  # mm / rad
# The four axial vertices of each cross section in S05/meshes/lead.stl (mm).
THREAD_PROFILE = ((1.374, 0.0), (1.494, 0.114), (1.494, 0.186), (1.374, 0.300))
THREAD_START = 9.43
THREAD_TURNS = 12
THREAD_SEGMENTS = 36
LOC = dict(
    datum=np.array([15.0, 28.15, 8.5]),
    yaw=np.array([-15.0, 28.15, 8.5]),
    pitch=np.array([15.0, 28.15, -11.5]),
)
BASIS = (rot("z", 135), rot("z", 45))
PORTS = np.array([86.0, 300.0, 380.0])
X = rot("y", 90)


def optical_hardware(w, c):
    # Plates and bores are real geometry; each iris has a free inscribed diameter of 3 mm.
    origin = c[1]
    end = origin + [PORTS[-1] + 1.0, 0, 0]
    disc(w, "s05_target", end, 8.5, 2.0, PINE, X)
    disc(w, "s05_receiver", end + [13, 0, 0], 16.0, 24.0, INK, X)
    post(w, "target_post", end[0] + 13.0, end[1], end[2] - 16.0)
    src = c[0] + [253.0, 0, 0]
    disc(w, "s05_source", src, 15.0, 76.0, INK, X)
    disc(w, "s05_emitter", src + [-39, 0, 0], 7.0, 2.0, GLASS, X)
    post(w, "source_post", src[0], src[1], src[2] - 15.0)


def exposed_threads(x, base):
    """Keep the flanks open between turns. One convex hull of lead.stl fills the grooves."""
    pitch_step = LEAD / THREAD_SEGMENTS
    step = 360 / THREAD_SEGMENTS
    vertices = [
        rot("y", step * j) @ [radius, offset + pitch_step * j, 0.0]
        for j in (0, 1)
        for radius, offset in THREAD_PROFILE
    ]
    add(x.find("asset"), "mesh", name="crest", vertex=mm(np.ravel(vertices)))
    rotations = [quat(rot("y", step * j)) for j in range(THREAD_SEGMENTS)]
    # Only the outside surface interacts with hands. Internal engagement is
    # represented separately by screw_law and the passive turning resistance.
    for key in NAMES:
        body = base.find(f"./body[@name='screw_{key}']")
        for j in range(THREAD_SEGMENTS * THREAD_TURNS):
            add(
                body,
                "geom",
                name=f"crest_{key}/{j:03d}",
                type="mesh",
                mesh="crest",
                pos=mm([0, THREAD_START + j * pitch_step, 0]),
                quat=rotations[j % THREAD_SEGMENTS],
                density=0,
                group=3,
                rgba="0 0 0 0",
                contype=FIXED,
                conaffinity=HANDS,
            )


def add_mount(root, index, center, resistance):
    w = root.find("worldbody")
    letter = "AB"[index]
    prefix = letter + "/"
    B = BASIS[index]
    x = source("S05/S05.xml")
    base = x.find("worldbody/body[@name='uc2_base']")
    exposed_threads(x, base)
    for asset in x.find("asset"):
        asset.set("name", "uc2/" + asset.get("name"))
    for g in x.findall(".//worldbody//geom"):
        for a in ("material", "mesh"):
            if a in g.attrib:
                g.set(a, "uc2/" + g.get(a))
    base.attrib.pop("euler")
    # The front-face datum is [3,0,20.5] mm in the supplied local coordinate system.
    pos = center - B @ [3.0, 0, 20.5]
    base.attrib.update(pos=mm(pos), quat=quat(B))
    for parent in list(base.iter()):
        for obj in list(parent):
            if obj.tag in ("camera", "light"):
                parent.remove(obj)
    for obj in base.iter():
        name = obj.get("name", "")
        if obj.tag == "geom":
            obj.attrib.update({**x.find("default/geom").attrib, **obj.attrib})
            if name.startswith("ball_"):
                obj.attrib.update(contype="1024", conaffinity="2048")
            elif name.startswith("tip_"):
                obj.attrib.update(contype="2048", conaffinity="1024")
            elif name.startswith("grip_"):
                obj.attrib.update(contype=str(PART), conaffinity=str(HANDS))
            elif name in ("stand", "foot", "plate", "substrate", "reflector") or name.startswith(
                "shank_"
            ):
                obj.attrib.update(contype=str(FIXED), conaffinity=str(HANDS))
        if obj.tag == "site":
            obj.attrib.update({**x.find("default/site").attrib, **obj.attrib})
        if obj.tag == "joint" and name.startswith("turn_"):
            # Passive prevailing torque and M3 screw inertia. No hidden position control.
            obj.attrib.update(
                frictionloss=str(resistance[0]),
                damping=str(resistance[1]),
                solreffriction=".001 1",
                solimpfriction=".9999 .9999 .00001",
                armature=str(resistance[2]),
            )
        if name:
            obj.set("name", prefix + name)
    for section in ("equality", "tendon"):
        for node in x.find(section).iter():
            for key in ("name", "tendon1", "joint", "site"):
                if key in node.attrib:
                    node.set(key, prefix + node.get(key))
    install(root, x, ("equality", "tendon") if index else ("asset", "equality", "tendon"))
    w.append(base)
    # Open cage plate on a 1/2-inch optical post and a split pedestal.
    y = pos[1]
    u = pos[0]
    z = pos[2]
    disc(w, prefix + "mounting_plate", [u, y, z - 3.0], 24.9, 6.0, INK, IDENTITY)
    post(w, letter + "_bench", u, y, z - 6.0)


class Mirrors(Fixture):
    key = "S05"
    robot = "panda"
    settle_seconds = 0.30

    def __init__(
        self,
        seed=0,
        x=385.0,
        cy=0.0,
        dist=200.0,
        height=152.0,
        error=None,
        misalign=0.0,
        resistance=(0.00025, 0.0003, 0.000001),
        **kw,
    ):
        self.seed = seed
        self.centers = np.array([[x, cy - dist * 0.5, height], [x, cy + dist * 0.5, height]])
        rng = np.random.default_rng(seed)
        self.setting = np.array(
            error if error is not None else [21.0, -12.0, 24.0, -15.0], dtype=float
        )
        if seed and error is None:
            self.setting = rng.choice([-1.0, 1.0], 4) * rng.uniform(
                [19.0, 12.0, 22.0, 12.0], [24.0, 17.0, 28.0, 17.0]
            )
        self.misalign = misalign
        self.resistance = resistance
        self.layout = dict(
            seed=seed,
            resistance=resistance,
            centers_mm=self.centers.tolist(),
            mount_q_deg=self.setting.tolist(),
            ports_mm=PORTS.tolist(),
            misalign=misalign,
        )

    def assemble(self, root):
        w = table(root, self.key, ".39 .41 .42 1")
        for i, c in enumerate(self.centers):
            add_mount(root, i, c, self.resistance)
        optical_hardware(w, self.centers)
        from .gates import aperture

        aperture(root, self.centers, PORTS)

    def initial(self, m, d):
        # The six magnetic supports settle by contact before the episode starts.
        for i, letter in enumerate("AB"):
            a, b = np.radians(self.setting[2 * i : 2 * i + 2])
            for k, t in zip(("yaw", "pitch"), (a, b)):
                d.joint(letter + "/turn_" + k).qpos[:] = t
                d.joint(letter + "/travel_" + k).qpos[:] = t * PITCH * 0.001
            d.joint(letter + "/float").qpos[:] = (0.5 * a + 0.425 * b) * PITCH * 0.001
            d.joint(letter + "/tilt_z").qpos[:] = -a * PITCH / 30.0
            d.joint(letter + "/tilt_x").qpos[:] = b * PITCH / 20.0

    def bind(self, m, d, arms):
        super().bind(m, d, arms)
        from .gates import bind

        bind(self, m, d)
        self.surfaces_id = [m.site(k + "/mirror_front").id for k in "AB"]
        self.reflector = [m.geom(k + "/reflector").id for k in "AB"]
        self.target = m.geom("s05_target").id
        self.source = self.centers[0] * 0.001 + np.array([0.21, 0.001 * self.misalign, 0.0])
        self.direction = np.array([-1.0, 0.0, 0.0])
        self.ray_groups = np.array([1, 1, 1, 0, 0, 0], np.uint8)
        self.hit = np.full(1, -1, np.int32)
        self.normal = np.empty(3)
        self.grips = {}
        self.sids = []
        self.contacts_id = {}
        self.all_names = []
        for i, letter in enumerate("AB"):
            for mode in NAMES:
                key = letter + "/" + mode

                def idof(tag):
                    return m.geom(letter + "/" + tag + "_" + mode).id

                self.all_names.append(key)
                if mode != "datum":
                    self.grips[idof("grip")] = SCREWS.index(key)
                self.contacts_id[tuple(sorted((idof("tip"), idof("ball"))))] = len(self.sids)
                self.sids.append(
                    (
                        m.site(letter + "/seat_" + mode).id,
                        m.site(letter + "/ball_center_" + mode).id,
                    )
                )
        self.axes = np.repeat(np.array([A[:, 1] for A in BASIS]), 3, axis=0)
        self.sids = np.array(self.sids)
        self.jindices = np.array(
            [m.joint(key[0] + "/turn_" + key[2:]).qposadr[0] for key in self.all_names]
        )
        self.tindices = np.array(
            [m.joint(key[0] + "/travel_" + key[2:]).qposadr[0] for key in self.all_names]
        )
        self.units = dict(
            near_card="deg",
            far_card="deg",
            captured="1",
            near_y="mm",
            near_z="mm",
            far_y="mm",
            far_z="mm",
            terminal="mm",
            order="1",
            edge="mm",
            end="1",
            hand="bit",
            wrong="1",
            grip_N="N",
        )
        self.units.update({k + "_held": "bit" for k in SCREWS})
        for k in self.all_names:
            self.units.update(
                {k + "_gap": "um", k + "_support": "N", k + "_angle": "deg", k + "_travel": "mm"}
            )

    def optics(self, m, d):
        # The first visible geometric hit must be the deposited coating.
        self.hit[0] = -1
        start = self.source
        beam = self.direction
        clearance = 15.0
        missing = np.full((3, 2), 100.0)
        for j, face in enumerate(self.reflector):
            length = mj.mj_ray(m, d, start, beam, self.ray_groups, 1, -1, self.hit, self.normal)
            if length <= 0.0 or self.hit[0] != face:
                return missing, j, -1.0, 0
            point = start + length * beam
            site = self.surfaces_id[j]
            a = d.site_xmat[site].reshape(3, 3)
            local = 1000 * (point - d.site_xpos[site]) @ a
            incidence = -a[:, 2] @ beam
            if incidence < 0.25:
                return missing, j, -1.0, 0
            clearance = min(clearance, 14.985 - abs(local[:2]).max() - 0.5 / incidence)
            beam = beam - 2 * (self.normal @ beam) * self.normal
            start = point + 1.0e-7 * beam
        if beam[0] < 0.1:
            return missing, 2, -1.0, 0
        goal = self.centers[1]
        travel = (goal[0] + PORTS - 1000 * point[0]) / beam[0]
        yz = point[1:] * 1000.0 + travel[:, None] * beam[1:] - goal[1:]
        length = mj.mj_ray(m, d, start, beam, self.ray_groups, 1, -1, self.hit)
        target = int(
            length > 0
            and self.hit[0] == self.target
            and np.linalg.norm(yz[-1]) + 0.5 / beam[0] <= 8.5
        )
        return yz, 2, clearance, target

    def screen(self, m, d, j, tick):
        from .profiler import images
        from .gates import SHIFT, FRONT

        xy, count, margin, _ = self.optics(m, d)
        # First geometric hit, including interception by the other screen.
        if self.hit[0] != self.cards[j]:
            return images(xy, 0, -1, tick)[0]
        slope = (xy[1] - xy[0]) / (PORTS[1] - PORTS[0])
        center = d.geom_xpos[self.cards[j], 1:] * 1.0e3 - self.centers[1, 1:]
        at_screen = xy[j] - (SHIFT + FRONT) * slope - center
        return images(np.stack([at_screen, at_screen]), count, margin, tick)[0]

    def read(self, m, d):
        xy, count, margin, t = self.optics(m, d)
        near, far = np.degrees(d.qpos[self.pivot_qpos])
        exposed = 1 if self.hit[0] == self.cards[0] else (2 if self.hit[0] == self.cards[1] else 0)
        out = dict(
            near_card=near,
            far_card=far,
            captured=exposed,
            near_y=xy[0, 0],
            near_z=xy[0, 1],
            far_y=xy[1, 0],
            far_z=xy[1, 1],
            terminal=np.linalg.norm(xy[-1]),
            order=count,
            edge=margin,
            end=t,
        )
        gaps = 1.0e6 * (
            np.sum(
                (d.site_xpos[self.sids[:, 0]] - d.site_xpos[self.sids[:, 1]]) * self.axes, axis=1
            )
            - 0.00245
        )
        loads = np.zeros(6)
        pressed = [0, 0, 0, 0]
        hand = wrong = 0
        grip = 0.0
        for k, (i, j) in enumerate(d.contact.geom):
            mj.mj_contactForce(m, d, k, self.force)
            if self.hands[j]:
                i, j = j, i
            f = self.force[0]
            if f < 1.0e-6:
                continue
            if self.hands[i]:
                hand |= int(self.pads[i])
                if self.pads[i] and j in self.grips:
                    pressed[self.grips[j]] |= int(self.pads[i])
                    grip += f
                else:
                    wrong = 1
            else:
                key = (min(i, j), max(i, j))
                if key in self.contacts_id:
                    loads[self.contacts_id[key]] += f
        out.update(hand=hand, wrong=wrong, grip_N=grip)
        out.update({k + "_held": pressed[i] for i, k in enumerate(SCREWS)})
        for i, k in enumerate(self.all_names):
            out[k + "_gap"] = gaps[i]
            out[k + "_support"] = loads[i]
            out[k + "_angle"] = np.degrees(d.qpos[self.jindices[i]])
            out[k + "_travel"] = d.qpos[self.tindices[i]] * 1000.0
        return out

    def status(self, m, d):
        v = self.read(m, d)
        q = np.round([v[k + "_angle"] for k in SCREWS], 3)
        so = min(v[k + "_support"] for k in self.all_names)
        return "q %s n %.3f %.3f f %.3f %.3f %d/%d supp %.4f wrong %d" % (
            q,
            v["near_y"],
            v["near_z"],
            v["far_y"],
            v["far_z"],
            v["order"],
            v["end"],
            so,
            v["wrong"],
        )


class Tuner:
    def __init__(
        self, s, centers, *, axial=4.0, tilt=-80.0, stand=29.0, g=8.62, offset=4.5, swivel=1.25
    ):
        self.s = s
        self.C = centers
        self.base = s.q[0].copy()
        self.home = s.targets[0]
        self.g = g
        self.axial = axial
        self.offset = offset
        self.tilt = tilt
        self.stand = stand
        self.swivel = swivel
        self.current = None

    def pose(self, k, angle=0.0, extra=0.0):
        j = k // 2
        B = BASIS[j]
        p = LOC[AXES[k % 2]]
        C = self.C[j] + B @ p + B[:, 1] * (self.axial + extra)
        # Keep a complete pad island on the cylinder. The stock centre
        # channel has a 5 mm gap between its two collision blocks.
        U = B @ rot("y", self.tilt + angle) @ rot("x", -90)
        return C + self.offset * U[:, 0], U

    def reach(self, k):
        from .core import ease

        s = self.s
        q0 = s.q[0].copy()
        if k is None:
            p, R = self.home
            q = self.base
        else:
            p, R = self.pose(k, 0.0, self.stand)
            a = s.chains[0]
            center, U = self.pose(k)
            ref = a.solve(center * 0.001, U, self.base)
            q = a.solve(p * 0.001, R, ref)
        s.bias[0][:] = 0.0
        gap = s.gap[0]
        n = round(max(0.58, np.max(abs(q - q0)) * 0.93) * s.hz)
        for f in np.arange(1, n + 1) / n:
            t = ease(f)
            s.q[0] = s.joints[0] = q0 + t * (q - q0)
            s.gap[0] = gap + t * ((14.0 if k is not None else 54.0) - gap)
            s.tick()
        s.targets[0] = (p, R)
        self.current = k
        s.wait(0.24, "pre-" + SCREWS[k] if k is not None else "retracted")

    def turn(self, k, change):
        s = self.s
        if self.current is not None and self.current // 2 != k // 2:
            self.reach(None)
        if self.current != k:
            self.reach(k)
        s.note("adjust-" + SCREWS[k], angle=change)
        begin = -0.5 * change
        end = 0.5 * change
        p, R = self.pose(k, begin, self.stand)
        s.move(p, 0.40, R, 14.0)
        p, R = self.pose(k, begin)
        s.move(p, 0.54, R, 11.0)
        s.settle(0.28, name="axis")
        s.pinch(9.38, 0.24, name="near-head")
        s.pinch(8.94, 0.26, name="touch")
        s.pinch(self.g, 0.24, name="grip")
        s.require_grip(8.8, 9.1)
        s.track(
            self.swivel,
            lambda t: self.pose(k, begin + t * change),
            name="swivel",
            corr=0.26,
            pre=1.0,
        )
        s.wait(0.2, "rest")
        s.pinch(12.0, 0.28, name="release")
        s.bias[0][:] = 0.0
        p, R = self.pose(k, end, self.stand)
        s.move(p, 0.50, R, 14.0)
        p, R = self.pose(k, 0.0, self.stand)
        s.move(p, 0.4, R, 14.0)
        s.wait(0.20, "observe")


def drive(s, scene, trial=None, maximum=23.0, tolerance=0.135, once=False, **kw):
    from .profiler import calibration, read

    head = Tuner(s, scene.centers, **kw)
    gain = calibration(scene.centers)

    def sample(tag):
        from .gates import SHIFT, FRONT

        pair = [read(q) for q in s.profile(tag)]
        # Back-project the two measured reticles to the locked aperture planes.
        if all(x is not None for x in pair):
            slope = (pair[1] - pair[0]) / (PORTS[1] - PORTS[0])
            pair = [x + (SHIFT + FRONT) * slope for x in pair]
        s.note("optical-" + tag, near_mm=pair[0], far_mm=pair[1])
        if pair[0] is None:
            raise RuntimeError("no light on near profiler")
        return pair

    def adjust(k, amount):
        if abs(amount) < 0.75:
            return
        count = int(np.ceil(abs(amount) / maximum))
        if count > 3:
            raise RuntimeError("gross aim error")
        for _ in range(count):
            head.turn(k, amount / count)

    if trial is not None:
        for k, angle in trial:
            head.turn(k, angle)
    else:
        near, far = sample("start")
        # Initial centring uses only the near sampler and mirror A.
        for turn in range(3):
            if np.linalg.norm(near) < 0.12 and far is not None:
                break
            dy, dp = np.linalg.solve(gain[:2, :2], -near)
            adjust(0, dy)
            adjust(1, dp)
            near, far = sample(f"near-{turn}")
        if once:
            head.reach(None)
            s.wait(0.72, "clear")
            return
        if far is None:
            raise RuntimeError("near aperture still occluded")
        # Walk the beam with B. Re-measure both positions after the gripper exits.
        for turn in range(3):
            dy, dp = np.linalg.solve(gain[2:, 2:], -far)
            adjust(2, dy)
            adjust(3, dp)
            near, far = sample(f"far-{turn}")
            if far is not None and max(np.linalg.norm(near), np.linalg.norm(far)) < tolerance:
                break
            if far is None:
                adjustments = np.linalg.solve(gain[:2, :2], -near)
            else:
                adjustments = np.linalg.solve(gain, -np.r_[near, far])[:2]
            adjust(0, adjustments[0])
            adjust(1, adjustments[1])
            near, far = sample(f"recheck-{turn}")
            if far is None:
                raise RuntimeError("lost far beam")
    head.reach(None)
    sample("final")
    s.wait(0.82, "clear")


def score(trace, scene):
    from .grading import Evidence, blocks

    v = Evidence(trace, scene.units)
    near = np.hypot(v["near_y"], v["near_z"])
    far = np.hypot(v["far_y"], v["far_z"])
    both = (v["near_card"] > -3) & (v["far_card"] > -3)
    minload = np.min([v[k + "_support"] for k in scene.all_names], axis=0)
    maxgap = np.max([np.abs(v[k + "_gap"]) for k in scene.all_names], axis=0)
    seated = (minload > 0.001) & (maxgap <= 10.0)
    v.require(np.all(seated), "magnetic_lift")
    v.require(np.all(v["wrong"] == 0), "pushed_fixture")
    v.require(np.max(v["grip_N"]) <= 15.0, "overgrip")
    v.require(near[0] > 0.30 or far[0] > 0.30, "prealigned")
    v.require(np.all(v["order"] == 2) and np.min(v["edge"]) >= 0, "lost_reflection")
    hand = v["hand"] > 0
    # The cone extends over the full axial thickness of the curved leaves.
    spread = np.hypot(v["near_y"] - v["far_y"], v["near_z"] - v["far_z"]) / (PORTS[1] - PORTS[0])
    footprint = 0.5 * np.sqrt(1 + spread**2) + 1.1 * spread
    transmitted = np.maximum(near, far) + footprint <= 1.5
    aligned = (near <= 0.30) & (far <= 0.30)
    ready = (
        ~hand
        & seated
        & both
        & transmitted
        & aligned
        & (v["end"] == 1)
        & (v["edge"] >= 0)
        & (v["order"] == 2)
    )
    passed, duration = v.terminal(ready, 500)
    v.require(passed, "exit_or_alignment")
    events = {}
    seen = []
    for i, key in enumerate(SCREWS):
        grip = v[key + "_held"] == 3
        q = v[key + "_angle"]
        d = np.diff(q)
        swept = np.abs(d[grip[:-1]]).sum()
        at = blocks(grip, v.steps(30))
        if at:
            seen.append((at[0][0], key[0]))
        deviation = np.max(np.abs(v[key + "_travel"] - q / 720.0))
        v.require(deviation < 0.005, "lead_error")
        v.require(swept >= 0.65 * abs(q[-1] - q[0]) - 0.04, "noncontact_turn")
        travel = v[key + "_travel"]
        events[key] = dict(
            start_deg=q[0],
            net_turn_deg=q[-1] - q[0],
            start_travel_mm=travel[0],
            end_travel_mm=travel[-1],
            net_travel_mm=travel[-1] - travel[0],
            end_deg=q[-1],
            bilateral_sweep_deg=swept,
            lead_error_mm=deviation,
            clamps=at,
        )
    turns = sorted(seen)
    v.require(set(q[1] for q in turns) == set("AB") and turns[0][1] == "A", "both_mirrors_in_order")
    v.require(all(np.ptp(v[k + "/datum_angle"]) < 0.2 for k in "AB"), "datum_moved")
    unlocked = (v["near_card"] < -89.0) & (v["captured"] == 1)
    far_read = (v["far_card"] < -89.0) & (v["captured"] == 2)
    first_b = min((a for a, k in seen if k == "B"), default=v.N)
    v.require(
        np.any(unlocked[:first_b] & (near[:first_b] <= 0.30) & ~hand[:first_b]),
        "near_not_centered_first",
    )
    last = np.flatnonzero(hand)
    if len(last):
        epoch = last[-1]
        v.require(np.any(unlocked[epoch:]) and np.any(far_read[epoch:]), "missing_recheck")
    return v.finish(
        heads=events,
        first_near_mm=near[0],
        first_far_mm=far[0],
        near_mm=near[-1],
        far_mm=far[-1],
        target_mm=v["terminal"][-1],
        min_force_N=minload.min(),
        max_seat_gap_um=maxgap.max(),
        hold_ms=duration,
        max_loss_ms=0.5 * max([b - a for a, b in blocks(~seated)] + [0]),
        final_force_N=minload[-1001:].min(),
        min_edge_mm=v["edge"].min(),
        aperture_clearance_mm=(1.5 - np.maximum(near, far) - footprint)[-1001:].min(),
    )
