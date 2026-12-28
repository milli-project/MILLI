"""Off-registry ICSP metrology. Units are mm and degrees, MuJoCo inputs use SI.

Generate a joint command stream on an unperturbed carrier. New coupons reproduce
it from the feeder with no observation feedback or post-reset state edits.
"""
from contextlib import redirect_stdout
from dataclasses import dataclass
from hashlib import sha256
from io import StringIO

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .model import Config, LAND, PADS, REACH, H, Station, TAIL, THICK, xml
from .run import Load


OPEN_MM = 8.6
CLEAR_S = .95
DT = .001
REFERENCE = Config(step=25.)


def facets(c):
    a = (np.arange(c.sides) + .5) * (2*np.pi / c.sides)
    return np.stack((np.cos(a), np.sin(a)), axis=1)


def margin(c, offsets, translation=(0., 0.)):
    """Signed clearance to the limiting facet, flat, square shanks, no tilt."""
    normals = facets(c)
    wall = c.diameter*.5*np.cos(np.pi/c.sides)
    corners = c.width*.5*np.abs(normals).sum(axis=1)
    return float(np.min(wall - corners - (translation-np.asarray(offsets)) @ normals.T))


def registration(seed, mode):
    """Matched radial errors, every hole moves equally far from its design centre."""
    angle, radius = np.random.Generator(np.random.PCG64([0x2A03, seed])).uniform(
        [0., .010], [2*np.pi, .050])
    step = radius*np.array([np.cos(angle), np.sin(angle)])
    if mode == "common":
        return np.tile(step, (6, 1))
    if mode == "alternating":
        return np.outer([1., -1., -1., 1., 1., -1.], step)
    raise ValueError(mode)


def shift_bores(source, c, offsets):
    """Move only the four inner vertices of each sector, keeping outer seams fixed."""
    if offsets.shape != (6, 2) or not np.isfinite(offsets).all() or (
            np.linalg.norm(offsets, axis=1) > .050000001).any():
        raise ValueError("Invalid six-hole registration")
    if not np.any(offsets):
        return source
    root = xml.fromstring(source)
    meshes = {m.get("name"): m for m in root.findall("./asset/mesh")}
    for j, delta in enumerate(offsets, 1):
        for i in range(c.sides):
            m = meshes[f"barrel{j}_{i:03d}"]
            v = np.fromstring(m.get("vertex"), sep=" ").reshape((2, 4, 3))
            r = np.linalg.norm(v[0, :, :2]*1000 - PADS[j-1], axis=1)
            if not np.allclose(r[:2], .5*c.diameter) or min(r[2:]) < 1.26999:
                raise ValueError("Unexpected original bore tessellation")
            v[:, :2, :2] += delta*.001
            m.set("vertex", " ".join(str(x) for x in v.flat))
    return xml.tostring(root, encoding="unicode")


class Coupon(Station):
    """Private research copy of the AC-One station with observed hole centres."""
    def __init__(self, c, offsets):
        super().__init__(c)
        self.offsets = np.asarray(offsets, dtype=float)
        revised = shift_bores(self.xml, c, self.offsets)
        if revised != self.xml:
            self.xml = revised
            previous = self.m
            self.m = m = mj.MjModel.from_xml_string(self.xml)
            self.d = mj.MjData(m)
            if (self.names != [m.geom(i).name for i in range(m.ngeom)]
                    or m.nq != previous.nq or m.nu != previous.nu or m.neq):
                raise ValueError("Coupon changes robot or collision topology")
            for key in ("geom_friction", "geom_contype", "geom_conaffinity", "geom_solref",
                        "geom_solimp", "body_mass", "body_inertia", "actuator_gainprm"):
                if not np.array_equal(getattr(previous, key), getattr(m, key)):
                    raise ValueError(f"Coupon changes {key}")
            self.reset()
        self.check_walls()

    def check_walls(self):
        """Verify the compiled 3D geometry, including the PCB and annular seams."""
        c, m, d = self.c, self.m, self.d
        t = (np.arange(c.sides)+1)*2*np.pi/c.sides
        direction = np.column_stack((np.cos(t), np.sin(t)))
        circle = direction*c.diameter*.5
        square = direction*(1.27/np.abs(direction).max(1))[:, None]
        for j, centre in enumerate(PADS):
            ring = centre + circle + self.offsets[j]
            edge = centre + square
            # Each polygon winds clockwise in the PCB plane. Convexity excludes
            # an unintended hull bridging a re-entrant sector.
            polygons = np.stack((np.roll(ring, 1, axis=0), ring, edge,
                                 np.roll(edge, 1, axis=0)), axis=1)
            ab = np.roll(polygons, -1, axis=1) - polygons
            bc = np.roll(ab, -1, axis=1)
            if np.any(ab[..., 0]*bc[..., 1]-ab[..., 1]*bc[..., 0] >= 0.):
                raise ValueError("Non-convex bore sector")
            for i, poly in enumerate(polygons):
                name = f"barrel{j+1}_{i:03d}"
                mesh_id = m.geom(name).dataid[0]
                start = m.mesh_vertadr[mesh_id]
                v = m.mesh_vert[start:start+m.mesh_vertnum[mesh_id]]
                g = d.geom(name)
                actual = ((v @ g.xmat.reshape(3, 3).T+g.xpos)*1000-c.at) @ c.R
                expected = np.array([[*q, z] for q in poly for z in (-THICK, LAND)])
                if len(v) != 8 or np.max(np.min(np.linalg.norm(
                        expected[:, None] - actual[None, :], axis=2), axis=1)) > 1.e-6:
                    raise ValueError(f"Compiled profile mismatch at {name}")


@dataclass
class Plan:
    commands: np.ndarray
    phases: np.ndarray
    reference: np.ndarray
    drift: np.ndarray

    @property
    def digest(self):
        return sha256(self.commands.astype("<f8").tobytes()).hexdigest()


class _Teacher(Load):
    def move(self, name, target, seconds, *args, **kwargs):
        # Stop once the wrist has withdrawn 22 mm. Omit the separate park motion.
        if name in ("depart", "verify"):
            return True
        return super().move(name, target, CLEAR_S if name == "clear" else seconds, *args, **kwargs)


def teach():
    """Use the existing demonstrator on a perfect nominal board only."""
    with redirect_stdout(StringIO()):
        teacher = _Teacher(REFERENCE)
        teacher.demo(release_gap=OPEN_MM)
    if teacher.stop or teacher.phase != "clear" or teacher.illegal:
        raise ValueError(f"Alignment run blocked: {teacher.flag}, {teacher.illegal}")
    return Plan(np.stack(teacher.commands), np.asarray([r[0] for r in teacher.buffer[1:]]),
                np.stack([r[2] for r in teacher.buffer[1:]]), teacher.err.copy())


def _pose_control(s, commands, phases, displacement, turn):
    """Solve displaced TCP targets on a private kinematic scratchpad.

    Rotations pivot about the nominal centre of the six tip faces. Only changes
    to the eight motor commands leave this function, never the scratch state.
    """
    from .run import blend
    m = s.m
    scratch = mj.MjData(m)
    body = m.site(s.tip).bodyid.item()
    tcp = m.site(s.tip).pos
    J = np.empty((6, m.nv))

    def fk(q):
        scratch.qpos[:8] = q
        mj.mj_kinematics(m, scratch)
        mj.mj_comPos(m, scratch)
        R = scratch.xmat[body].reshape(3, 3).copy()
        return scratch.xpos[body] + R @ tcp, R

    ramp = "enter" if displacement[2] else "align"
    start = int(np.flatnonzero(phases == ramp)[0])
    length = int(sum(phases == ramp))
    arm = np.array([0., 0., (REACH+H/2+TAIL)*.001])
    for i, q in enumerate(commands[start:]):
        fraction = blend(min(1., (i+1)/length))
        rotation = Rotation.from_rotvec(s.c.R @ np.radians(turn)*fraction).as_matrix()
        point, R = fk(q)
        target = point + s.c.R @ np.asarray(displacement)*.001*fraction + rotation @ arm - arm
        target_R = rotation @ R
        for _ in range(6):
            point, R = fk(q)
            error = np.r_[target-point, Rotation.from_matrix(target_R @ R.T).as_rotvec()]
            if np.max(np.abs(error)) < 1.e-11:
                break
            mj.mj_jac(m, scratch, J[:3], J[3:], point, body)
            q[:6] += np.linalg.solve(J[:, :6], error)
        else:
            raise RuntimeError("Unreachable diagnostic command")


def commands_for(s, plan, action):
    """Construct controls before the trial. No hole offsets are read."""
    from .run import blend
    commands, phases = plan.commands.copy(), plan.phases.copy()
    if action in ("wide", "fast", "legacy"):
        gap = 10.3 if action in ("wide", "legacy") else OPEN_MM
        length = round((.34 if action in ("fast", "legacy") else CLEAR_S)/DT)
        release = np.flatnonzero(phases == "release")
        for i, index in enumerate(release):
            commands[index, 6:] = (6.45 + (gap-6.45)*blend((i+1)/len(release)))/2000
        clear = np.flatnonzero(phases == "clear")[0]
        commands = commands[:clear+length]
        phases = phases[:clear+length]
        for i in range(length):
            z = .024 + (22.-.024)*blend((i+1)/length)
            commands[clear+i] = s.c.joints(plan.drift+[0., 0., z], gap)
    elif action in ("held_short", "released_short", "wrong_row", "side", "roll", "yaw"):
        if action == "held_short":
            keep = ~np.isin(phases, ("release", "clear"))
            commands, phases = commands[keep], phases[keep]
        translation = {
            "held_short": (0., 0., .45), "released_short": (0., 0., .45),
            "wrong_row": (0., 2.54, 0.), "side": (.22, 0., 0.),
        }.get(action, (0., 0., 0.))
        turn = {"roll": (1.2, 0., 0.), "yaw": (0., 0., 1.2)}.get(action, (0., 0., 0.))
        _pose_control(s, commands, phases, translation, turn)
    elif action != "nominal":
        raise ValueError(action)
    limits = s.m.actuator_ctrlrange[s.active]
    if (not np.isfinite(commands).all() or np.any(commands < limits[:, 0])
            or np.any(commands > limits[:, 1])):
        raise ValueError("Invalid motor targets")
    return commands, phases
