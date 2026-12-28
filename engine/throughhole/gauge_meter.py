"""Diagnostic hole assignment, force decomposition and exact integrator-step audits."""
from hashlib import sha256

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .audit import Meter, geometry, grade
from .gauge import Coupon, DT, REFERENCE, commands_for, facets
from .model import BOARD, BUSH, LAND, PADS, PITCH, TAIL


class LeadForces:
    """Measure load on the six tails with respect to the PCB frame."""
    def __init__(self, s):
        self.header = s.m.body("header").id
        self.dof = s.m.joint("component").dofadr.item()
        self.pins = {s.m.geom(name).id: int(name[4:])-1 for name in s.names
                     if name.startswith("tail")}
        self.walls = {s.m.geom(name).id: int(name[6])-1 for name in s.names
                      if name.startswith("barrel")}
        self.normal = np.zeros((6, 6))
        self.outside = np.zeros(6)
        self.wall_peak = self.at_wall_peak = self.axial_peak = self.lateral_peak = 0.
        self.panel_peak = self.moment_peak = self.balance_error = 0.
        self.active_steps = 0
        self.force = np.empty(6)

    def measure(self, s, row):
        m, d = s.m, s.d
        total = np.zeros(3)
        panel, wall = np.zeros(3), np.zeros(3)
        moments = np.zeros((6, 3))
        normal = np.zeros((6, 6))
        outside = np.zeros(6)
        # Contact frames and body transforms describe the just-completed
        # dynamics solve. Avoid using the already integrated qpos here.
        header = d.body("header")
        orientation = header.xmat.reshape(3, 3)
        for k, contact in enumerate(d.contact):
            a, b = contact.geom
            if contact.efc_address < 0:
                continue
            if m.geom_bodyid[a] == self.header:
                obj, other, sign = a, b, -1
            elif m.geom_bodyid[b] == self.header:
                obj, other, sign = b, a, 1
            else:
                continue
            mj.mj_contactForce(m, d, k, self.force)
            frame = contact.frame.reshape(3, 3)
            force = (self.force[:3] @ frame)*sign
            total += force
            if obj not in self.pins or m.geom_contype[other] not in (BUSH, BOARD):
                continue
            pin = self.pins[obj]
            f = s.c.R.T @ force
            if other in self.walls:
                normal[pin, self.walls[other]] += self.force[0]
                wall += f
            else:
                panel += f
                outside[pin] += f[2]
            base = PADS[pin]*s.c.pitch/PITCH
            arm = (contact.pos - header.xpos) @ orientation*1000
            arm[:2] -= base
            torque = (self.force[3:] @ frame @ orientation)*sign*1000
            moments[pin] += np.cross(arm, force @ orientation) + torque

        err = np.max(np.abs(total-d.qfrc_constraint[self.dof:self.dof+3]))
        self.balance_error = max(self.balance_error, float(err))
        if err > 1.e-8 or np.max(np.abs(normal.sum(axis=1)-row[10:16])) > 1.e-9:
            raise ArithmeticError("Contact decomposition disagrees with solver or native observer")
        self.normal = np.maximum(self.normal, normal)
        self.outside = np.maximum(self.outside, outside)
        if normal.sum() > self.wall_peak:
            self.wall_peak = float(normal.sum())
            self.at_wall_peak = float(wall[2])
        self.axial_peak = max(self.axial_peak, float(wall[2]))
        self.lateral_peak = max(self.lateral_peak, float(np.linalg.norm(wall[:2])))
        self.panel_peak = max(self.panel_peak, float(panel[2]))
        self.moment_peak = max(self.moment_peak, float(np.linalg.norm(moments[:, :2], axis=1).max()))
        self.active_steps += 1

    def read(self):
        # Sector ownership does not prove that the tip actually entered its bore.
        return dict(wall_pairs_N={f"{i+1}/{j+1}": float(self.normal[i, j])
                                  for i, j in zip(*np.nonzero(self.normal))},
                    barrel_normal_N=self.wall_peak, axial_at_normal_peak_N=self.at_wall_peak,
                    barrel_axial_N=self.axial_peak, barrel_lateral_N=self.lateral_peak,
                    outside_axial_N=self.panel_peak, outside_by_pin_N=self.outside.tolist(),
                    root_bending_Nmm=self.moment_peak,
                    force_balance_error_N=self.balance_error, decomposed_steps=self.active_steps)


def apex_map(s, pose):
    """Assign a tip only when its entire bevel end face is below the entry plane."""
    c = s.c
    centre = (pose[:3]*1000-c.at) @ c.R
    R = c.R.T @ Rotation.from_quat(np.roll(pose[3:], -1)).as_matrix()
    n = facets(c)
    ends = PADS*c.pitch/PITCH
    if c.bend:
        ends[c.bend-1, 0] += c.bend_mm
    tip = np.c_[ends, np.full(6, -TAIL)] @ R.T + centre
    normals = n @ R[:2, :2]
    support = .145*np.abs(normals).sum(axis=1)
    inset = c.diameter*.5*np.cos(np.pi/c.sides)
    gap = inset - support - (tip[:, None, :2] - (PADS+s.offsets)[None, :, :]) @ n.T
    highest = tip[:, 2] + .145*np.abs(R[2, :2]).sum()
    valid = (gap.min(axis=2) >= -1.e-6) & (highest[:, None] <= LAND)
    if c.miss:
        valid[c.miss-1] = False
    if np.any(valid.sum(axis=1) > 1):
        raise ValueError("Ambiguous bevel assignment")
    return (valid @ np.arange(1, 7)).tolist()


def observed_holes(s, poses, reference):
    """Reuse the original two-plane test in the measured frame of each hole.

    This is a read-only coordinate transform on a copy of the pose history.
    It neither changes the reference result nor translates the simulated part.
    """
    through, margins = [], []
    cache = {}
    for pin, hole in enumerate(reference["pin_to_hole"]):
        delta = s.offsets[hole-1]
        key = tuple(delta)
        if key not in cache:
            local = poses.copy()
            local[:, :3] -= s.c.R @ np.r_[delta, 0.]*.001
            cache[key] = geometry(s, local)
        through.append(cache[key]["through"][pin])
        margins.append(cache[key]["radial_clearance_um"][pin])
    return through, margins


def _face_gap(s, poses):
    """Extreme spacer heights over the terminal window, including high corners."""
    p = poses[:, 2]*1000-s.c.Z
    rot = s.c.R.T @ Rotation.from_quat(np.roll(poses[:, 3:], -1, axis=1)).as_matrix()
    surfaces = []
    for i in range(6):
        g = s.m.geom(f"nylon{i}")
        k = g.dataid.item()
        start = s.m.mesh_vertadr[k]
        v = s.m.mesh_vert[start:start+s.m.mesh_vertnum[k]]
        R = Rotation.from_quat(np.roll(g.quat, -1)).as_matrix()
        q = (v @ R.T + g.pos)*1000
        surfaces.extend(q[np.abs(q[:, 2]) < 1.e-6, :2])
    if not surfaces:
        raise ValueError("No spacer underside")
    gap = p[:, None] + rot[:, 2, :2] @ np.array(surfaces).T - LAND
    return [float(gap.min()*1000), float(gap.max()*1000)]


def inspect(s, plan, action):
    """Execute an open-loop program, keeping the legacy 1 ms blocked-motion stop."""
    m, d = s.m, s.d
    commands, phases = commands_for(s, plan, action)
    n = round(DT/m.opt.timestep)
    if abs(n*m.opt.timestep-DT) > 1.e-12:
        raise ValueError("Control period")
    history = np.zeros((len(commands)*n, 32))
    sensor, gauge = Meter(s), LeadForces(s)
    package = m.geom("pkg_ZU4").id
    blade = [m.geom(k).id for k in ("shank1", "heel1")]
    gap = None
    drift = 0.
    reference = action == "nominal" and s.c == REFERENCE and not s.offsets.any()
    start = np.flatnonzero(phases == "enter")[0]*n
    j = 0
    halted = False
    frames = {}
    for i, (control, phase) in enumerate(zip(commands, phases)):
        d.ctrl[s.active] = control
        block = history[j:j+n]
        if phase in ("lower", "take", "hold", "raise", "swing", "hover"):
            sensor.interval(block)
            if block[:, 10:16].any() or block[:, 18].any():
                raise ValueError("Unexpected incident before approach")
        else:
            for h in range(n):
                sensor.interval(block[h:h+1])
                if block[h, 18] or block[h, 10:16].any():
                    gauge.measure(s, block[h])
        j += n
        if reference and not np.array_equal(d.qpos, plan.reference[i]):
            raise ArithmeticError(f"Changed reference dynamics at {i}")
        if phase in ("release", "clear"):
            dist = min(mj.mj_geomDistance(m, d, g, package, .02, None) for g in blade)*1000
            if gap is None or dist < gap:
                gap = dist
                frames["closest"] = d.qpos.copy()
            drift = max(drift, abs(float(s.local()[1]-plan.drift[1])))
        frames[phase] = d.qpos.copy()
        if phase in ("align", "enter", "seat", "rest"):
            end = block[-1]
            if end[10:16].sum() > .72 or end[18] > .05 or end[17] > 1.5:
                halted = True
                break

    history = history[:j]
    if not np.isfinite(history).all() or d.warning.number.any():
        raise ArithmeticError("Invalid integration")
    legacy = grade(s, history)
    if abs(legacy["thrust_peak_N"]-gauge.wall_peak) > 1.e-9:
        raise ArithmeticError("Barrel force mismatch")
    window = history[-round(.2/m.opt.timestep):, 1:8]
    entered, margin_um = observed_holes(s, window, legacy)
    other = [tag for tag in legacy["fails"] if tag != "through_all"]
    fit = not halted and all(entered) and not other
    # On any early abort, terminal quantities describe a moving 200 ms window.
    begin = min(start, j-1)
    deepest = history[begin+np.argmin(history[begin:, 3]), 1:8]
    collision = None
    if legacy["interference_N"] > 0.:
        collision = str(phases[int(np.argmax(history[:, 18]))//n])
    before = float(frames["rest"][18]*1000-s.c.Z) if "rest" in frames else None
    result = dict(
        commands=len(commands), issued=i+1, halt=halted, phase=str(phase), steps=j,
        command_sha256=sha256(commands.astype("<f8").tobytes()).hexdigest(),
        issued_sha256=sha256(commands[:i+1].astype("<f8").tobytes()).hexdigest(),
        trace_sha256=sha256(memoryview(history)).hexdigest(),
        model_sha256=sha256(s.xml.encode()).hexdigest(), matched_reference=reference,
        design_pass=legacy["pass"], design_through=legacy["through"], design_fails=legacy["fails"],
        observed_fit=fit, observed_through=entered, margin_um=margin_um,
        deepest_apex=apex_map(s, deepest), emergence_mm=legacy["emergence_mm"],
        peak_tilt_deg=legacy["maximum_tilt_deg"], face_gap_um=_face_gap(s, window),
        forbidden=legacy["forbidden"], incident_N=legacy["interference_N"], incident_phase=collision,
        before_release_height_mm=before, withdraw_y_error_mm=drift if gap is not None else None,
        tool_clearance_mm=gap, support_min_N=legacy["load_min_N"],
        peak_pin_um=legacy["peak_pin_um"], peak_all_um=legacy["peak_all_um"],
        final_xyz_mm=legacy["final_xyz"], **gauge.read())
    return result, frames
