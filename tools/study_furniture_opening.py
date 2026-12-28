"""Off-score hinge load and occlusion study on the two stocked household tasks.

The test fixture applies relative moments across the rotor and the hinge.
All joints, contents and locks remain in the original, free simulation. This
is a component-level bench test. It provides no robot action or policy data.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_robots.optics import AC
from milli_sim import environment
from tools.check_workpiece_views import measure
from tools.realism_state import reset_identity

CASES = {
    "cabinet-stocked": ("joint/lock", ("journal", "jade", "cream")),
    "chest-stocked": ("joint/lid", ("bangle", "band")),
}
COLUMNS = ("time_s", "rotor_rad", "open_rad", "rotor_Nm", "hinge_Nm", "gravity_Nm",
           "hinge_speed_rad_s", "depth_mm", "base_shift_mm", "base_tilt_rad", "bolt_mm",
           "robot_normal_N", "robot_moment_Nm")
RELEASE = 2.80
DURATION = 3.60
# Two 0.8 kgf cm friction elements, per-piece nominal tolerance ±25%.
# Only the torque specification is transplanted to the existing hinge axis.
BRAKES = {name: 2*.8*.01*9.80665*factor
          for name, factor in (("low", .75), ("nominal", 1.), ("high", 1.25))}


def ramp(t, begin, duration):
    phase = min(1., max(0., (t-begin)/duration))
    return phase**3*(10+phase*(-15+phase*6))


def drive(t, q, v, latched, cabinet, capacity=.40):
    rotor = 0.
    if not latched:
        target = np.deg2rad(88)*ramp(t, .05, .68)
        rotor = np.clip(.47*(target-q[0]) - .003*v[0], -.06, .06)
    target = np.deg2rad(60)*ramp(t, .80, 1.45)
    effort = (6.0 if cabinet else 4.5)*(target-q[1]) - (.84 if cabinet else .28)*v[1]
    hinge = np.clip(effort, -capacity, capacity) if .80 <= t < RELEASE else 0.
    return rotor, hinge


def gravity(model, data, hinge):
    """Moment of gravity on the moving subassembly about the physical shaft."""
    root = model.jnt_bodyid[hinge]
    radius = data.subtree_com[root]-data.xanchor[hinge]
    force = model.body_subtreemass[root]*model.opt.gravity
    return float(np.cross(radius, force) @ data.xaxis[hinge])


def exposure(model, data, targets, width):
    name = "head"
    c = data.camera(name)
    head = dict(name=name, K=json.loads(AC.read_bytes())[name]["K"],
                xyz=c.xpos, R=c.xmat.reshape(3, 3))
    return {part: measure(model, data, part, head, width, .006) for part in targets}


def robot_interaction(model, data, hinge, arm_geom, moving, contacts):
    pairs = data.contact.geom
    hits = np.flatnonzero((arm_geom[pairs[:, 0]] & moving[pairs[:, 1]])
                          | (arm_geom[pairs[:, 1]] & moving[pairs[:, 0]]))
    normal, moment = 0., 0.
    buf = np.empty(6)
    for idx in hits:
        c = data.contact[idx]
        if c.efc_address < 0:
            continue
        mj.mj_contactForce(model, data, idx, buf)
        normal += buf[0]
        if moving[c.geom1]:
            buf *= -1
        xyz = buf.reshape(2, 3) @ c.frame.reshape(3, 3)
        torque = np.cross(c.pos-data.xanchor[hinge], xyz[0]) + xyz[1]
        moment += torque @ data.xaxis[hinge]
        contacts.add(tuple(model.geom(i).name for i in c.geom))
    return normal, moment


def summarize(trace):
    times, rotor, opening, motor, effort, weight, velocity, depth, travel, tilt, bolt, normal, reaction = trace.T
    before = times < RELEASE
    steady = (times >= RELEASE-.25) & before
    above = opening >= np.deg2rad(40)
    step = float(times[1]-times[0])
    crossed = np.flatnonzero(above)
    after = np.flatnonzero(~before & ~above) if above[before][-1] else []
    power = effort*velocity
    return dict(
        rotor_before_opening_deg=float(np.rad2deg(rotor[times < .80][-1])),
        bolt_before_opening_mm=float(bolt[times < .80][-1]),
        opening_peak_deg=float(np.rad2deg(max(opening))),
        steady_deg=float(np.rad2deg(opening[steady].mean())),
        steady_Nm=float(effort[steady].mean()), steady_gravity_Nm=float(weight[steady].mean()),
        max_hinge_Nm=float(max(abs(effort))), work_mJ=float(power.sum()*step*1000),
        positive_work_mJ=float(np.maximum(0., power).sum()*step*1000),
        released_deg=float(np.rad2deg(opening[-1])),
        first_40_ms=float(times[crossed[0]]*1000) if crossed.size else None,
        hold_before_release_ms=float(step*1000*np.cumprod(above[before][::-1]).sum()),
        below_40_after_release_ms=float((times[after[0]]-RELEASE)*1000) if len(after) else None,
        max_arm_N=float(normal.max()), steady_arm_Nm=float(reaction[steady].mean()),
        arm_contact_ms=float(step*1e3*np.count_nonzero(normal > 1e-6)),
        max_depth_mm=float(depth.max()), base_shift_mm=float(travel.max()),
        tilt_deg=float(np.rad2deg(tilt.max())),
    )


def run(cell, seed, latched, width=320, factor=1, raised=False, brake=None, capacity=.40):
    name, targets = CASES[cell]
    cabinet = cell == "cabinet-stocked"
    with environment("life/"+cell, observation="proprio", command="joint", hz=20, horizon=1) as (_, env):
        env.reset(seed=seed)
        m, d = env.m, env.d
        original = reset_identity(m, d)
        guard = env.scene.contents
        frame = guard.frame
        start = d.xpos[frame].copy()
        m.opt.timestep /= factor
        dt = m.opt.timestep
        hinge = m.joint(name).id
        used = [m.joint("joint/rotor").id, hinge]
        hand = np.array([m.body(i).name.startswith(("left_", "right_")) for i in m.geom_bodyid])
        panel = {"lock", "rotor", "bolt"} if cabinet else {"lid"}
        moving = np.array([m.body(i).name in panel for i in m.geom_bodyid])
        contacts = set()
        standby = d.ctrl.copy()
        lift = np.zeros_like(standby)
        if raised:
            # A bench clearance control. Lift both arms before the opening
            # sweep, with the same displacement for all layouts.
            for i, jid in enumerate(m.actuator_trnid[:, 0]):
                name = m.joint(jid).name
                if name.endswith(("_j2", "_j3")):
                    lift[i] = -.19 if name.endswith("_j2") else .19
            if (np.count_nonzero(lift) != 4 or np.any(standby + lift < m.actuator_ctrlrange[:, 0])
                    or np.any(standby + lift > m.actuator_ctrlrange[:, 1])):
                raise ValueError("Unsupported arm or lift")
        qid, vid = m.jnt_qposadr[used], m.jnt_dofadr[used]
        if brake is not None:
            if cabinet:
                raise ValueError("Friction study is for a horizontal lid shaft")
            # Swap the dry moment after settling. Copy the existing rotor's
            # friction compliance, preserving the original lid damping.
            m.dof_frictionloss[vid[1]] = BRAKES[brake]
            m.dof_solref[vid[1]] = m.dof_solref[vid[0]]
            m.dof_solimp[vid[1]] = m.dof_solimp[vid[0]]
        if np.any(d.qfrc_applied) or np.any(d.xfrc_applied):
            raise ValueError("Unexpected external load at reset")
        views = []
        rows = np.empty((round(DURATION/dt), len(COLUMNS)))
        history = np.empty((len(rows), m.nq))
        losses = np.empty(len(rows)) if brake is not None else None
        sample = {round(t/dt) for t in (0, .80, 1.35, 1.75, 2.5, RELEASE, RELEASE+.35, DURATION-dt)}
        for k in range(len(rows)):
            t = k*dt
            q, v = d.qpos[qid], d.qvel[vid]
            history[k] = d.qpos
            if raised:
                d.ctrl[:] = standby + ramp(t, .02, .74)*lift
            rotor, effort = drive(t, q, v, latched, cabinet, capacity)
            d.qfrc_applied[vid] = [rotor, effort]
            # Kinematics and contacts after mj_step correspond to the pose
            # BEFORE integration. Observe those and the stored pre-step q.
            bolt = -1e3*d.joint("joint/bolt").qpos[0] if cabinet else 0.
            mj.mj_step(m, d)
            if losses is not None:
                mask = ((d.efc_type == mj.mjtConstraint.mjCNSTR_FRICTION_DOF) & (d.efc_id == vid[1]))
                losses[k], = d.efc_force[mask]
            guard.observe(m, d)
            shift = np.linalg.norm(d.xpos[frame]-start)*1e3
            tilt = np.arccos(np.clip(d.xmat[frame, 8], -1., 1.))
            depth = -1e3*min(0., d.contact.dist.min(initial=0.))
            reaction = robot_interaction(m, d, hinge, hand, moving, contacts)
            rows[k] = (t, *q, rotor, effort, gravity(m, d, hinge), v[1], depth, shift, tilt, bolt, *reaction)
            if width and k in sample:
                views.append(dict(step=k, time_s=t, opening_deg=float(np.rad2deg(q[1])),
                                  head=exposure(m, d, targets, width)))
        if not np.isfinite(rows).all() or d.warning.number.any():
            raise ValueError("Solver warnings or invalid observations")
        result = dict(cell=cell, seed=seed, latched=latched, width=width, step_s=dt,
                      raised=raised, contact_pairs=sorted(contacts), lift=lift.tolist(),
                      hinge_capacity_Nm=capacity,
                      initial=original, model=env.manifest["model_sha"], steps=len(rows),
                      trace_sha256=sha256(rows.data).hexdigest(), q_sha256=sha256(history.data).hexdigest(),
                      contents=targets, retained=guard.retained.tolist(), off_desk=guard.off_desk.tolist(),
                      views=views, metrics=summarize(rows))
        if losses is not None:
            after = rows[:, 0] >= RELEASE
            work = dt*float(losses @ rows[:, 6])
            if not np.isfinite(work) or work > 1e-6 or abs(losses).max() > BRAKES[brake] + 1e-8:
                raise ValueError("Passive hinge bound violated")
            result["brake"] = dict(
                grade=brake, rated_Nm=BRAKES[brake], viscous_Nms=float(m.dof_damping[vid[1]]),
                solref=m.dof_solref[vid[1]].tolist(), solimp=m.dof_solimp[vid[1]].tolist(),
                peak_Nm=float(abs(losses).max()), friction_work_mJ=1000*work,
                release_change_deg=float(np.rad2deg(np.diff(rows[after, 2]).sum())),
                holds_40=bool(np.all(rows[after, 2] >= np.deg2rad(40.))),
            )
        return result, rows, history


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--cells", nargs="+", choices=CASES, default=list(CASES))
    p.add_argument("--seeds", nargs="+", type=int, default=[4, 13])
    p.add_argument("--width", type=int, choices=[0, 320, 640], default=320)
    p.add_argument("--factors", type=int, nargs="+", choices=[1, 2, 4], default=[1])
    p.add_argument("--clearance-control", action="store_true",
                   help="Also repeat each opened run with a fixed arm lift")
    args = p.parse_args()
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    for seed in args.seeds:
        for factor in args.factors:
            for cell in args.cells:
                cases = [(True, False), (False, False)]
                if args.clearance_control:
                    cases.append((False, True))
                for latched, raised in cases:
                    key = f"{cell}-{seed}-{factor}-{'closed' if latched else 'rotated'}"
                    if raised:
                        key += "-clear"
                    result, trace, q = run(cell, seed, latched, args.width, factor, raised)
                    with (out/(key+".npz")).open("xb") as data:
                        np.savez_compressed(data, trace=trace, columns=COLUMNS, q=q)
                    with (out/(key+".json")).open("x") as file:
                        json.dump(result, file, indent=2, allow_nan=False)
                    print(key, result["metrics"], result["retained"], flush=True)


if __name__ == "__main__":
    main()
