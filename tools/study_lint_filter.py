"""Check two lower lint-filter supports independently of the upper snap.

The robot uses a precomputed trajectory. Only after its unmodified report do
isolated state copies receive a virtual, tension-only corner pull. No probe
state, force or alternative predicate is returned to the benchmark.
"""

import argparse
import json
from contextlib import closing
from copy import copy
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim

KEY = "life/lint-filter"
HZ = 50
INTACT = ("normal", "miss", "shallow", "skew", "roll")
# Nominal overlap with the entering edge of the left slot, in millimetres.
LAPS = {
    "lap300um": 0.3,
    "lap100um": 0.1,
    "lap50um": 0.05,
    "edge": 0.0,
    "gap50um": -0.05,
    "gap100um": -0.1,
}
DEFECTS = ("lip0", "lip1", "short0", "short1", "both", "nose", *LAPS)
CASES = INTACT + DEFECTS
SEEDS = (37, 53, 79, 101)
# Post-integration pose, then pre-integration coordinates and forces.
FIELDS = (
    "x_m",
    "y_m",
    "z_m",
    "qw",
    "qx",
    "qy",
    "qz",
    "travel_mm",
    "pre_travel_mm",
    "lock_z_mm",
    "catch_y_N",
    "nose_N",
    "finger_down_N",
    "finger_N",
    "toe0_lip_N",
    "toe1_lip_N",
    "overlap_mm",
    "toe0_normal_down_N",
    "toe1_normal_down_N",
    "toe0_normal_horizontal_N",
    "toe1_normal_horizontal_N",
    "toe0_total_down_N",
    "toe1_total_down_N",
    "target_mm",
    "pull_N",
)
CORNERS = np.array([[x, y, 0.0] for x in (-18.0, 18.0) for y in (-41.0, 41.0)])
PROBES = (
    ("idle", 0, 0.0),
    ("left", -1, 2.5),
    ("right", 1, 2.5),
    ("left_short", -1, 2.0),
    ("right_short", 1, 2.0),
)
PROOF_S = 0.53
HOLD = (0.14, 0.18)


def study_case(case):
    """Compile defect controls on a new scene tree, before the initial settle."""
    from milli_living import Case, task
    from milli_living.laundry import Laundry

    if case in INTACT:
        return task(KEY, "ac")
    if case not in DEFECTS:
        raise ValueError(case)

    class Defect(Laundry):
        def assemble(self, root):
            super().assemble(root)
            if case.startswith("short") or case in LAPS:
                # Keep the base at y=-42.11 mm and the total frame inertia
                # fixed. The two short controls remove 6.39 mm at the toe.
                side = 0 if case in LAPS else int(case[-1])
                toe = root.find(f".//geom[@name='frame/toe{side}']")
                x = toe.get("pos").split()[0]
                tip = -44.225 - LAPS.get(case, -0.725)
                toe.set("pos", f"{x} {(tip - 42.11) * 0.0005:.12f} 0.00351")
                toe.set("size", f"0.003275 {(-42.11 - tip) * 0.0005:.12f} 0.001455")
            elif case == "nose":
                latch = root.find(".//body[@name='latch']")
                latch.remove(latch.find("geom[@name='catch/nose']"))
            else:
                washer = root.find(".//body[@name='washer']")
                for name in ("lip0", "lip1") if case == "both" else (case,):
                    washer.remove(washer.find(f"geom[@name='slot/{name}']"))

    class Fixture(Case):
        scene = Defect

    return Fixture(KEY, "ac")


def plan_for(env, case):
    from milli_living.reference import blend, filter_path
    from milli_living.roster import yaw

    plan = filter_path(
        env.scene,
        env.d,
        env.arms,
        hz=HZ,
        fault="miss" if case == "miss" else "",
        height=0.0012 if case == "shallow" else -0.00012,
    )
    u = np.array(plan.commands)
    phases = np.array(plan.phases)
    if case in ("skew", "roll"):
        # Rotate about the nominal left toe. Share the entire pickup, blend
        # the perturbation in on transfer and remove it during withdrawal.
        arm = env.arms[-1]
        q = u[:, -1 - len(arm.low) : -1]
        start, end = map(plan.phases.index, ("tilt", "withdraw"))
        approach, retreat = map(plan.phases.count, ("tilt", "withdraw"))
        basis = yaw(env.scene.angle)
        origin = 0.001 * (env.scene.center + basis @ [-12.5, -46.0, 3.4])
        axis, angle = ("z", 1.5) if case == "skew" else ("y", -8.0)
        for i in range(start, len(u)):
            t = blend(min(1.0, (i - start + 1) / approach))
            if i >= end:
                t *= 1 - blend(min(1.0, (i - end + 1) / retreat))
            if t > 0:
                p, r = arm.at(q[i])
                rot = (
                    basis
                    @ Rotation.from_euler(axis, angle * t, degrees=True).as_matrix()
                    @ basis.T
                )
                q[i] = arm.solve(origin + rot @ (p - origin), rot @ r, q[i - 1])
            if np.max(np.abs(q[i] - q[i - 1])) > 4.6 / HZ:
                raise ValueError(f"discontinuous {case} motion")
    if not all(env.action_space.contains(x) for x in u):
        raise ValueError("actuator range exceeded")
    return u, phases


def bearing_area(face, half):
    """Projected area (mm²) of an oriented toe top below the lip underside.

    Clip the actual face against the lip footprint and lower plane. No load
    can be inferred from this area alone: an unloaded slot has a vertical gap.
    """
    poly = list(face)
    for axis, sign, bound in (
        (0, 1, half[0]),
        (0, -1, half[0]),
        (1, 1, half[1]),
        (1, -1, half[1]),
        (2, 1, -half[2]),
    ):
        if len(poly) < 3:
            return 0.0
        new = []
        for a, b in zip(poly, poly[1:] + poly[:1]):
            da, db = sign * a[axis] - bound, sign * b[axis] - bound
            if da <= 0:
                new.append(a)
            if (da <= 0) != (db <= 0):
                new.append(a + (b - a) * da / (da - db))
        poly = new
    if len(poly) < 3:
        return 0.0
    x, y = np.asarray(poly)[:, :2].T
    return float(abs(x @ np.roll(y, 1) - y @ np.roll(x, 1)) / 2)


def projected_support(m, d):
    areas = []
    signs = np.array([[-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]])
    for i in range(2):
        lid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f"slot/lip{i}")
        if lid < 0:
            areas.append(0.0)
            continue
        toe = m.geom(f"frame/toe{i}")
        points = (signs * toe.size) @ d.geom_xmat[toe.id].reshape(3, 3).T + d.geom_xpos[toe.id]
        local = (points - d.geom_xpos[lid]) @ d.geom_xmat[lid].reshape(3, 3)
        areas.append(bearing_area(local * 1000, m.geom_size[lid] * 1000))
    return areas


class Observer:
    """Read each original solver sample without changing commands or forces."""

    extra_fields = ()

    def __init__(self, env):
        from milli_living.finger_contact import finger_bodies

        m, d = env.m, env.d
        self.body = m.body("filter").id
        self.weight = float(m.body_mass[self.body] * abs(m.opt.gravity[2]))
        self.catch = m.body("latch").id
        self.hand = finger_bodies(m, env.arms)
        self.frame = m.joint("filter/free").qposadr[0]
        self.slide = m.joint("catch/travel").qposadr[0]
        joint = m.joint("catch/travel")
        self.mass = m.body_mass[self.catch]
        self.damping = m.dof_damping[joint.dofadr[0]]
        self.stiffness = m.jnt_stiffness[joint.id]
        self.rest = m.qpos_spring[self.slide]
        self.limits = 1000 * joint.range
        self.origin = d.body("washer").xpos.copy()
        self.basis = d.body("washer").xmat.copy().reshape(3, 3)
        self.lock = m.geom("frame/lock").id
        self.nose = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "catch/nose")
        self.toes = {m.geom(f"frame/toe{i}").id: i for i in range(2)}
        self.lips = [mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, f"slot/lip{i}") for i in range(2)]
        self.wrench = np.empty(6)

    def sample(self, m, d, row):
        row[:7] = d.qpos[self.frame : self.frame + 7]
        row[7] = 1000 * d.qpos[self.slide]
        row[8] = 1000 * (
            (d.xpos[self.catch] - self.origin) @ self.basis[:, 1] - m.body_pos[self.catch, 1]
        )
        row[9] = 1000 * (d.geom_xpos[self.lock, 2] - self.origin[2])
        bodies = m.geom_bodyid
        for k, (a, b) in enumerate(d.contact.geom):
            if bodies[a] != self.body and bodies[b] != self.body:
                continue
            g, other, sign = (a, b, -1) if bodies[a] == self.body else (b, a, 1)
            c = d.contact[k]
            row[16] = max(row[16], -1000 * c.dist)
            if c.efc_address < 0:
                continue
            mj.mj_contactForce(m, d, k, self.wrench)
            if g in self.toes and self.lips[self.toes[g]] == other:
                i = self.toes[g]
                row[14 + i] += self.wrench[0]
                # Friction against a vertical edge can resist a pull even
                # though the retaining surface no longer bears on the toe.
                row[17 + i] -= sign * c.frame[2] * self.wrench[0]
                row[19 + i] += np.hypot(c.frame[0], c.frame[1]) * self.wrench[0]
                row[21 + i] -= sign * (c.frame.reshape(3, 3)[:, 2] @ self.wrench[:3])
            elif bodies[other] == self.catch or bodies[other] in self.hand:
                # MuJoCo's contact frame reports the force on the second geom.
                force = sign * (c.frame.reshape(3, 3).T @ self.wrench[:3])
                if bodies[other] == self.catch:
                    row[10] -= force @ self.basis[:, 1]
                    if other == self.nose:
                        row[11] += self.wrench[0]
                else:
                    row[12] -= force[2]
                    row[13] += self.wrench[0]

    def balance(self, a, dt):
        """Check the contact sign and sample times on the free slide.

        Between its stops only filter contact, the preloaded spring and
        the implicitly integrated damper drive this horizontal slider.
        """
        q = a[1:, 8]
        free = (q > self.limits[0] + 0.02) & (q < self.limits[1] - 0.02)
        if not free.any():
            return None
        speed = (a[:, 7] - a[:, 8]) * 0.001 / dt
        inertia = self.mass * np.diff(speed) / dt
        predicted = inertia + self.damping * speed[1:] + self.stiffness * (q * 0.001 - self.rest)
        residual = np.abs(predicted - a[1:, 10])[free].max()
        if residual > 1e-6:
            raise ValueError("slide contact force does not balance its equation of motion")
        return float(residual)


def integration_state(m, d):
    flag = mj.mjtState.mjSTATE_INTEGRATION
    values = np.empty(mj.mj_stateSize(m, flag))
    mj.mj_getState(m, d, values, flag)
    return values


def pull_targets(stroke, dt):
    t = dt * np.arange(round(PROOF_S / dt))
    ramp = np.clip(np.minimum((t - 0.04) / 0.08, (0.26 - t) / 0.08), 0.0, 1.0)
    return 0.5 * stroke * (1 - np.cos(np.pi * ramp))


def proof(m, state, observe, side, stroke):
    """Tension-only Kelvin-Voigt pull, from exactly the same released state."""
    d = mj.MjData(m)
    mj.mj_setState(m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
    mj.mj_forward(m, d)
    body, q = observe.body, observe.frame
    if np.any(d.xfrc_applied):
        raise ValueError("expected an unaided endpoint")
    dt = m.opt.timestep
    point = 0.001 * np.array([18.0 * side, -41.0, 8.82])
    lever = point - m.body_ipos[body]
    start = last = d.xpos[body, 2] + d.xmat[body].reshape(3, 3)[2] @ point
    limit = 2 * observe.weight
    samples = np.zeros((round(PROOF_S / dt), len(FIELDS)))
    rot = np.empty(9)
    for target_mm, row in zip(pull_targets(stroke, dt), samples, strict=True):
        target = 0.001 * target_mm
        mj.mju_quat2Mat(rot, d.qpos[q + 3 : q + 7])
        R = rot.reshape(3, 3)
        z = d.qpos[q + 2] + R[2] @ point
        force = 500 * (target + start - z) - 4 * (z - last) / dt
        load = float(np.clip(force, 0.0, limit)) if side and target > 0 else 0.0
        last = z
        d.xfrc_applied[body, :3] = (0.0, 0.0, load)
        d.xfrc_applied[body, 3:] = np.cross(R @ lever, d.xfrc_applied[body, :3])
        mj.mj_step(m, d)
        observe.sample(m, d, row)
        row[-2:] = target_mm, load
    if d.warning.number.any() or not np.isfinite(samples).all():
        raise ValueError("invalid proof continuation")
    return samples


def poses(samples, observer):
    xyz = 1000 * ((samples[:, :3] - observer.origin) @ observer.basis)
    rotation = observer.basis.T @ Rotation.from_quat(samples[:, [4, 5, 6, 3]]).as_matrix()
    heights = xyz[:, 2, None] + rotation[:, 2] @ CORNERS.T
    # Reconstruct precisely the nominal marker positions used by Laundry,
    # even on a shortened foot. Real projected areas are a separate measure.
    markers = np.array([[-12.5, -46.0, 3.51], [12.5, -46.0, 3.51]])
    toe = xyz[:, None, :] + markers @ rotation.transpose(0, 2, 1)
    under = (
        (np.abs(toe[:, :, 0] - markers[:, 0]) < 0.64)
        & (toe[:, :, 1] > -46.97)
        & (toe[:, :, 1] < -44.86)
        & (toe[:, :, 2] > 2.89)
        & (toe[:, :, 2] < 4.81)
    )
    return xyz, heights, under


def proof_metrics(branch, observer, dt, side, stroke):
    if branch.shape != (round(PROOF_S / dt), len(FIELDS)) or not np.isfinite(branch).all():
        raise ValueError("incomplete controlled pull")
    if np.max(branch[:, 13]) > 1e-6:
        raise ValueError("the robot recontacted the filter during a pull")
    np.testing.assert_allclose(branch[:, -2], pull_targets(stroke, dt), rtol=0.0, atol=1e-12)
    if np.any(branch[branch[:, -2] == 0, -1]) or not np.all(
        (branch[:, -1] >= 0) & (branch[:, -1] <= 2 * observer.weight)
    ):
        raise ValueError("invalid pull force")
    xyz, h, under = poses(branch, observer)
    final = slice(-round(0.15 / dt), None)
    if np.any(branch[final, -2:]):
        raise ValueError("probe still active in recovery window")
    hold = slice(*(round(t / dt) for t in HOLD))
    ready = (
        np.max(np.abs(h[final])) < 0.35
        and np.all(under[final])
        and np.max(np.abs(branch[final, 7])) < 0.18
        and np.max(np.abs(xyz[final, 1])) < 0.51
    )
    i = int(side > 0)
    return {
        "hold_pull_N": float(branch[hold, -1].mean()),
        "hold_lip_N": float(branch[hold, 14 + i].mean()),
        "normal_down_N": float(branch[hold, 17 + i].mean()),
        "normal_horizontal_N": float(branch[hold, 19 + i].mean()),
        "total_down_N": float(branch[hold, 21 + i].mean()),
        "hold_other_lip_N": float(branch[hold, 15 - i].mean()),
        "peak_corner_mm": float(h[:, 2 * i].max()),
        "recovered": bool(ready),
        "recovery_max_mm": float(np.abs(h[final]).max()),
        "end_corners_mm": h[-1].tolist(),
    }


def load_bearing(area, result):
    """Require projected overlap and predominantly downward normal force."""
    return area > 0 and result["normal_down_N"] > max(0.01, result["normal_horizontal_N"])


def summarize(arrays, report, observer, areas):
    dt = report["dt"]
    stride, measure = round(1 / (HZ * dt)), round(0.002 / dt)
    a = arrays["samples"]
    if a.shape != (report["ticks"], len(FIELDS)) or len(a) % stride or not np.isfinite(a).all():
        raise ValueError("invalid seating record")
    # Rigid transforms used by mj_step precede its integration. Adjacent
    # samples give an independent alignment check across all control updates.
    np.testing.assert_allclose(a[1:, 8], a[:-1, 7], atol=1e-9, rtol=0.0)
    xyz, h, under = poses(a, observer)
    np.testing.assert_allclose(xyz[-1], report["offset_mm"], atol=1e-8, rtol=0.0)
    np.testing.assert_allclose(h[-1], report["corner_heights_mm"], atol=1e-8, rtol=0.0)
    if under[-1].tolist() != report["hooks"] or a[-1, 7] != report["travel_mm"]:
        raise ValueError("terminal markers or slider mismatch")
    # The inter-arm collision control can end below the TCP height gate.
    # Keep that invalid trajectory. Pulls still require zero robot contact.
    if (not report["released"] and report["geometry"]["valid"]) or report["strict"] != bool(
        report["task_complete"] and report["geometry"]["valid"]
    ):
        raise ValueError("inconsistent original report")
    if report["strict"]:
        last = np.arange(len(a) - 1, len(a) - 1 - round(0.15 / dt), -measure)
        if not (
            report["stable_s"] >= 0.15
            and under[last].all()
            and np.abs(h[last]).max() < 0.35
            and np.abs(a[last, 7]).max() < 0.18
            and np.abs(xyz[last, 1]).max() < 0.51
        ):
            raise ValueError("missing original dwell")
    peak = int(a[:, 7].argmax())
    outside = np.flatnonzero(np.abs(a[:, 7]) >= 0.18)
    rebound = None
    if a[peak, 7] > 0.43 and len(outside) and len(a) - outside[-1] - 1 >= round(0.15 / dt):
        rebound = float((outside[-1] + 1 - peak) * dt * 1000)
    pressure = np.repeat(np.isin(arrays["phases"], ["seat", "no_engagement"]), stride)[: len(a)]
    pull = {}
    for name, side, stroke in PROBES:
        pull[name] = proof_metrics(arrays[name], observer, dt, side, stroke)
        if side:
            pull[name + "_fine"] = proof_metrics(
                arrays[name + "_fine"], observer, dt / 2, side, stroke
            )

    # Diagnostic only. A lower foot bearing load cannot prove upper closure.
    def supports(suffix):
        return [
            load_bearing(areas[i], pull[name + suffix]) for i, name in enumerate(("left", "right"))
        ]

    supported = supports("")
    # Use the first outward solver interval at each deflection. A rapid
    # return stroke can leave the slot without any frame contact.
    curve = []
    for position in (0.2, 0.4, 0.6, 0.8):
        ii = np.flatnonzero((a[:, 8] < position) & (a[:, 7] >= position))
        if len(ii):
            i = int(ii[0])
            curve.append([position, i, *a[i, [8, 7, 9, 10]].tolist()])
    return {
        "strict": report["strict"],
        "geometry_valid": report["geometry"]["valid"],
        "stable_s": report["stable_s"],
        "hooks": report["hooks"],
        "latched": report["latched"],
        "pressed": report["pressed"],
        "released": report["released"],
        "flush": report["flush"],
        "corners_mm": report["corner_heights_mm"],
        "peak_gated_mm": report["peak_travel_mm"],
        "peak_raw_mm": float(a[peak, 7]),
        "final_mm": float(a[-1, 7]),
        "rebound_ms": rebound,
        "peak_catch_y_N": float(a[:, 10].max()),
        "free_slide_residual_N": observer.balance(a, dt),
        "outward_crossings": curve,
        "peak_nose_N": float(a[:, 11].max()),
        "catch_work_mJ": float(a[:, 10] @ (a[:, 7] - a[:, 8])),
        "peak_finger_down_N": float(a[pressure, 12].max()),
        "peak_overlap_mm": float(a[:, 16].max()),
        "one_marker_ms": int(
            measure * dt * 1000 * np.count_nonzero(under[measure - 1 :: measure].sum(axis=1) == 1)
        ),
        "area_mm2": areas,
        "supported": supported,
        "supported_short": supports("_short"),
        "supported_fine": supports("_fine"),
        "supported_short_fine": supports("_short_fine"),
        "weight_N": observer.weight,
        "above_weight": [
            pull[name]["hold_pull_N"] > observer.weight for name in ("left", "right")
        ],
        "pulls": pull,
        "proof_pass": bool(
            report["strict"]
            and all(supported)
            and all(pull[name]["recovered"] for name in ("idle", "left", "right"))
        ),
    }


def acquire(env, commands, phases, observer):
    env.reset()
    model = env.m
    stride = round(1 / (HZ * model.opt.timestep))
    samples = np.zeros((len(commands) * stride, len(FIELDS)))
    original = env.collision.substep

    def record(m, d):
        original(m, d)
        observer.sample(m, d, samples[env.collision.steps - 1])

    env.collision.substep = record
    for u in commands:
        _, _, done, cut, _ = env.step(u)
        if done or cut:
            break
    report = env.report()
    state = integration_state(model, env.d)
    arrays = {
        "commands": commands,
        "phases": phases,
        "samples": samples[: env.collision.steps],
        "state": state,
    }
    # Halve the time step only on the independent continuation model.
    fine = copy(model)
    fine.opt.timestep *= 0.5
    for name, side, stroke in PROBES:
        arrays[name] = proof(model, state, observer, side, stroke)
        if side:
            arrays[name + "_fine"] = proof(fine, state, observer, side, stroke)
    if model.opt.timestep != report["dt"] or not np.array_equal(
        integration_state(model, env.d), state
    ):
        raise ValueError("continuations changed the original model or state")
    return report, arrays


def matched(out, seed, case, arrays, report):
    dt = report["dt"]
    if case == "normal":
        return
    baseline = out / f"{seed}-normal.npz"
    with np.load(baseline, allow_pickle=False) as ref:
        if case in DEFECTS:
            if not (
                np.array_equal(arrays["phases"], ref["phases"])
                and np.array_equal(arrays["commands"], ref["commands"])
            ):
                raise ValueError("defect arms received different commands")
        else:
            phase = {"miss": "under_lips", "shallow": "seat"}.get(case, "tilt")
            i = arrays["phases"].tolist().index(phase)
            j = i * round(1 / (HZ * dt))
            if not (
                np.array_equal(arrays["commands"][:i], ref["commands"][:i])
                and np.array_equal(arrays["samples"][:j], ref["samples"][:j])
            ):
                raise ValueError("unmatched approach")


def trial(out, seed, case, verify=False):
    with closing(study_case(case).open("proprio", "joint", hz=HZ)) as env:
        env.prepare(seed)
        plan, phases = plan_for(env, case)
        observer = Observer(env)
        return record_trial(out, seed, case, verify, env, plan, phases, observer, matched)


def record_trial(out, seed, case, verify, env, plan, phases, observer, validate):
    """Shared replay and state checks for the original and corrective motions."""
    archive = out / f"{seed}-{case}.npz"
    log = archive.with_suffix(".json")
    if not verify and (archive.exists() or log.exists()):
        raise FileExistsError(archive)
    stamp = {
        "seed": seed,
        "case": case,
        "hz": HZ,
        "fields": list(FIELDS),
        "model_sha": env.manifest["model_sha"],
        "simulator": mj.__version__,
    }
    if observer.extra_fields:
        stamp["extra_fields"] = list(observer.extra_fields)
    if verify:
        record = json.loads(log.read_text())
        if (
            any(record[k] != v for k, v in stamp.items())
            or record["sha256"] != sha256(archive.read_bytes()).hexdigest()
        ):
            raise ValueError("model or trace identity mismatch")
        with np.load(archive, allow_pickle=False) as f:
            arrays = dict(f)
        if not (
            np.array_equal(plan, arrays["commands"]) and np.array_equal(phases, arrays["phases"])
        ):
            raise ValueError("control mismatch")
        report = record["report"]
    else:
        report, arrays = acquire(env, plan, phases, observer)
        if observer.extra_fields:
            arrays["extra"] = observer.extra[: report["ticks"]]
    d = mj.MjData(env.m)
    mj.mj_setState(env.m, d, arrays["state"], mj.mjtState.mjSTATE_INTEGRATION)
    mj.mj_forward(env.m, d)
    np.testing.assert_array_equal(
        d.qpos[observer.frame : observer.frame + 7], arrays["samples"][-1, :7]
    )
    summary = summarize(arrays, report, observer, projected_support(env.m, d))
    summary.update(validate(out, seed, case, arrays, report) or {})
    if verify:
        if summary != record["summary"]:
            raise ValueError("summary mismatch")
    else:
        with archive.open("xb") as stream:
            np.savez_compressed(stream, **arrays)
        stamp.update(
            report=report, summary=summary, sha256=sha256(archive.read_bytes()).hexdigest()
        )
        with log.open("x", encoding="utf-8") as stream:
            json.dump(stamp, stream, indent=2, allow_nan=False)
    return summary


def index_row(out, seed, case, result):
    """Smaller public index. Preserve full precision in the per-run files."""
    row = {"seed": seed, "case": case, **result}
    archive = out / f"{seed}-{case}.npz"
    record = json.loads(archive.with_suffix(".json").read_text())
    row.update({k: record[k] for k in ("model_sha", "simulator", "sha256")})
    # Publish pose and load trace identities separately from the continuations.
    # In particular, removing an unloaded lip can leave every seating sample
    # unchanged, while subsequent corner pulls give quite different readings.
    with np.load(archive, allow_pickle=False) as trace:
        for field in ("commands", "samples"):
            row[field + "_sha256"] = sha256(trace[field].tobytes()).hexdigest()
    pulls = row.pop("pulls")
    row["idle_recovered"] = pulls["idle"]["recovered"]
    keys = (
        "hold_pull_N",
        "hold_lip_N",
        "normal_down_N",
        "normal_horizontal_N",
        "total_down_N",
        "peak_corner_mm",
        "recovered",
        "recovery_max_mm",
    )
    for name, suffix in (
        ("full", ""),
        ("fine", "_fine"),
        ("short", "_short"),
        ("short_fine", "_short_fine"),
    ):
        row[name] = {
            key: [pulls[side + suffix][key] for side in ("left", "right")] for key in keys
        }
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seeds", nargs="+", type=int, default=SEEDS)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--index", type=Path, help="New JSONL file of per-trial summaries")
    args = parser.parse_args()
    out = args.out.resolve()
    if not args.verify:
        out.mkdir(parents=True, exist_ok=True)
    rows = []
    with milli_sim.session():
        for seed in args.seeds:
            cases = list(dict.fromkeys(args.cases))
            if "normal" in cases or not (out / f"{seed}-normal.npz").exists():
                cases = ["normal", *(case for case in cases if case != "normal")]
            for case in cases:
                result = trial(out, seed, case, args.verify)
                print(
                    seed,
                    case,
                    result["strict"],
                    result["supported"],
                    result["proof_pass"],
                    flush=True,
                )
                if args.index:
                    rows.append(index_row(out, seed, case, result))
    if args.index:
        with args.index.open("x", encoding="utf-8") as f:
            for row in rows:
                print(json.dumps(row, allow_nan=False, separators=(",", ":")), file=f)


if __name__ == "__main__":
    main()
