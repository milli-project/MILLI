"""Press the upper crossbar with an actual AC-One pad after a failed insertion.

This is an open-loop engineering trajectory. Geometry is used only to plan
the commands or evaluate the recorded forces. The simulator's original
contact and mesh checks run unchanged, even on the self-collision control.
"""

import argparse
import json
from contextlib import closing
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim
from tools import study_lint_filter as bench

# Nominal height of lowest pad point above the seated rail, in mm.
OFFSETS = {"press": 1.2, "hover": 2.6, "graze": 1.8, "unparked": 1.2, "broken": 1.2}
CASES = tuple(OFFSETS)


def plan_for(env, case, tilt=-8.0):
    from milli_living.reference import filter_path, pad_cloud
    from milli_living.roster import yaw

    plan = filter_path(env.scene, env.d, env.arms, bench.HZ, height=0.0012)
    left, right = env.arms
    basis = yaw(env.scene.angle)
    # The upright return violates a right-arm joint limit on seed 37.
    rot = Rotation.from_euler("y", tilt, degrees=True).as_matrix()
    orient = basis @ rot @ basis.T @ plan.xyz[1][1]
    gap = 3.0
    cloud = pad_cloud(env.d, right, opening=gap) @ orient.T @ basis
    z = cloud[:, 2].min()
    bottom = cloud[cloud[:, 2] < z + 3.0]
    # Seat the pad's forward edge on the 3.02 mm rail, away from the latch.
    y = 41.0 - bottom[:, 1].max()

    def target(height):
        return 0.001 * (env.scene.center + basis @ [0.0, y, 8.82 - z + height])

    # Keep the same time budget for both standby postures.
    park = plan.xyz[0][0] + [0.0, 0.080, 0.0] if case != "unparked" else None
    plan.move(left, "park", 0.80, park)
    plan.move(right, "aim", 0.92, target(42.0), orient, 0.001 * gap)
    plan.move(right, "lower", 0.56, target(4.0))
    plan.move(right, "repress", 0.52, target(OFFSETS[case]))
    plan.move(right, "stay", 0.12)
    plan.move(right, "lift", 0.68, target(54.0))
    plan.move(right, "rest", 0.34)
    if len(plan.commands) > env.protocol.horizon or not all(
        env.action_space.contains(u) for u in plan.commands
    ):
        raise ValueError("invalid corrective motion")
    return np.array(plan.commands), np.array(plan.phases)


class PadContact(bench.Observer):
    """Separate fingertip forces from shells, fixtures and latch bypasses."""

    extra_fields = (
        "right_pad_rail_N",
        "rail_down_N",
        "rail_shear_N",
        "rail_x_Nmm",
        "rail_y_Nmm",
        "rail_z_Nmm",
        "any_finger_latch_N",
        "guard_N",
        "other_finger_contact_N",
    )

    def __init__(self, env, plan, controls):
        super().__init__(env)
        self.controls = controls
        self.main = env.d
        self.collision = env.collision
        self.pads = {p for arm in env.arms for p in arm.pads}
        self.right = set(env.arms[-1].pads)
        self.rail = env.m.geom("frame/end1").id
        stride = round(1 / (bench.HZ * env.m.opt.timestep))
        self.extra = np.zeros((len(plan) * stride, len(self.extra_fields)))

    def sample(self, m, d, row):
        super().sample(m, d, row)
        if d is not self.main:  # exclude isolated corner-pull continuations
            return
        contact = self.extra[self.collision.steps - 1]
        bodies = m.geom_bodyid
        for k, (a, b) in enumerate(d.contact.geom):
            if bodies[a] not in self.hand and bodies[b] not in self.hand:
                continue
            finger, other, sign = (a, b, 1) if bodies[a] in self.hand else (b, a, -1)
            c = d.contact[k]
            if c.efc_address < 0:
                continue
            mj.mj_contactForce(m, d, k, self.wrench)
            normal = self.wrench[0]
            if bodies[other] == self.catch:
                contact[6] += normal
            if bodies[finger] not in self.pads:
                contact[7] += normal
            if bodies[finger] in self.right and other == self.rail:
                local = (c.pos - d.xpos[self.body]) @ d.xmat[self.body].reshape(3, 3)
                force = sign * (c.frame.reshape(3, 3).T @ self.wrench[:3])
                contact[0] += normal
                contact[1] -= force[2]
                contact[2] += np.hypot(self.wrench[1], self.wrench[2])
                contact[3:6] += 1000 * normal * local
            else:
                contact[8] += normal

    def validate(self, out, seed, case, arrays, report):
        dt = report["dt"]
        stride = round(1 / (bench.HZ * dt))
        end = arrays["phases"].tolist().index("park")
        start = end * stride
        prefix = arrays["samples"][:start]
        control = self.controls / f"{seed}-shallow.npz"
        stamp = json.loads(control.with_suffix(".json").read_text())
        if stamp["sha256"] != sha256(control.read_bytes()).hexdigest():
            raise ValueError("corrupt shallow control")
        with np.load(control, allow_pickle=False) as original:
            for key in ("commands", "phases"):
                np.testing.assert_array_equal(arrays[key][:end], original[key])
            same = np.array_equal(prefix, original["samples"])
            if case != "broken" and not same:
                raise ValueError("corrective motion changed the insertion")
        if stamp["report"]["strict"] or not stamp["report"]["released"]:
            raise ValueError("expected a released shallow failure")
        if case != "press":
            with np.load(out / f"{seed}-press.npz", allow_pickle=False) as ref:
                np.testing.assert_array_equal(arrays["phases"], ref["phases"])
                if case == "unparked":
                    # AC-One right arm must receive exactly the same controls.
                    np.testing.assert_array_equal(
                        arrays["commands"][:, -7:], ref["commands"][:, -7:]
                    )
                elif case == "broken":
                    np.testing.assert_array_equal(arrays["commands"], ref["commands"])
                else:
                    i = arrays["phases"].tolist().index("repress")
                    np.testing.assert_array_equal(arrays["commands"][:i], ref["commands"][:i])
                    np.testing.assert_array_equal(
                        arrays["samples"][: i * stride], ref["samples"][: i * stride]
                    )
        if (
            arrays["extra"].shape != (report["ticks"], len(self.extra_fields))
            or not np.isfinite(arrays["extra"]).all()
        ):
            raise ValueError("invalid fingertip samples")
        post = arrays["samples"][start:]
        touch = arrays["extra"][start:]
        active = np.flatnonzero(touch[:, 0] > 1e-6)
        point = None
        snap_ms = None
        if len(active):
            point = (touch[:, 3:6].sum(axis=0) / touch[:, 0].sum()).tolist()
            outside = np.flatnonzero(np.abs(post[:, 7]) >= 0.18)
            if len(outside) and len(post) - 1 - outside[-1] >= round(0.15 / dt):
                snap_ms = float((outside[-1] + 1 - active[0]) * 1000 * dt)
        if np.max(touch[:, 8]) < 1e-6:
            np.testing.assert_allclose(post[:, 12:14], touch[:, [1, 0]], atol=1e-6, rtol=0.0)
        geometry = report["geometry"]
        return {
            "shallow_samples_sha256": sha256(prefix.tobytes()).hexdigest(),
            "shallow_match": same,
            "shallow_end_mm": float(prefix[-1, 7]),
            "target_offset_mm": OFFSETS[case],
            "self_contact_ms": geometry["self_contact_steps"] * 1000 * dt,
            "first_violation": geometry["first_violation"],
            "peak_load": geometry["peaks"]["load"],
            "rail_normal_N": float(touch[:, 0].max()),
            "rail_down_N": float(touch[:, 1].max()),
            "rail_shear_N": float(touch[:, 2].max()),
            "rail_down_mNs": float(touch[:, 1].sum() * 1000 * dt),
            "rail_centroid_mm": point,
            "rail_contact_ms": len(active) * 1000 * dt,
            "direct_latch_N": float(touch[:, 6].max()),
            "guard_N": float(touch[:, 7].max()),
            "other_contact_N": float(touch[:, 8].max()),
            "pad_to_snap_ms": snap_ms,
        }


def trial(out, controls, seed, case, verify=False):
    fixture = bench.study_case("lip0" if case == "broken" else "normal")
    with closing(fixture.open("proprio", "joint", hz=bench.HZ)) as env:
        env.prepare(seed)
        plan, phases = plan_for(env, case)
        observer = PadContact(env, plan, controls)
        return bench.record_trial(
            out, seed, case, verify, env, plan, phases, observer, observer.validate
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "--control-from", type=Path, required=True, help="Shallow controls from study_lint_filter"
    )
    parser.add_argument("--seeds", nargs="+", type=int, default=bench.SEEDS)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--verify", action="store_true")
    parser.add_argument("--index", type=Path)
    args = parser.parse_args()
    out, controls = args.out.resolve(), args.control_from.resolve()
    if not args.verify:
        out.mkdir(parents=True, exist_ok=True)
    rows = []
    with milli_sim.session():
        for seed in args.seeds:
            cases = list(dict.fromkeys(args.cases))
            if "press" in cases or not (out / f"{seed}-press.npz").exists():
                cases = ["press", *(case for case in cases if case != "press")]
            for case in cases:
                result = trial(out, controls, seed, case, args.verify)
                print(
                    seed,
                    case,
                    result["strict"],
                    result["proof_pass"],
                    result["rail_down_N"],
                    result["other_contact_N"],
                    flush=True,
                )
                if args.index:
                    rows.append(bench.index_row(out, seed, case, result))
    if args.index:
        with args.index.open("x", encoding="utf-8") as f:
            for row in rows:
                print(json.dumps(row, allow_nan=False, separators=(",", ":")), file=f)


if __name__ == "__main__":
    main()
