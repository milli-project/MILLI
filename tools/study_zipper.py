"""Matched AC-One engineering pulls. Read contacts after each original substep."""

import argparse
import json
from contextlib import closing
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim

HZ = 50
CASES = ("straight", "skew", "open", "short", "unseated", "lever_return", "lever_lift")
FIELDS = (
    "travel_mm",
    "pivot_rad",
    "pin_x_mm",
    "pin_y_mm",
    "fx_N",
    "fy_N",
    "fz_N",
    "block_N",
    "lever_N",
    "other_N",
    "guide_N",
    "guide_overlap_mm",
    "keeper_N",
    "keeper_overlap_mm",
    "tcp_x_mm",
    "tcp_y_mm",
)


def plan_for(env, case):
    from milli_living.reference import blend, zipper_path
    from milli_living.roster import yaw

    plan = zipper_path(
        env.scene, env.d, env.arms, HZ, case if case in ("short", "unseated") else ""
    )
    u = np.array(plan.commands)
    phases = np.array(plan.phases)
    lever = case.startswith("lever")
    if case == "open" or lever:
        # Only the grasp aperture changes. Match the original release endpoint.
        start = plan.phases.index("grasp_tab")
        finish = plan.phases.index("release")
        gap = u[start - 1, -1] if case == "open" else 0.00656
        delta = gap - u[finish - 1, -1]
        n = plan.phases.count("grasp_tab")
        u[start : start + n, -1] = u[start - 1, -1] + (gap - u[start - 1, -1]) * blend(
            np.arange(1, n + 1) / n
        )
        u[start + n : finish, -1] = gap
        n = plan.phases.count("release")
        u[finish : finish + n, -1] += delta * (1 - blend(np.arange(1, n + 1) / n))
    if case == "skew" or lever:
        arm = env.arms[-1]
        # Shift from the fixed crown to the middle of the articulated tab.
        phase, delta = (
            ("pull", [0.005, 0.0, 0.0])
            if case == "skew"
            else ("reach_slider", [0.0, 0.01967, 0.0])
        )
        offset = yaw(env.scene.angle) @ delta
        start = plan.phases.index(phase)
        n = plan.phases.count(phase)
        retreat = plan.phases.index("retreat")
        back_ticks = plan.phases.count("retreat")
        pull = plan.phases.index("pull")
        joints = u[:, -1 - len(arm.low) : -1]
        for i in range(start, len(u)):
            p, R = arm.at(joints[i])
            dx = offset * blend(min(1.0, (i - start + 1) / n))
            if case == "lever_lift" and i >= pull:
                dx[2] += 0.006 * blend(min(1.0, (i - pull + 1) / 16))
            if case in ("lever_return", "lever_lift") and i >= retreat:
                dx *= 1 - blend(min(1.0, (i - retreat + 1) / back_ticks))
            q = arm.solve(p + dx, R, joints[i - 1])
            if np.max(np.abs(q - joints[i - 1])) > 4.6 / HZ:
                raise ValueError(f"discontinuous {case} path")
            joints[i] = q
    return u, phases


def contact_on(contact, target, wrench, local):
    """Force on target geom in fixture coordinates, with MuJoCo pair ordering."""
    sign = -1 if contact.geom[0] == target else 1
    world = contact.frame.reshape(3, 3).T @ wrench[:3]
    return sign * (local @ world)


def instrument(env, samples):
    from milli_living.roster import yaw
    from milli_living.zipper import KEEP, TEETH

    scene, m = env.scene, env.m
    local = yaw(scene.angle).T
    block, lever = (m.geom(name).id for name in ("slider/pull", "pendant/lever"))
    slider = {m.body("slider").id, m.body("pendant").id}
    body = m.geom_bodyid
    types = m.geom_contype
    qidx = [
        m.joint(k).qposadr[0]
        for k in ("slider/travel", "slider/pivot", "tape/across", "tape/along")
    ]
    qidx.extend(scene.links + scene.springs)
    wrench = np.empty(6)
    original = env.collision.substep

    def observe(model, data):
        original(model, data)
        row = samples[env.collision.steps - 1]
        q = data.qpos[qidx]
        row[:4] = q[:4] * [1000, 1, 1000, 1000]
        row[14:16] = (local @ (data.site_xpos[scene.tips[-1]] * 1000 - scene.center))[
            :2
        ]
        row[len(FIELDS) :] = q[4:] * 1000
        for k, (a, b) in enumerate(data.contact.geom):
            if body[a] in slider or body[b] in slider:
                s, other = (a, b) if body[a] in slider else (b, a)
                if body[other] in scene.finger_bodies:
                    mj.mj_contactForce(model, data, k, wrench)
                    row[4:7] += contact_on(data.contact[k], s, wrench, local)
                    row[7 if s == block else 8 if s == lever else 9] += wrench[0]
                    continue
                if types[other] != TEETH:
                    continue
                channel = 10
            elif (types[a], types[b]) in ((TEETH, KEEP), (KEEP, TEETH)):
                channel = 12
            else:
                continue
            mj.mj_contactForce(model, data, k, wrench)
            row[channel] += wrench[0]
            row[channel + 1] = max(row[channel + 1], -1000 * data.contact[k].dist)

    env.collision.substep = observe


def locked(samples):
    x, dz = np.split(samples[:, len(FIELDS) :], 2, axis=1)
    return (x > 4.05) & (x < 5.36) & (np.abs(dz) < 0.115)


def summarize(samples, phases, report):
    dt = report["dt"]
    stride = round(1 / (HZ * dt))
    if (
        samples.shape != (report["ticks"], len(FIELDS) + 36)
        or len(samples) != len(phases) * stride
        or not np.isfinite(samples).all()
    ):
        raise ValueError("incomplete substep record")
    closed = locked(samples)
    if (
        closed[-1].tolist() != report["closed"]
        or int(closed[-1].sum()) != report["n_closed"]
        or samples[-1, 0] != report["slider_mm"]
        or samples[-1, 2:4].tolist() != report["pin_xy_mm"]
    ):
        raise ValueError("inconsistent endpoint")
    mask = np.repeat(phases == "pull", stride)
    pull = samples[mask]
    result = {
        "strict": report["strict"],
        "closed": report["n_closed"],
        "end_mm": report["slider_mm"],
        "peak_mm": float(samples[:, 0].max()),
        "guide_peak_N": float(samples[:, 10].max()),
        "keeper_peak_N": float(samples[:, 12].max()),
        "guide_overlap_mm": float(samples[:, 11].max()),
        "keeper_overlap_mm": float(samples[:, 13].max()),
    }
    if len(pull):
        result.update(
            tcp_end_x_mm=float(pull[-1, 14]),
            pull_end_mm=float(pull[-1, 0]),
            axial_mean_N=float(pull[:, 5].mean()),
            axial_peak_N=float(pull[:, 5].max()),
            lateral_peak_N=float(np.abs(pull[:, 4]).max()),
            block_s=float(np.count_nonzero(pull[:, 7] > 0) * dt),
            lever_s=float(np.count_nonzero(pull[:, 8] > 0) * dt),
            other_s=float(np.count_nonzero(pull[:, 9] > 0) * dt),
            first_lock_mm=[
                float(samples[np.argmax(c), 0]) if c.any() else None for c in closed.T
            ],
        )
    return result


def run(out, seed, case):
    from milli_living import task

    stem = out / f"{seed}-{case}"
    archive = stem.with_suffix(".npz")
    log = stem.with_suffix(".json")
    if archive.exists() or log.exists():
        raise FileExistsError(stem)
    with closing(task("life/zipper").open("proprio", "joint", hz=HZ)) as env:
        env.prepare(seed)
        commands, phases = plan_for(env, case)
        env.reset(seed=seed)
        stride = round(1 / (HZ * env.m.opt.timestep))
        samples = np.zeros((len(commands) * stride, len(FIELDS) + 36))
        instrument(env, samples)
        for command in commands:
            _, _, done, cut, _ = env.step(command)
            if done or cut:
                break
        report = env.report()
        samples = samples[: env.collision.steps]
        summary = summarize(samples, phases[: env.ticks], report)
        np.savez_compressed(archive, commands=commands, phases=phases, samples=samples)
        record = {
            "seed": seed,
            "case": case,
            "hz": HZ,
            "model_sha": env.manifest["model_sha"],
            "simulator": mj.__version__,
            "fields": FIELDS,
            "report": report,
            "summary": summary,
            "sha256": sha256(archive.read_bytes()).hexdigest(),
        }
        with log.open("x") as f:
            json.dump(record, f, indent=2, allow_nan=False)
    return summary


def check_report(report, samples):
    geometry = report["geometry"]
    x, y = samples[-1, 2:4]
    engaged = abs(x) < 0.58 and -0.35 < y < 0.63
    complete = report["stable_s"] >= 0.18
    if (
        geometry["steps"] != len(samples)
        or report["dt"] != 0.0005
        or report["inserted"] != engaged
        or report["task_complete"] != complete
        or report["success"] != report["strict"]
        or report["strict"] != (complete and geometry["valid"])
        or (geometry["valid"] and not geometry["mesh"]["valid"])
    ):
        raise ValueError("inconsistent task or geometry report")
    if complete:
        if not (
            engaged
            and report["released"]
            and report["n_closed"] == 18
            and report["slider_mm"] >= 129.0
        ):
            raise ValueError("completion without closure")
        # The task samples dwell every 2 ms, including the final endpoint.
        window = samples[::-4][:90]
        if (
            len(window) < 90
            or not locked(window).all()
            or np.any(window[:, 0] < 129.0)
            or np.any(np.abs(window[:, 2]) >= 0.58)
            or np.any((window[:, 3] <= -0.35) | (window[:, 3] >= 0.63))
        ):
            raise ValueError("unstable closure during dwell")


def verify(out, seed, case):
    from milli_living import task

    stem = out / f"{seed}-{case}"
    log = json.loads(stem.with_suffix(".json").read_text())
    archive = stem.with_suffix(".npz")
    if log["sha256"] != sha256(archive.read_bytes()).hexdigest() or (
        log["seed"],
        log["case"],
        log["hz"],
        log["fields"],
    ) != (seed, case, HZ, list(FIELDS)):
        raise ValueError("archive identity mismatch")
    with np.load(archive) as data:
        phases, samples, commands = data["phases"], data["samples"], data["commands"]
        with closing(task("life/zipper").open("proprio", "joint", hz=HZ)) as env:
            env.prepare(seed)
            if log["model_sha"] != env.manifest["model_sha"]:
                raise ValueError("different simulation model")
            expected, labels = plan_for(env, case)
            if not np.array_equal(labels, phases) or not np.array_equal(
                commands, expected
            ):
                raise ValueError("different control sequence")
        check_report(log["report"], samples)
        summary = summarize(
            samples, phases[: round(log["report"]["elapsed_s"] * HZ)], log["report"]
        )
        if summary != log["summary"]:
            raise ValueError("summary mismatch")
        if case != "straight":
            nominal = out / f"{seed}-straight"
            if (
                log["model_sha"]
                != json.loads(nominal.with_suffix(".json").read_text())["model_sha"]
            ):
                raise ValueError("unmatched model")
            if case != "unseated":
                with np.load(nominal.with_suffix(".npz")) as ref:
                    phase = (
                        "reach_slider"
                        if case.startswith("lever")
                        else "grasp_tab"
                        if case == "open"
                        else "pull"
                    )
                    i = phases.tolist().index(phase)
                    ticks = i * round(1 / (HZ * log["report"]["dt"]))
                    if (
                        not np.array_equal(ref["phases"], phases)
                        or not np.array_equal(ref["commands"][:i], commands[:i])
                        or not np.array_equal(ref["samples"][:ticks], samples[:ticks])
                    ):
                        raise ValueError("unmatched approach")
        stride = round(1 / (HZ * log["report"]["dt"]))
        pull = samples[np.repeat(phases == "pull", stride)[: len(samples)]]
        if len(pull):
            summary.update(
                pivot_max_rad=float(pull[:, 1].max()),
                pivot_final_rad=float(samples[-1, 1]),
                lift_peak_N=float(pull[:, 6].max()),
                axial_p95_N=float(np.percentile(pull[:, 5], 95)),
                spring_min_peak_mm=float(
                    samples[:, len(FIELDS) + 18 :].max(axis=0).min()
                ),
                spring_max_mm=float(samples[:, len(FIELDS) + 18 :].max()),
            )
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seeds", type=int, nargs="+", default=[37, 53])
    parser.add_argument("--cases", choices=CASES + ("lever",), nargs="+", default=CASES)
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()
    out = args.out.resolve()
    if not args.verify:
        out.mkdir(parents=True, exist_ok=True)
    with milli_sim.session():
        for seed in args.seeds:
            for case in args.cases:
                result = (verify if args.verify else run)(out, seed, case)
                print(
                    seed,
                    case,
                    {
                        k: round(v, 4) if type(v) is float else v
                        for k, v in result.items()
                        if k != "first_lock_mm"
                    },
                    flush=True,
                )


if __name__ == "__main__":
    main()
