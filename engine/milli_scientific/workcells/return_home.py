"""Explicit post-task return for released, fixed instruments. Simulation only.

Run with python -m engine.milli_scientific.workcells.return_home EPISODE
--execute --out NEW_DIRECTORY. The original task, duration and grade never change.
"""

import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_living.mesh_audit import audit_meshes
from engine.milli_robots import motion, signals
from .benchtest import dump
from .core import ease
from .measurement import measured
from .skin import skin
from .verification import ensure, digest, exact_replay, verify_pack

# Only captive controls without a carried payload. Free-object tasks need
# independent release and support checks before they can enter this list.
FIXED = ("S01", "S04", "S05")


def _clear(b, d):
    return not d.ncon or not b.audit.robot[d.contact.geom].any()


def _plan(b):
    """Quintic joint return with a separate final gap adjustment at standby."""
    start = np.asarray(b.actions[-1]).copy()
    target = []
    for arm in b.arms:
        u = b.ctrls[0][arm.act]
        ensure(arm.read(b.d)[-1] > 0.005, "gripper has not opened")
        target.extend([*u[:-2], arm.chain.measure(u[-2:])])
    target = np.asarray(target)
    width = len(start) // len(b.arms)
    fingers = slice(width - 1, None, width)
    ensure(np.all(start[fingers] > 0.005), "commanded gripper is not open")
    first = target.copy()
    first[fingers] = start[fingers]
    # Peak of d(ease)/dt is 1.875. Limit the commanded speed to 1.5 rad/s
    # and the final aperture change to 40 mm/s.
    pieces = []
    for a, z, speed in ((start, first, 1.5), (first, target, 0.040)):
        amount = np.max(np.abs(a - z))
        if amount > 1e-8:
            n = max(25, int(np.ceil(1.875 * b.hz * amount / speed)))
            pieces.append(a + ease(np.arange(1, n + 1)[:, None] / n) * (z - a))
    pieces.append(np.tile(target, (25, 1)))
    return np.vstack(pieces)


def _eligibility(b):
    ensure(_clear(b, b.d), "robot still in contact at task end")
    # The last 100 ms must already be free. Do not open a gripping hand to qualify.
    d = mj.MjData(b.m)
    ensure(len(b.dense) >= 200, "insufficient release history")
    for q in b.dense[-200:]:
        d.qpos[:] = q
        mj.mj_fwdPosition(b.m, d)
        ensure(_clear(b, d), "release has not been stable for 100 ms")
    ensure(not np.any(b.aux), "instrument actuation still active")


def _reintegrate(b, initial, actions, dense):
    """Independent replay from the exact solver state at the task boundary."""
    m = b.m
    d = mj.MjData(m)
    mj.mj_setState(m, d, initial, mj.mjtState.mjSTATE_INTEGRATION)
    ensure(np.array_equal(d.qpos, dense[0]), "wrong return initial state")
    t = 0

    def sample(m, d):
        nonlocal t
        t += 1
        ensure(
            np.array_equal(d.qpos, dense[t]),
            f"return replay differs at physics tick {t}",
        )

    for x in actions:
        cmd = motion.commands(b.arms, d.ctrl, x, b.space, "joint")
        motion.advance(m, d, b.arms, cmd, b.steps, on_contact=sample)
    ensure(t + 1 == len(dense), "return trace length")


def return_home(path, out, *, execute=False):
    """Return only after source replay and release checks, writing separate evidence."""
    if execute is not True:
        raise ValueError("return must be explicitly requested with execute=True")
    path, out = Path(path).resolve(), Path(out).resolve()
    ensure(path != out and path not in out.parents, "use an independent output path")
    ep = verify_pack(path)
    ensure(ep["key"] in FIXED, "return unavailable for this instrument")
    ensure(ep["evaluation"]["pass_task"], "task not successful")
    ensure(
        measured(ep["key"], ep["evaluation"])["within_bound"] is True,
        "measurement gate",
    )
    out.mkdir(parents=True, exist_ok=False)
    replay, b = exact_replay(path, out / "source_replay", return_trial=True)
    _eligibility(b)
    actions = _plan(b)
    n0 = len(b.actions)
    t0 = len(b.dense)
    ensure(n0 + len(actions) <= 6000, "combined trajectory exceeds engineering budget")
    mode = mj.mjtState.mjSTATE_INTEGRATION
    initial = np.empty(mj.mj_stateSize(b.m, mode))
    mj.mj_getState(b.m, b.d, initial, mode)
    contacts = b.audit.contact_steps
    for i, x in enumerate(actions, 1):
        b.act(x)
        ensure(
            b.audit.valid and b.audit.contact_steps == contacts and _clear(b, b.d),
            f"return blocked at command {i}",
        )
    dense = np.vstack([b.states[n0], *b.dense[t0:]])
    _reintegrate(b, initial, actions, dense)
    audits = {}
    for name, scene in (("collision", b.scene), ("visible", skin(b.m, b.scene))):
        audit = audit_meshes(b.m, scene, b.arms, dense, 2000, 0.1)
        ensure(
            audit["valid"]
            and not audit["open_crossings"]
            and audit["frames"] == len(dense),
            name + " surface violation on return",
        )
        audits[name] = audit
    result = {}
    for a in b.arms:
        start = b.states[0][a.qpos]
        end = b.d.qpos[a.qpos]
        distance = float(1000 * np.linalg.norm(a.pose(b.d)[0] - a.at(start[:-2])[0]))
        error = float(np.max(abs(start[:-2] - end[:-2])))
        gap = float(1000 * abs(a.chain.measure(start[-2:]) - a.chain.measure(end[-2:])))
        ensure(
            distance <= 1.0 and error <= 0.01 and gap <= 0.3,
            "standby tolerance not met",
        )
        result[a.side] = dict(tcp_mm=distance, max_joint_rad=error, gap_mm=gap)
    states = np.asarray(b.states[n0:])
    ensure(np.array_equal(dense[::40], states), "return sampling")
    np.savez_compressed(
        out / "return.npz",
        initial=initial,
        actions=actions,
        states=states,
        dense=dense,
        ctrls=b.ctrls[n0:],
        velocity=b.samples[n0:],
    )
    report = dict(
        source=replay,
        source_evaluation=ep["evaluation"],
        steps=len(actions),
        hz=50,
        mesh_hz=2000,
        exact_return=True,
        contact_steps=0,
        arms=result,
        action_hash=digest(actions),
        state_hash=digest(states),
        dense_hash=digest(dense),
        surfaces=audits,
    )
    dump(out / "return.json", report)
    return signals.plain(report)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("episode", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--execute", action="store_true", required=True)
    args = p.parse_args()
    print(
        json.dumps(
            return_home(args.episode, args.out, execute=args.execute),
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
