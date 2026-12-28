"""Audit the pre-gravity cupboard standby and its effect on the first observation.

Run the public prepare() once, then replay both standby choices on separate
MjData objects from the same model. No state is changed on the public episode.
"""

import argparse
import json
from collections import Counter
from contextlib import closing
from copy import copy
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim
from engine.milli_robots import available, motion

KEY = "life/door-key"
SWEEP = ("piper", "dual_piper", "aloha2")
SPOT = (0, 31, 60)
# Out-of-window cases retained after the exploratory broad-phase scan.
ROOF = (79, 113, 136, 156, 176, 215, 306, 316, 317, 425, 449)


class Contacts:
    """Classify each contact by the actual moving shoulder subtree."""

    def __init__(self, m, arms):
        self.m = m
        self.sides = tuple(arm.side for arm in arms)
        owner = np.full(m.nbody, -1)
        for i, a in enumerate(arms):
            owner[m.jnt_bodyid[a.joints[0]]] = i
            if not np.all(m.jnt_type[a.joints] == mj.mjtJoint.mjJNT_HINGE):
                raise ValueError("angle metric requires revolute arm joints")
        for body in range(1, m.nbody):
            if owner[body] < 0:
                owner[body] = owner[m.body_parentid[body]]
        if any(owner[a.link] != i for i, a in enumerate(arms)):
            raise ValueError("wrist not attached to shoulder")
        self.by_geom = owner[m.geom_bodyid]

    def indices(self, d):
        return np.flatnonzero((self.by_geom[d.contact.geom] >= 0).any(axis=1))

    def describe(self, d):
        ids = self.indices(d)
        sides = set(self.by_geom[d.contact.geom[ids]].ravel()) - {-1}
        detail = None
        if len(ids):
            i = ids[np.argmin(d.contact.dist[ids])]
            pair = d.contact.geom[i]
            detail = {
                "pair": [
                    self.m.body(self.m.geom_bodyid[g]).name + "/" + self.m.geom(g).name
                    for g in pair
                ],
                "depth_mm": float(max(0.0, -1000 * d.contact.dist[i])),
                "self_contact": bool(np.all(self.by_geom[pair] >= 0)),
            }
        return {
            "arm_contacts": len(ids),
            "sides": [self.sides[i] for i in sorted(sides)],
            "worst": detail,
        }


def settle(m, d, arms, scene, touch):
    scene.bind(m, d, arms)
    dt = m.opt.timestep
    target = [d.ctrl[arm.act[:-2]].copy() for arm in arms]
    xyz = d.body("carcase").xpos.copy()
    touched = 0
    peak = 0.0
    for _ in range(round(getattr(scene, "settle_seconds", 0.1) / dt)):
        mj.mj_step(m, d)
        ids = touch.indices(d)
        if len(ids):
            touched += 1
            peak = max(peak, float(-1000 * d.contact.dist[ids].min()))
    mj.mj_forward(m, d)
    if not np.all(np.isfinite(d.qpos)) or d.warning.number.any():
        raise ValueError("unstable pre-settlement")
    state = scene.measure(m, d, 0.0)
    return {
        "contact_ms": touched * 1000 * dt,
        "max_depth_mm": peak,
        "end_contacts": len(touch.indices(d)),
        "error_rad": {
            a.side: float(np.abs(d.qpos[a.qpos[:-2]] - u).max())
            for a, u in zip(arms, target, strict=True)
        },
        "gap_mm": {a.side: float(a.read(d)[-1] * 1000) for a in arms},
        "case_motion_mm": float(1000 * np.linalg.norm(d.body("carcase").xpos - xyz)),
        "swing_deg": state["swing_deg"],
        "forced": state["forced"],
    }


def inspect(m, d, arms, platform, scene, touch):
    """Compare with a single independent nominal lift on the initial contact side."""
    home = touch.describe(d)
    nominal = d.qpos.copy()
    ctrl = d.ctrl.copy()
    first = None
    blocked = [a for a in arms if a.side in home["sides"]]
    if blocked:
        probe = copy(d)
        motion.standby(m, probe, platform, blocked, balcony=True)
        first = touch.describe(probe)
    scene.clear_standby(m, d, platform, arms)
    parked = touch.describe(d)
    lifted = scene.layout.get("standby_lifted", [])
    twice = scene.layout.get("standby_lifted_twice", [])
    if lifted != home["sides"] or twice != (first["sides"] if first else []):
        raise ValueError("layout does not identify the obstructed arms")
    if parked["arm_contacts"]:
        raise ValueError("obstruction remains after standby")
    if not blocked:
        np.testing.assert_array_equal(nominal, d.qpos)
        np.testing.assert_array_equal(ctrl, d.ctrl)
    else:
        robot = np.concatenate([a.qpos for a in blocked])
        np.testing.assert_array_equal(np.delete(nominal, robot), np.delete(d.qpos, robot))
        for a in arms:
            if a not in blocked:
                np.testing.assert_array_equal(ctrl[a.act], d.ctrl[a.act])
                continue
            q = nominal[a.qpos[:-2]]
            delta = probe.qpos[a.qpos[:-2]] - q
            level = 2 if a.side in twice else 1
            expected = q + level * delta
            if np.any(expected < a.low) or np.any(expected > a.high):
                raise ValueError("standby exceeded a joint limit")
            np.testing.assert_allclose(d.qpos[a.qpos[:-2]], expected, atol=1e-12, rtol=0.0)
            np.testing.assert_array_equal(d.qpos[a.qpos], d.ctrl[a.act])
    return {"home": home, "first_lift": first, "parked": parked, "lifted": lifted, "twice": twice}


def place(d, scene):
    """Reproduce the two free-root initial poses from the assembly serializer."""
    from engine.milli_robots.rig import fmt, quat, yaw

    for name, xyz, angle in (
        ("carcase/free", scene.origin, scene.angle),
        ("key/free", scene.start, scene.heading),
    ):
        q = d.joint(name).qpos
        q[:3] = np.fromstring(fmt(0.001 * xyz), sep=" ")
        q[3:] = np.fromstring(quat(yaw(angle)), sep=" ")
        q[3:] /= np.linalg.norm(q[3:])


def trial(platform, seed):
    from milli_living import task
    from milli_living.cabinet import DoorKey

    with closing(task(KEY, platform).open("proprio", "joint")) as env:
        env.prepare(seed)
        m, arms = env.m, env.arms
        touch = Contacts(m, arms)
        old, new = mj.MjData(m), mj.MjData(m)
        before, after = DoorKey(seed), DoorKey(seed)
        # Check that the fast screen's pose serialization matches a fresh compile.
        place(old, before)
        np.testing.assert_allclose(old.qpos, m.qpos0, atol=1e-14, rtol=0.0)
        mj.mj_resetData(m, old)
        for d in (old, new):
            motion.standby(m, d, platform, arms)
        # motion.standby finishes with mj_forward at t=0.
        check = inspect(m, new, arms, platform, after, touch)
        if env.manifest["placement"] != after.layout:
            raise ValueError("public layout metadata differs")
        old_result = settle(m, old, arms, before, touch)
        new_result = settle(m, new, arms, after, touch)
        for name in ("qpos", "qvel", "ctrl"):
            np.testing.assert_array_equal(getattr(new, name), getattr(env.d, name))
            if not check["lifted"]:
                np.testing.assert_array_equal(getattr(old, name), getattr(new, name))
        return {
            "platform": platform,
            "seed": seed,
            "model_sha": env.manifest["model_sha"],
            "mujoco": mj.__version__,
            **check,
            "raw_settle": old_result,
            "settle": new_result,
        }


def default_seeds(platform):
    if platform not in SWEEP:
        return SPOT
    return tuple(range(61)) + (ROOF if platform == "aloha2" else ())


def screen(platform, seeds):
    """Screen many t=0 layouts, then freshly compile the extreme cases."""
    from milli_living import task
    from milli_living.cabinet import DoorKey
    from milli_living.mesh_audit import audit_meshes

    with closing(task(KEY, platform).open("proprio", "joint")) as env:
        env.prepare(31)
        m, arms = env.m, env.arms
        d = mj.MjData(m)
        touch = Contacts(m, arms)
        first, second = Counter(), Counter()
        deepest = {}
        poses = []
        roof = []
        for seed in seeds:
            mj.mj_resetData(m, d)
            scene = DoorKey(seed)
            place(d, scene)
            motion.standby(m, d, platform, arms)
            check = inspect(m, d, arms, platform, scene, touch)
            first.update(check["lifted"])
            second.update(check["twice"])
            if check["twice"]:
                roof.append(seed)
            for stage in ("home", "first_lift"):
                hit = (check[stage] or {}).get("worst")
                if hit and hit["depth_mm"] > deepest.get(stage, {}).get("depth_mm", -1):
                    deepest[stage] = {"seed": seed, **hit}
            poses.append(d.qpos.copy())
        # Separate static poses, not a sequence of physical movements. Use
        # frame indices only to map worst triangle witnesses back to seeds.
        mesh = audit_meshes(m, env.scene, arms, poses, 1.0, limit_mm=0.01)
        witnesses = [
            {
                "seed": seeds[h["frame"]],
                "pair": h["pair"],
                "kind": h["kind"],
                "depth_mm": h["depth_mm"],
                "crossing": h["crossing"],
            }
            for h in mesh["hits"]
        ]
        # Rebuild every two-lift case plus the deepest initial overlap on
        # each platform. Audit the actual first observation after gravity.
        post = []
        for seed in sorted(set(roof) | {item["seed"] for item in deepest.values()}):
            env.prepare(seed)
            env.reset()
            post_contact = Contacts(env.m, env.arms)
            report = env.report()
            error = max(
                np.abs(env.d.qpos[a.qpos[:-2]] - env.d.ctrl[a.act[:-2]]).max() for a in env.arms
            )
            if bool(env.manifest["placement"].get("standby_lifted_twice")) != (seed in roof):
                raise ValueError("static and freshly compiled shoulder corrections differ")
            post.append(
                {
                    "seed": seed,
                    "end_contacts": len(post_contact.indices(env.d)),
                    "max_error_rad": float(error),
                    "geometry_valid": report["geometry"]["valid"],
                    "mesh_valid": report["geometry"]["mesh"]["valid"],
                    "forced": report["forced"],
                }
            )
        return {
            "platform": platform,
            "mujoco": mj.__version__,
            "count": len(seeds),
            "seed_range": [seeds[0], seeds[-1]],
            "first": dict(first),
            "second": dict(second),
            "roof_seeds": roof,
            "deepest": deepest,
            "mesh_limit_mm": mesh["limit_mm"],
            "mesh_valid": mesh["valid"],
            "mesh_witnesses": witnesses,
            "fresh_resets": post,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seeds", type=int, nargs="+")
    parser.add_argument(
        "--arms", choices=available("everyday", KEY), nargs="+", default=available("everyday", KEY)
    )
    parser.add_argument("--verify", action="store_true")
    parser.add_argument(
        "--screen",
        action="store_true",
        help="Contact and mesh sweep plus extreme resets, seeds 0–4095",
    )
    args = parser.parse_args()
    rows = []
    with milli_sim.session():
        for platform in args.arms:
            if args.screen:
                row = screen(platform, args.seeds or range(4096))
                rows.append(row)
                print(
                    platform,
                    row["count"],
                    row["first"],
                    row["second"],
                    row["mesh_valid"],
                    flush=True,
                )
                continue
            for seed in args.seeds or default_seeds(platform):
                row = trial(platform, seed)
                rows.append(row)
                print(
                    platform,
                    seed,
                    row["lifted"],
                    row["parked"]["arm_contacts"],
                    row["settle"]["contact_ms"],
                    max(row["settle"]["error_rad"].values()),
                    flush=True,
                )
    if args.verify:
        expected = [json.loads(line) for line in args.out.read_text().splitlines()]
        if expected != rows:
            raise ValueError("standby replay differs")
    else:
        with args.out.open("x", encoding="utf-8") as f:
            for row in rows:
                print(json.dumps(row, allow_nan=False, separators=(",", ":")), file=f)


if __name__ == "__main__":
    main()
