"""Paired, instrumented load tests for the loose AA cell. No policy or model changes."""

import argparse
import json
import xml.etree.ElementTree as ET
from contextlib import closing
from hashlib import sha256
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim
from tools.check_living_response import BODIES

CASES = ("rest", "world_x", "axial", "reverse_axial", "cross", "reverse_cross")
BODY = BODIES["remote"]


def basis(xmat):
    """Use the initial horizontal cell axis. Do not steer the load as the cell rotates."""
    axis = xmat.reshape(3, 3)[:, 0].copy()
    if not abs(axis[2]) < 0.001:
        raise ValueError("Expected a horizontal cell")
    axis[2] = 0.0
    axis /= np.linalg.norm(axis)
    return np.array([axis, np.cross([0.0, 0.0, 1.0], axis), [0.0, 0.0, 1.0]])


class ContactTrace:
    def __init__(self, m):
        self.body = m.body(BODY).id
        self.desk = m.geom("desk/top").id
        self.jacket = m.geom(BODY + "/jacket").id
        self.band = m.geom(BODY + "/band").id
        self.spin = int(m.joint(BODY + "/free").dofadr[0]) + 3
        self.angle = 0.0
        self.steps = self.support = self.paired = self.other = 0

    def __call__(self, m, d):
        # The contact manifold is from the start of the interval. The updated
        # free-joint angular velocity is in body axes for the integrated step.
        self.angle += d.qvel[self.spin] * m.opt.timestep
        self.steps += 1
        pads = {}
        force = np.empty(6)
        for i, c in enumerate(d.contact):
            a, b = c.geom
            if m.geom_bodyid[b] == self.body:
                a, b = b, a
            if m.geom_bodyid[a] != self.body or c.efc_address < 0:
                continue
            mj.mj_contactForce(m, d, i, force)
            if force[0] <= 1e-6:
                continue
            if b != self.desk:
                self.other += 1
                continue
            pads.setdefault(a, []).append(c.pos)
        self.support += bool(pads)
        # Detect adjacent colored collision cylinders supporting the same
        # patch. This alone does not establish a doubled contact force.
        self.paired += any(
            np.linalg.norm(u - v) < 2e-6
            for u in pads.get(self.jacket, ())
            for v in pads.get(self.band, ())
        )


def trial(seed, case):
    from milli_living import task

    with closing(task("life/remote").open("proprio", "joint", hz=40, horizon=3)) as env:
        obs, _ = env.reset(seed=seed)
        m, d = env.m, env.d
        trace = ContactTrace(m)
        if (
            env.collision.callback is not None
            or m.opt.integrator != mj.mjtIntegrator.mjINT_IMPLICITFAST
        ):
            raise ValueError("Unexpected AA contact callback or integrator")
        env.collision.callback = trace
        b = trace.body
        start = d.xipos[b].copy()
        axes = basis(d.xmat[b])
        directions = (np.zeros(3), np.array([1.0, 0.0, 0.0]), axes[0], -axes[0], axes[1], -axes[1])
        direction = directions[CASES.index(case)]
        weight = m.body_mass[b] * np.linalg.norm(m.opt.gravity)
        radius_mm = 1000.0 * m.geom_size[trace.jacket, 0]
        initial = {
            "seed": seed,
            "model": env.manifest["model_sha"],
            "reset": sha256(d.qpos.tobytes() + d.qvel.tobytes() + d.ctrl.tobytes()).hexdigest(),
            "start_mm": (1000 * start).tolist(),
            "axis_xy": axes[0, :2].tolist(),
            "load_N": float(0.8 * weight),
            "radius_mm": float(radius_mm),
            "dt": float(m.opt.timestep),
        }
        grip = obs["target_gripper"]
        action = np.column_stack([obs["target_q"].reshape(len(grip), -1), grip]).ravel()
        path = []
        for tick in range(3):
            d.xfrc_applied[b, :3] = 0.8 * weight * direction if tick == 0 else 0.0
            _, _, done, timeout, _ = env.step(action)
            path.append([*(axes @ (d.xipos[b] - start) * 1000.0), -trace.angle * radius_mm])
            if done or timeout:
                break
        r = env.report()
        if (
            not r["geometry"]["valid"]
            or not r["geometry"]["mesh"]["valid"]
            or d.warning.number.any()
            or r["fault"]
            or r["task_complete"]
            or r["success"]
            or len(path) != 3
            or not np.isfinite(path).all()
            or trace.steps != r["ticks"]
            or not np.isclose(trace.steps * m.opt.timestep, 0.075)
        ):
            raise RuntimeError(f"Invalid AA trial at seed {seed}, load {case}")
        return (
            initial,
            np.array(path),
            {
                "steps": trace.steps,
                "support": trace.support,
                "overlap": trace.paired,
                "other": trace.other,
            },
        )


def desk_model(seed, joined):
    """Recompile an isolated tabletop copy. Only remove the color split in one variant."""
    from milli_living.remote import Remote

    from engine.catalog import part

    root = part("everyday", "remote_aa1")
    world = root.find("worldbody")
    world.clear()
    Remote(seed).assemble(root)
    for item in list(world):
        if item.get("name") not in (BODY, "desk/top"):
            world.remove(item)
    if joined:
        cell = world.find("body")
        left = cell.find(f"geom[@name='{BODY}/jacket']")
        right = cell.find(f"geom[@name='{BODY}/band']")

        def ends(g):
            x, y, z = map(float, g.get("pos").split())
            radius, half = map(float, g.get("size").split())
            if y or z or g.get("type") != "cylinder":
                raise ValueError("Unexpected jacket")
            return x - half, x + half, radius

        a, b, r = ends(left)
        u, v, s = ends(right)
        if (
            abs(b - u) > 1e-12
            or r != s
            or any(
                left.get(k) != right.get(k)
                for k in ("quat", "friction", "solref", "solimp", "condim", "mass")
            )
        ):
            raise ValueError("Incompatible AA jacket segments")
        left.set("pos", f"{(a + v) / 2} 0 0")
        left.set("size", f"{r} {(v - a) / 2}")
        cell.remove(right)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def isolated(seed, joined):
    """Peak distance to an unloaded twin at the same three 25 ms boundaries."""
    m = desk_model(seed, joined)
    d = mj.MjData(m)
    b = m.body(BODY).id
    steps = round(0.025 / m.opt.timestep)
    mj.mj_step(m, d, 4 * steps)
    mj.mj_forward(m, d)
    axis, cross, _ = basis(d.xmat[b])
    load = 0.8 * m.body_mass[b] * np.linalg.norm(m.opt.gravity)
    paths = {}
    for name, vec in (
        ("rest", np.zeros(3)),
        ("world_x", np.array([1.0, 0.0, 0.0])),
        ("axial", axis),
        ("cross", cross),
    ):
        copy = mj.MjData(m)
        mj.mj_copyData(copy, m, d)
        path = []
        for tick in range(3):
            copy.xfrc_applied[b, :3] = load * vec if tick == 0 else 0.0
            mj.mj_step(m, copy, steps)
            mj.mj_forward(m, copy)
            path.append(copy.xipos[b].copy())
        if copy.warning.number.any() or not np.isfinite(path).all():
            raise RuntimeError("Invalid isolated AA run")
        paths[name] = np.array(path)
    rest = paths.pop("rest")
    return {k: float(1000 * np.linalg.norm(p - rest, axis=1).max()) for k, p in paths.items()}


def compare(seed):
    initial, rest, contacts = trial(seed, "rest")
    rows = {"rest": dict(end_mm=rest[-1].tolist(), **contacts)}
    for name in CASES[1:]:
        start, path, sample = trial(seed, name)
        if start != initial:
            raise RuntimeError("Changed mechanical reset")
        diff = path - rest
        rows[name] = dict(
            end_mm=diff[-1].tolist(), peak_mm=float(np.linalg.norm(diff[:, :3], axis=1).max()), **sample
        )
    return dict(
        initial, trials=rows, desk_split_mm=isolated(seed, False), desk_joined_mm=isolated(seed, True)
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seeds", type=int, nargs="+", default=range(24))
    args = p.parse_args()
    if len(set(args.seeds)) != len(args.seeds):
        p.error("Duplicate seeds")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x", encoding="utf-8") as stream, milli_sim.session():
        for seed in args.seeds:
            row = compare(seed)
            print(json.dumps(row, allow_nan=False, separators=(",", ":")), file=stream, flush=True)
            print(seed, row["trials"]["world_x"]["peak_mm"], flush=True)


if __name__ == "__main__":
    main()
