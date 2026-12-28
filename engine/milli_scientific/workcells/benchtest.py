"""Run a single engineering episode. Never alters the competitive catalog."""

from pathlib import Path
import time
import json
import argparse
import importlib
import numpy as np
from engine.milli_living.mesh_audit import audit_meshes
from engine.milli_robots.signals import plain
from .core import Trial, Servo
from hashlib import sha256

WORK = {
    "S26": ("balance", "Balance"),
    "S01": ("wheel", "Wheel"),
    "S05": ("mirrors", "Mirrors"),
    "S11": ("indicator", "Indicator"),
}


from .expanded import registered

WORK.update(registered())


def setup(key, seed=0, variant=None):
    mod, kind = WORK[key]
    station = importlib.import_module("." + mod, __package__)
    return station, getattr(station, kind)(seed=seed, **(variant or {}))


def dump(out, data):
    out.write_text(
        json.dumps(plain(data), indent=2, ensure_ascii=False, allow_nan=False, default=float) + "\n"
    )


def run(
    key,
    path,
    seed=0,
    variant=None,
    params=None,
    debug=True,
    full=True,
    mesh=50,
    play=None,
    cycles=0,
    setup_options=None,
):
    begin = time.monotonic()
    path = Path(path)
    path.mkdir(parents=True, exist_ok=True)
    if setup_options is None:
        module, scene = setup(key, seed, variant)
        b = Trial(scene, full=full, debug=debug)
    else:
        from .placement import build
        module, b = build(key, seed, variant, full=full, debug=debug, **setup_options)
        scene = b.scene
    print(key, b.identity["robot"], scene.layout, b.m.ngeom, flush=True)
    if play is None:
        from .sensor import acquisition

        with acquisition(b, path, cycles):
            module.drive(Servo(b), scene, **(params or {}))
    else:
        with np.load(play) as pack:
            for k, a in enumerate(pack["actions"]):
                if len(b.aux):
                    b.aux = pack["instrument"][k]
                b.act(a)
    return persist(b, module, path, begin, seed, variant, params, full, mesh, play, cycles)


def persist(b, module, path, begin, seed, variant, params, full, mesh, play, cycles):
    """Commit commands, measurements and contacts on one set of clocks."""
    key, scene = b.scene.key, b.scene
    print(
        "steps",
        len(b.actions),
        "run s",
        round(time.monotonic() - begin, 2),
        b.audit.violation,
        flush=True,
    )
    actions = np.asarray(b.actions)
    record = dict(
        key=key,
        seed=seed,
        variant=variant,
        params=params,
        identity=b.identity,
        physics_s=len(actions) / b.hz,
        full=full,
        action_hash=sha256(actions.tobytes()).hexdigest(),
        state_hash=sha256(np.array(b.states).tobytes()).hexdigest(),
        events=b.events,
        geometry=b.audit.report(),
    )
    if hasattr(b, "setup_options"):
        record["setup_options"] = b.setup_options
    record["observation_backend"] = (
        "controls"
        if play is not None
        else ("profiler" if key == "S05" else ("cycles" if cycles else "mujoco"))
    )
    if record["observation_backend"] == "cycles":
        record["samples"] = int(cycles)
        record.update(getattr(b, "studio_appearance", {}))
    from .camera import save

    record["captures"] = save(path, b.captures)
    record["capture_receipts"] = [sha256(a.tobytes()).hexdigest() for _, _, _, a in b.captures]
    dump(path / "episode.json", record)
    np.savez_compressed(
        path / "episode.npz",
        actions=actions,
        states=b.states,
        velocity=b.samples,
        ctrls=b.ctrls,
        instrument=b.auxiliary,
        feedback=b.observations,
        initial=b.initial,
    )
    if full:
        t = b.audit.trace()
        np.savez_compressed(
            path / "measure.npz",
            names=list(t.units),
            units=list(t.units.values()),
            samples=t.samples,
            dt_ns=t.dt_ns,
            endpoint=t.endpoint,
        )
        np.savez_compressed(path / "dense.npz", q=np.vstack((b.states[0], b.dense)))
        if hasattr(module, "score"):
            record["evaluation"] = module.score(t, scene)
            dump(path / "episode.json", record)
            print("score", record["evaluation"], flush=True)
    if mesh:
        if mesh == 50:
            seq = b.states
        else:
            if not full or 2000 % mesh:
                raise ValueError("mesh rate")
            seq = np.vstack((b.states[0], b.dense))[:: (2000 // mesh)]
        mesh_report = audit_meshes(b.m, b.scene, b.arms, seq, mesh)
        record["mesh"] = mesh_report
        print(
            "mesh",
            mesh_report["valid"],
            mesh_report["violation"],
            mesh_report["max_depth_mm"],
            flush=True,
        )
        dump(path / "episode.json", record)
    print("wall s", round(time.monotonic() - begin, 2), flush=True)
    return b, record


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("key", choices=WORK)
    p.add_argument("path", type=Path)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--variant", type=json.loads)
    p.add_argument("--params", type=json.loads)
    p.add_argument("--fast", action="store_true")
    p.add_argument("--mesh", type=int, default=50)
    p.add_argument("--play", type=Path)
    p.add_argument(
        "--cycles",
        type=int,
        default=0,
        help="Cycles RGB samples per exposure. 0 uses the fast MuJoCo camera.",
    )
    p.add_argument("--quiet", action="store_true")
    opt = p.parse_args()
    run(
        opt.key,
        opt.path,
        opt.seed,
        opt.variant,
        opt.params,
        not opt.quiet,
        not opt.fast,
        opt.mesh,
        opt.play,
        opt.cycles,
    )
