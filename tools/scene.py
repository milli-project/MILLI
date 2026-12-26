"""Edit a MILLI layout or run its calibrated task with --task [ID]."""
import argparse
from pathlib import Path

from engine.catalog import catalog
from engine.scene import Scene


def run_task(scene, args):
    # Native sessions use the engine as cwd. Resolve user output paths first.
    images = args.rgb.resolve() if args.rgb else None
    task = None if args.task == "auto" else args.task
    observation = "rgb_proprio" if images else "proprio"
    # Several controllers seal their score until the final command.
    horizon = args.steps if args.steps and not args.view else None
    with scene.open_task(task, robot=args.robot, observation=observation, horizon=horizon,
                         randomization=args.randomization) as episode:
        from precisionbench.catalog import hold
        obs, _ = episode.reset(seed=args.seed)
        record = episode.randomization
        if args.record_randomization:
            from engine.randomization.manager import save_record
            save_record(args.record_randomization, record)
        port = episode.interface()
        seed = record["native"]["seed"] if record else args.seed
        print(f"{port.task_id} {port.robot} seed={seed}, "
              f"{episode.model.nu} drives, {episode.model.ncam} cameras")
        if images:
            from PIL import Image
            images.mkdir(parents=True, exist_ok=False)
            for key, frame in obs["images"].items():
                Image.fromarray(frame).save(images / (key + ".png"))
        done = False
        for _ in range(args.steps):
            obs, _, terminated, truncated, _ = episode.step(hold(obs))
            done = terminated or truncated
            if done:
                break
        if args.view:
            import mujoco.viewer
            with mujoco.viewer.launch_passive(episode.model, episode.data) as view:
                while view.is_running() and not done:
                    obs, _, terminated, truncated, _ = episode.step(hold(obs))
                    done = terminated or truncated
                    view.sync()
        score = f", strict={episode.report()['strict']}" if done else ""
        print(f"t={episode.data.time:.6g}{score}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path, nargs="?")
    parser.add_argument("--list", action="store_true", help="list available assets")
    parser.add_argument("--category")
    parser.add_argument("--add", nargs=5, action="append", default=[],
                        metavar=("ASSET", "NAME", "X", "Y", "Z"))
    parser.add_argument("--remove", action="append", default=[], metavar="NAME")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--export", type=Path)
    parser.add_argument("--steps", type=int, default=0)
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--unmounted", action="store_true", help="omit the reference arm")
    parser.add_argument("--task", nargs="?", const="auto", help="run a native task from this layout")
    parser.add_argument("--robot", help="registered robot for --task")
    parser.add_argument("--randomization", type=Path, help="opt-in YAML/JSON configuration")
    parser.add_argument("--record-randomization", type=Path, help="save sampled parameters to new JSON")
    parser.add_argument("--seed", type=int, help="override the root seed (plain --task defaults to 17)")
    parser.add_argument("--rgb", type=Path, help="save the initial native camera images in a new directory")
    args = parser.parse_args()
    if args.list:
        for a in catalog().values():
            if args.category is None or a.category == args.category:
                print(f"{a.category:14} {a.id}")
        return
    if args.steps < 0:
        parser.error("--steps must be nonnegative")
    if args.randomization:
        from engine.randomization import RandomizationManager
        args.randomization = RandomizationManager.load(args.randomization)
        if not args.randomization.enabled:
            args.randomization = None
    if args.record_randomization:
        args.record_randomization = args.record_randomization.resolve()
        if not args.randomization:
            parser.error("--record-randomization requires enabled --randomization")
    if args.seed is not None and not args.task and not args.randomization:
        parser.error("--seed requires --task or --randomization")
    if args.task:
        if not args.layout or args.add or args.remove or args.save or args.export or args.unmounted:
            parser.error("--task needs an unmodified layout without editor options")
        args.robot = args.robot or "ac"
        if args.seed is None and not args.randomization:
            args.seed = 17
        return run_task(Scene.load(args.layout), args)
    if args.robot or args.rgb:
        parser.error("--robot and --rgb require --task")
    scene = Scene.load(args.layout, mounted=not args.unmounted) if args.layout else Scene()
    for name in args.remove:
        scene.remove(name)
    for asset, name, x, y, z in args.add:
        scene.add(asset, name=name, position=(float(x), float(y), float(z)))
    if args.randomization:
        record = scene.randomize(args.randomization, seed=args.seed)
        print(f"seed={record['seed']}, attempt={record['attempt']}")
        if args.record_randomization:
            from engine.randomization.manager import save_record
            save_record(args.record_randomization, record)
    m, d = scene.compile()
    for message in scene.renderer_diagnostics:
        print(f"MuJoCo: {message}")
    if args.steps:
        scene.step(args.steps)
    print(f"{len(scene.instances)} instances, {m.nbody} bodies, {m.njnt} joints, t={d.time:.6g}")
    for item in scene.instances:
        print(f"  {item.name} ({item.asset})")
    if args.save:
        if args.save.exists():
            raise FileExistsError(args.save)
        args.save.parent.mkdir(parents=True, exist_ok=True)
        scene.save(args.save)
    if args.export:
        scene.export_mjcf(args.export)
    if args.view:
        import mujoco.viewer
        if scene.has_external_forces:
            import time
            with mujoco.viewer.launch_passive(m, d) as view:
                while view.is_running():
                    start = time.monotonic()
                    scene.step(max(1, round(.01 / scene.timestep)))
                    view.sync()
                    time.sleep(max(0, .01 - (time.monotonic() - start)))
        else:
            mujoco.viewer.launch(m, d)


if __name__ == "__main__":
    main()
