"""Run deterministic physical controls and save inspectable trial data."""
import argparse
import json
from pathlib import Path

import numpy as np

from . import ALL_TASKS, LEVELS, TASKS, VERSION, environment, workshop
from .reference import FAULTS, plan


def expected_rejection(task, report, level):
    if report["success"] or report["fault"] or not report["geometry"]["valid"]:
        return False
    if task == "index":
        return (report["grasped"] and not report["failure"] and report["detent_engaged"]
                and abs(report["detent_index"]-report["goal_index"]) == 1)
    if task == "sleeve":
        return report["lifted"] and report["wrong_seat"] and not report["failure"]
    if task == "dial":
        return report["grasped"] and not report["failure"] and 10 < abs(report["angle_deg"]) < 30
    if task == "thread":
        return (report["grasped"] and not report["failure"] and not report["through_eye"]
                and -16 < report["tip_mm"][0] < -8)
    if task == "pull":
        return report["grasped"] and 0 < report["drawn_links"] < 4 and not report["failure"]
    if task == "conveyor":
        return report["belt_mm"] > 100 and not report["grasped"] and not report["lifted"]
    if task == "inspect":
        return report["failure"] == "disturbed_good_part" and report["good_displacement_mm"] > 15
    if task == "recover":
        return (report["withdrawn"] and not report["failure"] and not report["aligned"]
                and abs(report["depth_mm"]-7) < 1)
    if task == "hold":
        return not report["failure"] and 0 < report["longest_hold_s"] < level.long_s
    if task == "slide":
        return (not report["failure"] and abs(report["slider_mm"]) > 1
                and report["error_mm"] > level.tolerance_mm)
    return report["failure"] == dict(select="wrong_key", sequence="wrong_key",
                                     double="double_timeout", confirm="premature_press",
                                     interlock="interlock_timeout")[task]


def video(env, out):
    """Offline inspection only. The overview camera is never in policy observations."""
    import mujoco as mj
    from milli_eval.video import encode, micros
    from .env import Cameras

    hz = env.protocol.hz
    frames = list(range(0, env.ticks, max(1, round(hz/25))))+[env.ticks]
    cam = mj.MjvCamera()
    cam.lookat[:] = env.scene.origin*.001+[0., 0., .052]
    cam.distance, cam.azimuth, cam.elevation = getattr(env.scene, "distance", .34), 14., -50.
    if env.task.name in workshop.TASKS:
        cam.azimuth, cam.elevation = 164., -42.
    if env.task.name == "pull":
        cam.azimuth, cam.elevation = 112., -28.
        cam.lookat[:] += [.025, 0., -.022]
    if env.task.name == "thread":
        cam.azimuth, cam.elevation = 129., -29.
        cam.lookat[:] += [-.067, 0., -.03]
    cameras = Cameras(env.m, 960)
    data = mj.MjData(env.m)

    def render():
        for i in frames:
            data.qpos[:] = env._states[i]
            mj.mj_forward(env.m, data)
            frame = cameras.image(data, cam)
            if env.task.name == "inspect":
                # Full-rate offline replay of the wrist view, including the ICSP close-up.
                wrist = cameras.image(data, env.rig.cameras["wrist"].camera_id)
                frame = np.hstack((frame, wrist))
            yield frame
    try:
        return encode(out/"review.mp4", [micros(i/hz) for i in frames],
                      micros(env.ticks/hz), render())
    finally:
        cameras.close()


def trial(task, level, seed, negative=False, *, out=None, movie=False, hz=50, insert_seconds=3.70, offset_mm=0.):
    with environment(task, difficulty=level, hz=hz) as env:
        obs, _ = env.reset(seed=seed)
        for action in plan(env, negative, insert_seconds=insert_seconds, offset_mm=offset_mm):
            _, _, done, timeout, _ = env.step(action)
            if done or timeout:
                break
        report = env.report()
        passed = expected_rejection(task, report, env.scene.level) if negative else report["success"]
        result = dict(task=task, difficulty=level, seed=seed, hz=hz, robot=env.task.arm,
                      control=FAULTS[task] if negative else "reference", passed=passed,
                      instruction=obs["instruction"], specification=env.specification(), report=report)
        if task == "recover":
            result["insert_seconds"] = insert_seconds
        if task == "sleeve":
            result["offset_mm"] = offset_mm
        if out is not None:
            from .review import file_digest
            np.savez_compressed(out/"trajectory.npz", actions=np.stack(env._actions),
                                qpos=np.stack(env._states), **env.contact_trace())
            result["trace_sha256"] = file_digest(out/"trajectory.npz")
            if movie:
                result["video"] = video(env, out)
        return result


def evaluate(args, out):
    """Score a MILLI policy through the standard chunked action harness."""
    from milli_eval.capture import policy_session
    counts = {}
    with (out/"episodes.jsonl").open("w", encoding="utf-8") as file:
        for task in dict.fromkeys(args.tasks):
            for level in dict.fromkeys(args.levels):
                scores = []
                with environment(task, difficulty=level, hz=args.hz, language=args.language,
                                 observation=args.observation, command=args.action,
                                 horizon=args.horizon, width=args.width, stride=args.stride,
                                 renderer=args.renderer, samples=args.samples, render_threads=args.threads) as env:
                    from precisionbench import Harness
                    from precisionbench.evaluation import factory
                    for seed in dict.fromkeys(args.seeds):
                        env.prepare(seed)
                        candidate = factory(args.agent)(env.interface())
                        fn, skills = candidate if isinstance(candidate, tuple) else (candidate, None)
                        if args.on_demand:
                            from .demand import CameraHarness
                            folder = out/task/level/str(seed)/"rgb" if args.save_rgb else None
                            harness = CameraHarness(env, fn, skills, folder)
                        else:
                            harness = Harness(env, fn, skills=skills)
                        with policy_session(fn):
                            result = harness.run(seed)
                        diagnostics = getattr(fn, "milli_diagnostics", None)
                        if callable(diagnostics):
                            result["policy_diagnostics"] = diagnostics()
                        if args.video:
                            dest = out/task/level/str(seed)
                            dest.mkdir(parents=True, exist_ok=True)
                            result["video"] = video(env, dest)
                        scores.append(result["metrics"]["success"])
                        print(json.dumps(result, ensure_ascii=False, allow_nan=False), file=file, flush=True)
                counts[task+"/"+level] = dict(episodes=len(scores), successes=sum(scores),
                                               rate=sum(scores)/len(scores))
                print(task, level, sum(scores), "/", len(scores), flush=True)
    summary = dict(version=VERSION, workshop_version=workshop.VERSION, agent=args.agent, observation=args.observation,
                   action=args.action, hz=args.hz, language=args.language, width=args.width,
                   stride=args.stride, scores=counts, renderer=args.renderer,
                   samples=args.samples, render_threads=args.threads,
                   on_demand=args.on_demand, save_rgb=args.save_rgb)
    (out/"summary.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    demo = commands.add_parser("demo", help="save one reference or deliberately faulty trajectory")
    demo.add_argument("task", choices=ALL_TASKS)
    demo.add_argument("--seed", type=int, default=0)
    demo.add_argument("--difficulty", choices=LEVELS, default="nominal")
    demo.add_argument("--negative", action="store_true")
    demo.add_argument("--insert-seconds", type=float, choices=(1.75, 3.70),
                      help="compare the two measured recover reference strokes")
    demo.add_argument("--offset-mm", type=float, default=0.,
                      help="sleeve only: signed lateral command bias in mm")
    demo.add_argument("--video", action="store_true")
    render = commands.add_parser("render", help="Replay a demo and ray-trace registered or review views")
    render.add_argument("source", type=Path)
    render.add_argument("--out", type=Path, required=True)
    render.add_argument("--shots", nargs="+", default=["review-0", "review-final"],
                        help="camera and control tick, event, or final (e.g. wrist-grasp detail-137)")
    render.add_argument("--width", type=int, default=960)
    render.add_argument("--samples", type=int, default=16)
    render.add_argument("--threads", type=int, default=4)
    check = commands.add_parser("check", help="exercise positive and negative controls")
    probe = commands.add_parser("probe", help="replay matched actions under all three difficulty levels")
    probe.add_argument("--out", type=Path, required=True)
    probe.add_argument("--seeds", type=int, nargs="+", default=[0])
    score = commands.add_parser("eval", help="score a trusted MILLI module:factory policy")
    score.add_argument("--agent", required=True)
    score.add_argument("--video", action="store_true", help="save offline episode replays")
    score.add_argument("--observation", choices=("proprio", "rgb", "rgb_proprio", "state"),
                       default="proprio")
    score.add_argument("--action", choices=("joint", "delta_base", "delta_tool", "pose_base"),
                       default="joint")
    score.add_argument("--language", choices=("zh", "en"), default="zh")
    score.add_argument("--horizon", type=int)
    score.add_argument("--width", type=int, default=320)
    score.add_argument("--stride", type=int, default=1)
    score.add_argument("--renderer", choices=("mujoco", "cycles"), default="mujoco")
    score.add_argument("--on-demand", action="store_true",
                       help="Cycles only: freeze poses on schedule and trace only camera views read by the policy")
    score.add_argument("--save-rgb", action="store_true",
                       help="save every on-demand camera exposure actually read, as a lossless PNG")
    score.add_argument("--samples", type=int, default=4)
    score.add_argument("--threads", type=int, default=1)
    for sub in (check, score):
        sub.add_argument("--tasks", nargs="+", choices=ALL_TASKS, default=TASKS)
        sub.add_argument("--seeds", type=int, nargs="+", default=[0])
        sub.add_argument("--levels", nargs="+", choices=LEVELS, default=list(LEVELS))
    for sub in (demo, check, score):
        sub.add_argument("--out", type=Path, required=True)
        sub.add_argument("--hz", type=int, choices=(20, 25, 50, 100), default=50)
    args = parser.parse_args()
    if args.command == "eval":
        if args.on_demand and (args.renderer != "cycles" or not args.observation.startswith("rgb")):
            parser.error("--on-demand requires --renderer cycles and an RGB observation")
        if args.save_rgb and not args.on_demand:
            parser.error("--save-rgb requires --on-demand")
    if args.command == "render":
        from .review import render as render_frames
        return render_frames(args.source, args.out, args.shots, args.width, args.samples, args.threads)
    if args.command == "demo" and args.offset_mm and (args.task != "sleeve" or not abs(args.offset_mm) <= 1):
        parser.error("--offset-mm only applies to sleeve, within ±1 mm")
    if args.command == "demo" and args.insert_seconds is not None and args.task != "recover":
        parser.error("--insert-seconds only applies to recover")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    if args.command == "probe":
        from .probe import compare
        return compare(args.seeds, out)
    if args.command == "eval":
        evaluate(args, out)
        return 0
    if args.command == "demo":
        row = trial(args.task, args.difficulty, args.seed, args.negative,
                    out=out, movie=args.video, hz=args.hz, insert_seconds=args.insert_seconds or 3.70,
                    offset_mm=args.offset_mm)
        (out/"episode.json").write_text(json.dumps(row, ensure_ascii=False, indent=2, allow_nan=False)+"\n",
                                         encoding="utf-8")
        print(row["instruction"], "success =", row["report"]["success"], out)
        return int(not row["passed"])

    total = passed = 0
    with (out/"episodes.jsonl").open("w", encoding="utf-8") as file:
        for seed in dict.fromkeys(args.seeds):
            for level in dict.fromkeys(args.levels):
                for task in dict.fromkeys(args.tasks):
                    for negative in (False, True):
                        row = trial(task, level, seed, negative, hz=args.hz)
                        print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=file, flush=True)
                        total += 1
                        passed += int(row["passed"])
                        if not row["passed"]:
                            print("Unexpected result:", seed, level, task, row["control"], flush=True)
                print(f"seed {seed} {level} cumulative {passed}/{total}", flush=True)
    summary = dict(version=VERSION, workshop_version=workshop.VERSION, checked=total, passed=passed, failed=total-passed)
    (out/"summary.json").write_text(json.dumps(summary, indent=2)+"\n", encoding="utf-8")
    return int(passed != total)


if __name__ == "__main__":
    raise SystemExit(main())
