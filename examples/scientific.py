"""Run the Scientific reference controller using only milli.robot/1 and its public sensors."""

import argparse
import json
from pathlib import Path

from milli_sim import environment


class LabPolicyPort:
    """Translate the step result to the instrument controller's observation packet."""

    def __init__(self, env, observation):
        self.env = env
        self.packet = observation
        self.instruction = env.instruction

    def observe(self):
        return {
            k: v for k, v in self.packet.items() if k not in ("time_s", "instruction")
        } | self.env.instrument()

    def step(self, action):
        self.packet, _, ended, timed_out, _ = self.env.step(action)
        if ended or timed_out:
            raise RuntimeError("Command budget exhausted during reference run")
        return self.observe()

    def image(self, camera):
        return self.env.image(camera)

    def profile(self):
        pair = self.env.profile()
        self.packet = self.env.observe()
        return pair

    def challenge(self):
        self.packet = self.env.challenge()
        return self.observe()


def run(key, seed, out, cycles=0):
    with environment(
        task_id=key, command="joint", observation="proprio", hz=50, out=out, cycles=cycles
    ) as (case, env):
        from engine.milli_scientific.workcells.policy import control

        observation, _ = env.reset(seed=seed)
        log = control(LabPolicyPort(env, observation))
        result = env.finish()
        if log["ticks"] * 40 != result["ticks"]:
            raise RuntimeError("Reference and solver clocks disagree")
        return dict(
            episode=str(env.path),
            key=case.key,
            robot=case.arm,
            captures=len(log["measurements"]),
            seconds=result["elapsed_s"],
            accepted=result["strict"],
            measurement=result["measurement"],
            failures=result["score"]["failures"],
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", nargs="?", default="S17")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--cycles",
        type=int,
        default=0,
        help="Optional Cycles samples per supported mounted sensor exposure",
    )
    args = parser.parse_args()
    result = run(args.task, args.seed, args.out, args.cycles)
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return int(not result["accepted"])


if __name__ == "__main__":
    raise SystemExit(main())
