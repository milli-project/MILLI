"""Separate process controller and simulated workcell over a private local pipe.

The child is started with only a file descriptor. It receives no variant, seed,
internal instrument state or score. Non-default arms use public command examples. This is an API test, not a security boundary.
"""

import argparse
from collections import Counter
from hashlib import sha256
import json
from multiprocessing import Pipe
from multiprocessing.connection import Connection
from pathlib import Path
import subprocess
import sys


class Port:
    def __init__(self, pipe):
        self.pipe = pipe
        self.instruction = self.request("instruction")

    def request(self, name, *args):
        self.pipe.send((name, args))
        return self.pipe.recv()

    def observe(self):
        return self.request("observe")

    def image(self, cam):
        return self.request("image", cam)

    def profile(self, commands=None):
        return self.request("profile", commands)

    def challenge(self):
        return self.request("challenge")

    def step(self, command):
        return self.request("step", command)


def controller(fd):
    from .policy import control

    with Connection(fd) as channel:
        api = Port(channel)
        result = control(api)
        channel.send(("stop", result))


def workcell(task, out, *, seed=0, variant=None, samples=0, comparison=None, robot=None, spatial=None, paired=False):
    from .session import Session
    from .verification import verify_pack, ensure
    from .benchtest import dump

    calls = Counter()
    images = []
    with Session(task, out, seed=seed, variant=variant, cycles=samples, robot=robot, spatial=spatial, paired=paired) as s:
        host, guest = Pipe()
        with host, guest:
            proc = subprocess.Popen(
                [sys.executable, "-m", __package__ + ".live", "--control-fd", str(guest.fileno())],
                pass_fds=(guest.fileno(),),
                stdin=subprocess.DEVNULL,
            )
            guest.close()
            try:
                while True:
                    try:
                        op, args = host.recv()
                    except EOFError as exc:
                        # Give the worker time to flush its original exception.
                        code = proc.wait(timeout=15)
                        raise RuntimeError(f"controller exited with status {code}") from exc
                    calls[op] += 1
                    if op == "stop":
                        report = args
                        break
                    if op == "instruction":
                        reply = s.instruction
                    elif op in {"step", "observe", "image", "profile", "challenge"}:
                        reply = getattr(s, op)(*args)
                    else:
                        raise ValueError("unexpected request")
                    if op == "image":
                        images.append(sha256(reply[0].tobytes()).hexdigest())
                    if op == "profile":
                        images.extend(sha256(p.tobytes()).hexdigest() for p in reply)
                    host.send(reply)
                ensure(proc.wait(timeout=30) == 0, "controller process")
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait()
        verdict = s.finish()
    e = verify_pack(out)
    ensure(
        report["ticks"] == calls["step"] + 116 * calls["profile"] + 24 * calls["challenge"] == round(50 * e["physics_s"]),
        "clock",
    )
    targets = [[c["tick"], c["lens"]["name"]] for c in e["captures"]]
    ensure(targets == [d[:2] for d in report["measurements"]], "acquisition times")
    from PIL import Image

    originals = []
    for c in e["captures"]:
        with Image.open(out / c["file"]) as im:
            originals.append(sha256(im.tobytes()).hexdigest())
    ensure(images == originals, "transported pixels")
    check = None
    if comparison:
        other = verify_pack(comparison)
        check = dict(
            initial=e["identity"] == other["identity"],
            action=e["action_hash"] == other["action_hash"],
            state=e["state_hash"] == other["state_hash"],
            score=e["evaluation"] == other["evaluation"],
        )
    result = dict(
        key=task,
        passed=verdict["success"],
        state=e["state_hash"],
        action=e["action_hash"],
        pixels_sha256=images,
        calls=dict(calls),
        controller=report,
        comparison=check,
    )
    dump(out / "live.json", result)
    print(task, "live", result["passed"], dict(calls), check, flush=True)
    ensure(verdict["success"], "operation did not pass")
    if check is not None:
        ensure(all(check.values()), "different public client output")
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    from .benchtest import WORK
    p.add_argument("task",nargs="?",choices=sorted(WORK))
    p.add_argument("out", nargs="?", type=Path)
    p.add_argument("--control-fd", type=int, help=argparse.SUPPRESS)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--variant", type=json.loads)
    p.add_argument("--samples", type=int, default=0)
    p.add_argument("--compare", type=Path)
    a = p.parse_args()
    if a.control_fd is not None:
        controller(a.control_fd)
    elif a.task and a.out:
        workcell(
            a.task, a.out, seed=a.seed, variant=a.variant, samples=a.samples, comparison=a.compare
        )
    else:
        p.error("supply task and output directory")
