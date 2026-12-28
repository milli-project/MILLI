"""Counterfactual sensor faults for S04, S13 and S30. No camera renderer or edits to the run.

Reintegrate the verified baseline once. A counterfactual may consume the public
packet at t only if all earlier commands and camera calls still match exactly.
"""

import argparse
import json
from copy import deepcopy
from dataclasses import dataclass
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace

import numpy as np
from PIL import Image

from engine.milli_scientific.workcells.expanded import level
from engine.milli_scientific.workcells.grading import load
from engine.milli_scientific.workcells.policy import control
from engine.milli_scientific.workcells.session import Session
from engine.milli_scientific.workcells.verification import digest
from tools.check_scientific_campaign import inspect, phases, read, require

CHANNEL = {"S04": "head", "S13": "dial", "S30": "vial"}


@dataclass
class Recording:
    instruction: dict
    commands: np.ndarray
    packets: list
    frames: list


def integrate(path, audit):
    ep = read(path / "episode.json")
    require(ep["recording"]["engineering_sha256"] == audit["engineering_sha256"], "changed recording")
    require(audit["public_calls"] == audit["control_steps"], "expected step-only trial")
    frames = []
    for cap, receipt in zip(ep["captures"], ep["capture_receipts"], strict=True):
        with Image.open(path / cap["file"]) as image:
            pixels = np.array(image)
        require(digest(pixels) == receipt, "changed pixels")
        frames.append((cap["tick"], cap["lens"], pixels))
    with TemporaryDirectory() as tmp, np.load(path / "episode.npz", allow_pickle=False) as saved:
        commands = saved["actions"]
        require(digest(commands) == audit["actions"], "changed commands")
        with Session(ep["key"], tmp, seed=ep["seed"], **ep["setup_options"]) as session:
            goal = session.instruction
            packets = [session.observe()]
            for command in commands:
                packets.append(session.step(command))
            # Nothing from the verifier below is shared with the reference policy.
            trial = session._b
            require(trial.identity["compiled"] == audit["model"], "model changed")
            for name, actual in (
                ("states", trial.states),
                ("velocity", trial.samples),
                ("ctrls", trial.ctrls),
                ("feedback", trial.observations),
            ):
                require(np.array_equal(saved[name], actual), f"baseline {name} mismatch")
            trace = trial.audit.trace()
            recorded = load(path / "measure.npz")
            require(trace.units == recorded.units, "baseline units")
            for name in ("dt_ns", "samples", "endpoint"):
                require(np.array_equal(getattr(trace, name), getattr(recorded, name)), f"baseline {name}")
    return Recording(goal, commands, packets, frames)


class Diverged(Exception):
    """Never return an observation from the old trajectory after a fork."""


class Replay:
    def __init__(self, recording, fault, target_tick=None):
        self.data = recording
        self.instruction = deepcopy(recording.instruction)
        self.channel = CHANNEL[self.instruction["key"]]
        self.fault = fault
        self.target_tick = target_tick
        self.tick = self.frame = 0
        self.first = self.last = None
        self.changed = []
        self.dial = {}

    def observe(self):
        packet = deepcopy(self.data.packets[self.tick])
        if self.channel == "dial" and self.replace():
            old = self.data.packets[0]["display"]["dial"]
            if packet["display"]["dial"] != old:
                self.changed.append([self.tick, "dial"])
                packet["display"]["dial"] = old
        if self.channel == "dial":
            self.dial[self.tick] = float(packet["display"]["dial"])
        return packet

    def replace(self):
        return self.fault == "freeze" or (self.fault == "stale_reading" and self.tick == self.target_tick)

    def step(self, action):
        if self.frame < len(self.data.frames) and self.data.frames[self.frame][0] <= self.tick:
            raise Diverged("missed_image")
        if self.tick >= len(self.data.commands) or not np.array_equal(
            action, self.data.commands[self.tick]
        ):
            raise Diverged("command")
        self.tick += 1
        return self.observe()

    def image(self, camera):
        if self.frame >= len(self.data.frames):
            raise Diverged("extra_image")
        tick, lens, pixels = self.data.frames[self.frame]
        if (tick, lens["name"]) != (self.tick, camera):
            raise Diverged("image_schedule")
        self.frame += 1
        supplied = pixels
        if self.fault == "black_rgb" and "K" in lens:
            supplied = np.zeros_like(pixels)
        if camera == self.channel:
            if self.first is None:
                self.first = (lens, pixels)
            if self.replace():
                require(lens == self.first[0], "cannot freeze a moving camera")
                supplied = self.first[1]
            self.last = (self.tick, supplied, lens)
        if not np.array_equal(supplied, pixels):
            self.changed.append([self.tick, camera])
        return supplied.copy(), deepcopy(lens)

    def check_end(self):
        if self.tick != len(self.data.commands) or self.frame != len(self.data.frames):
            raise Diverged("early_return")


def reading(port, events):
    """Return the controller's logged value or a labelled post-hoc pixel read."""

    def event(tag):
        return next(x for x in reversed(events) if x["event"] == tag)

    if port.channel == "dial":
        item = event("measurement")
        zero = event("zero")
        value = item["value"] - zero["value"]
        return {
            "tick": item["tick"],
            "zero_tick": zero["tick"],
            "field": "measurement_minus_zero",
            "value": float(value),
            "unit": "mm",
        }
    if port.channel == "head":
        item = event("power")
        return {"tick": item["tick"], "field": "power", "value": float(item["input"]), "unit": "1"}
    # S30 calls observe() but discards its final result. Decode only from the
    # frame actually returned, without adding a controller event or camera call.
    tick, pixels, lens = port.last
    xy = level.observe(SimpleNamespace(photo=lambda *_: (pixels, lens)))
    return {
        "tick": tick,
        "field": "posthoc_bubble_radius",
        "pixels_mm": lens["pixels_mm"],
        "value": float(np.linalg.norm(xy)),
        "unit": "mm",
    }


def compare_meter(readout, trace):
    """Use qpos-derived readings at command boundaries, never neighbouring contact times."""

    def at(field, tick):
        i = 40 * tick
        require(
            trace.units[field] == readout["unit"] and 0 < i <= len(trace.samples), "meter clock or units"
        )
        # motion.advance samples after each mj_step. These fields use updated
        # joint positions directly. At the end use the independent forward pass.
        row = trace.endpoint if i == len(trace.samples) else trace.samples[i - 1]
        return float(row[trace.index[field]])

    tick = readout["tick"]
    if readout["field"] == "measurement_minus_zero":
        expected = at("dial_mm", tick) - at("dial_mm", readout["zero_tick"])
        resolution = 0.01
    elif readout["field"] == "power":
        expected = at("power", tick)
        resolution = 1e-6
    else:
        require(readout["field"] == "posthoc_bubble_radius", "unknown measurement")
        expected = at("radial", tick)
        resolution = 1.0 / readout["pixels_mm"]
    delta = abs(expected - readout["value"])
    return {
        "physical": expected,
        "absolute_error": delta,
        "resolution": resolution,
        "error_in_divisions_or_pixels": delta / resolution,
    }


def public_check(readout, goal, dial):
    """Diagnostic using only delivered values and nominal public task limits."""
    key = goal["key"]
    if key == "S04":
        # Campaign protocol fixes source=1. The public drawing states the dark baseline.
        quantity = "power_above_dark"
        value, limit = readout["value"] - goal["layout"]["base"], 0.0004
    elif key == "S30":
        quantity = "bubble_radius"
        value, limit = readout["value"], 0.30
    else:
        # Fourteen 50 Hz points span 260 ms, enclosing the required 250 ms.
        # A low range alone cannot establish contact or rule out a stuck dial.
        tick = readout["tick"]
        times = range(tick - 13, tick + 1)
        if not all(t in dial for t in times):
            return {"status": "insufficient_history"}
        quantity = "260_ms_dial_range"
        value, limit = float(np.ptp([dial[t] for t in times])), 0.01
    return {
        "quantity": quantity,
        "value": value,
        "unit": readout["unit"],
        "limit": limit,
        "status": "warning" if value > limit + 1e-12 else "within_limit",
    }


def replay(data, fault="recorded", target_tick=None):
    port = Replay(data, fault, target_tick)
    try:
        result = control(port)
        port.check_end()
        require(result["ticks"] == port.tick and result["policy"] == "native", "unexpected controller")
        decoded = reading(port, result["events"])
        outcome = {
            "status": "identical_commands_and_requests",
            "readout": decoded,
            "public_check": public_check(decoded, port.instruction, port.dial),
        }
    except Diverged as exc:
        outcome = {"status": "diverged", "reason": str(exc)}
    except ValueError as exc:
        # Only an expected decoder rejection counts as a perception response.
        if (
            fault != "black_rgb"
            or port.channel != "head"
            or not (
                exc.args and isinstance(exc.args[0], tuple) and exc.args[0][0] == "panel not illuminated"
            )
        ):
            raise
        outcome = {"status": "decoder_rejected", "reason": exc.args[0][0]}
    if fault == "recorded" or not port.changed:
        require("readout" in outcome, "unmodified replay diverged")
    require(fault == "recorded" or port.changed, "fault never changed a public input")
    return {
        **outcome,
        "matched_commands": port.tick,
        "matched_requests": port.frame,
        "first_altered_input": port.changed[0] if port.changed else None,
        "altered_inputs": len(port.changed),
    }


def probe(root, cell, phase, **settings):
    audit = inspect(root, cell, phase, **settings)
    require(audit["status"] == "passed", f"{cell} needs one completed passing reference trial: {audit}")
    path = root / cell / audit["episode"]
    data = integrate(path, audit)
    base = replay(data)
    original = base["readout"]
    stale = replay(data, "stale_reading", original["tick"])
    trace = load(path / "measure.npz")
    base["meter_check"] = compare_meter(original, trace)
    require(stale["altered_inputs"] == 1, "stale injection did not change exactly one input")
    if "readout" in stale:
        changed = stale["readout"]
        require(changed["tick"] == original["tick"], "readout time changed")
        stale["absolute_readout_change"] = abs(changed["value"] - original["value"])
        stale["meter_check"] = compare_meter(changed, trace)
    return {
        "cell": cell,
        "channel": CHANNEL[cell],
        "source": {
            k: audit[k]
            for k in (
                "episode",
                "backend",
                "samples",
                "visual_profile",
                "seed",
                "actions",
                "states",
                "engineering_sha256",
                "control_steps",
                "physical_steps",
                "measurement",
            )
        },
        "recorded": base,
        "black_rgb": replay(data, "black_rgb"),
        "freeze": replay(data, "freeze"),
        "stale_reading": stale,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Completed campaign root, containing Sxx/Sxx-*")
    parser.add_argument("--backend", choices=("cycles", "mujoco"), default="cycles")
    parser.add_argument("--cells", choices=CHANNEL, nargs="+", default=list(CHANNEL))
    parser.add_argument("--samples", type=int, default=12)
    parser.add_argument(
        "--profile", choices=("realistic", "reference-r1", "reference"), default="reference"
    )
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out", type=Path, help="Create new JSON file instead of stdout")
    args = parser.parse_args()
    try:
        require(len(args.cells) == len(set(args.cells)), "duplicate cells")
        state = phases(args.root)
        rows = [
            probe(
                args.root,
                cell,
                state.get(cell),
                backend=args.backend,
                seed=args.seed,
                samples=args.samples,
                profile=args.profile,
            )
            for cell in args.cells
        ]
        text = json.dumps(rows, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
        if args.out:
            with args.out.open("x", encoding="utf-8") as file:
                file.write(text)
        else:
            print(text, end="")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
