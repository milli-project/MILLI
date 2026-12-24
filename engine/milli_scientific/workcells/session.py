"""User policy interface. Observation packets never contain an instrument state vector.

A Session instance represents one initialisation on the same clocks as the reference.
Explicit finish() writes the complete trial including unsuccessful outcomes.
"""

from copy import deepcopy
from pathlib import Path
from time import monotonic
import numpy as np
from engine.milli_robots.motion import validate_action
from .benchtest import persist
from .placement import build
from .camera import capture
from .gates import profile as screens
from .sensor import acquisition, readings

PUBLIC = {
    "S01": ("center_mm", "R", "target"),
    "S05": ("centers_mm", "ports_mm"),
    "S11": ("origin_mm", "R"),
    "S26": ("origin_mm", "R", "points_mm"),
}


class Session:
    """One public joint-control episode. Units are rad, m, rad/s, s unless noted."""

    def __init__(self, key, path, *, seed=0, variant=None, cycles=0, robot=None, spatial=None, paired=False):
        self._key = key
        self._path = Path(path)
        self._seed = int(seed)
        self._variant = deepcopy(variant)
        self._cycles = int(cycles)
        if self._cycles < 0:
            raise ValueError("negative sample count")
        self._module, self._b = build(key, self._seed, self._variant, robot=robot,
                                      spatial=spatial, paired=paired)
        self._entered = False
        self._closed = False
        self._finished = False

    @property
    def space(self):
        return deepcopy(self._b.space)

    @property
    def instruction(self):
        b = self._b
        layout = ( {n: deepcopy(b.scene.layout[n]) for n in PUBLIC[self._key]}
                  if self._key in PUBLIC else deepcopy(b.scene.layout["public"]) )
        if self._key == "S01":
            layout["tie_direction"] = -1 if b.scene.steps == -3 else 1
        if self._key == "S26":
            layout["nominal_mm"] = b.scene.nominal.tolist()
        return dict(
            key=self._key,
            robot=b.scene.robot,
            installation=deepcopy(b.scene.layout.get("installation")),
            arms=[a.side for a in b.arms],
            hz=b.hz,
            cameras=[c["name"] for c in b.rig.poses(b.d)]+list(getattr(b.scene,"ports",())),
            layout=layout,
        )

    def __enter__(self):
        if self._entered or self._closed:
            raise RuntimeError("one episode per session")
        self._path.mkdir(parents=True, exist_ok=True)
        if any(self._path.iterdir()):
            raise FileExistsError("choose an empty output directory")
        self._start = monotonic()
        self._context = acquisition(self._b, self._path, self._cycles)
        self._context.__enter__()
        self._entered = True
        return self

    def __exit__(self, typ, val, tb):
        self._closed = True
        return self._context.__exit__(typ, val, tb)

    def _check(self):
        if self._closed or self._finished or not self._entered:
            raise RuntimeError("outside active episode")

    def observe(self):
        self._check()
        b = self._b
        packet = {name: array.copy() for name, array in b.feedback.items()}
        packet["tick"] = len(b.actions)
        if self._key == "S26":
            packet["grams"] = round(readings(b)["weigh"], 2)
        if hasattr(b.scene, "indicate"):
            packet["display"] = b.scene.indicate(b.m,b.d)
        return packet

    def step(self, command):
        """One joint command per arm with a final opening in metres. Hold for 20 ms."""
        self._check()
        a = np.asarray(command, dtype=float).copy()
        validate_action(a, self._b.space, self._b.command)
        self._b.act(a)
        return self.observe()

    def image(self, cam="head"):
        """Return one RGB image and its calibration. No integration during exposure."""
        self._check()
        if cam not in self.instruction["cameras"]:
            raise ValueError(cam)
        b = self._b
        label=f"frame-{len(b.captures):06d}"
        if cam in getattr(b.scene, "ports", ()):
            image,lens=b.scene.expose(b.m,b.d,cam)
            if image.shape!=(240,240) or image.dtype!=np.uint8 or lens["name"]!=cam:
                raise ValueError("invalid microscope or metrology camera")
            b.captures.append((len(b.actions),label,lens,image.copy()))
        else:
            image, lens = capture(b, cam, label)
        return image.copy(), deepcopy(lens)

    def profile(self, commands=None):
        """S05 only. Hold by default or stream 116 joint targets during readout."""
        self._check()
        if self._key != "S05":
            raise ValueError("profilers only fitted on S05")
        b = self._b
        if commands is not None:
            commands = np.array(commands, dtype=float, copy=True)
            if commands.shape != (116, *b.space.shape):
                raise ValueError("one 116-step joint trajectory required")
            for u in commands:
                validate_action(u, b.space, b.command)
        return tuple(pixel.copy() for pixel in screens(b, f"read-{len(b.captures):06d}", commands))

    def challenge(self):
        """Run the calibrated bench load cycle. Hold both arm commands. No caller-selected force."""
        self._check()
        b = self._b
        if self._key not in {"S03", "S17", "S22"} or not b.actions:
            raise ValueError("load fixture unavailable")
        load=float(b.scene.proof_load)
        if b.aux.shape!=(1,) or not np.isfinite(load):
            raise RuntimeError("load fixture fault")
        for ramp in [.25,.5,.75]+[1.]*16+[.75,.50,.25,0.,0.]:
            b.aux[0]=load*ramp
            b.act(b.actions[-1])
        return self.observe()

    def finish(self):
        self._check()
        if not self._b.actions:
            raise ValueError("no commands")
        self._finished = True
        _, record = persist(
            self._b,
            self._module,
            self._path,
            self._start,
            self._seed,
            self._variant,
            {"external": True},
            True,
            50,
            None,
            self._cycles,
        )
        from .skin import verify

        surfaces = verify(self._path, 50, True, 0.1)
        success = all(
            (
                record["evaluation"]["pass_task"],
                record["geometry"]["valid"],
                record["mesh"]["valid"],
                surfaces["visible"]["valid"],
            )
        )
        return dict(
            success=bool(success),
            score=record["evaluation"],
            episode=self._path / "episode.json",
            state=record["state_hash"],
        )
