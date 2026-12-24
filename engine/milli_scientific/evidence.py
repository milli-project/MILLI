"""Substep measurement streams. Regrading never invents unobserved time."""

from dataclasses import dataclass
from hashlib import sha256
from math import isfinite
from pathlib import Path
import json

import numpy as np
from milli_eval import v2_rules as v2
from milli_eval.common import dumps
from milli_eval.protocol_v2 import _everyday_motion_ok


@dataclass(frozen=True)
class Band:
    name: str
    unit: str
    low: float
    high: float

    def __post_init__(self):
        if (
            not self.name
            or not self.unit
            or not all(map(isfinite, (self.low, self.high)))
            or self.low > self.high
        ):
            raise ValueError("invalid closed interval")


@dataclass(frozen=True)
class Window:
    key: str
    axis: str
    bands: tuple[Band, ...]
    hold_ns: int
    terminal: bool = True
    requires: tuple[str, ...] = ()

    def __post_init__(self):
        if (
            type(self.hold_ns) is not int
            or self.hold_ns <= 0
            or not self.bands
            or self.axis not in v2.AXES
        ):
            raise ValueError("invalid hold or capability")

    def _evaluate(self, metrics):
        """Consume only intervals after completion of all earlier stages."""
        trace = metrics["trace"]
        done = metrics["completion"]
        if any(k not in done for k in self.requires):
            return None
        start = max((done[k] for k in self.requires), default=0)
        valid = np.ones(len(trace.dt_ns), dtype=bool)
        valid[:start] = False
        if self.terminal and trace.endpoint is None:
            return None
        for band in self.bands:
            if trace.units.get(band.name) != band.unit:
                return None
            column = trace.index[band.name]
            if self.terminal and not band.low <= trace.endpoint[column] <= band.high:
                return False
            col = trace.samples[:, column]
            valid &= (col >= band.low) & (col <= band.high)
        elapsed = np.cumsum(trace.dt_ns, dtype=np.int64)
        runs = elapsed - np.maximum.accumulate(np.where(valid, 0, elapsed))
        if self.terminal:
            # Only the final uninterrupted run may satisfy a terminal stage.
            runs[elapsed <= elapsed[-1] - runs[-1]] = 0
        hits = np.flatnonzero(runs >= self.hold_ns)
        if not len(hits):
            return False
        done[self.key] = int(hits[0]) + 1
        return True

    def check(self, trace):
        return self._evaluate(dict(trace=trace, completion={}))

    def rule(self):
        return v2.Rule(
            self.key,
            self.axis,
            ",".join(b.name for b in self.bands),
            " & ".join(f"{b.low} <= {b.name} <= {b.high} {b.unit}" for b in self.bands),
            "ns",
            ("terminal" if self.terminal else "continuous") + f" {self.hold_ns}",
            self._evaluate,
            self.requires,
        )


class Trace:
    """One row per integrated interval, no trigger from a render or a command edge."""

    def __init__(self, units, dt_ns, samples, *, endpoint=None, run_id=""):
        self.run_id = run_id
        self.endpoint = (
            None if endpoint is None else np.asarray(endpoint, dtype=np.float64)
        )
        self.units = dict(units)
        self.index = {k: i for i, k in enumerate(units)}
        self.dt_ns = np.asarray(dt_ns)
        self.samples = np.asarray(samples, dtype=np.float64)
        if (
            not self.units
            or self.dt_ns.ndim != 1
            or not len(self.dt_ns)
            or self.dt_ns.dtype.kind != "i"
            or np.any(self.dt_ns <= 0)
            or self.samples.shape != (len(self.dt_ns), len(self.units))
            or not np.isfinite(self.samples).all()
            or not isinstance(self.run_id, str)
            or (
                self.endpoint is not None
                and (
                    self.endpoint.shape != (len(self.units),)
                    or not np.isfinite(self.endpoint).all()
                )
            )
        ):
            raise ValueError("missing, invalid or unaligned physical evidence")

    def bind_geometry(self, geometry):
        """Bind the geometry report to the rig, channel order, clock and raw rows.

        Scoring thresholds are deliberately excluded to support regrading.
        """
        report = dict(geometry)
        report.pop("evidence_sha256", None)
        meta = [
            self.run_id,
            list(self.units.items()),
            report,
            len(self.dt_ns),
            self.endpoint is not None,
        ]
        h = sha256(dumps(meta).encode("utf8"))
        h.update(self.dt_ns.astype("<i8", copy=False).tobytes())
        h.update(self.samples.astype("<f8", copy=False).tobytes())
        if self.endpoint is not None:
            h.update(self.endpoint.astype("<f8", copy=False).tobytes())
        report["evidence_sha256"] = h.hexdigest()
        return report

    def save(self, path):
        with Path(path).open("xb") as out:
            np.savez_compressed(
                out,
                units=json.dumps(list(self.units.items())),
                dt_ns=self.dt_ns,
                samples=self.samples,
                run_id=self.run_id,
                endpoint=[] if self.endpoint is None else self.endpoint,
            )

    @classmethod
    def read(cls, path):
        with np.load(path, allow_pickle=False) as raw:
            return cls(
                dict(json.loads(str(raw["units"]))),
                raw["dt_ns"],
                raw["samples"],
                endpoint=raw["endpoint"]
                if "endpoint" in raw and raw["endpoint"].size
                else None,
                run_id=str(raw["run_id"]) if "run_id" in raw else "",
            )


def assess(windows, trace, geometry, expected_ns, *, fault=None):
    """Use the existing five-axis evidence states including UNKNOWN and INVALID."""

    def verified(m):
        # Preserve the existing robot gate, including latched contacts and
        # penetration peaks. A bare {valid, steps} cannot prove compliance.
        safe = _everyday_motion_ok(
            dict(geometry=geometry, ticks=len(trace.dt_ns), fault=fault or "")
        )
        if safe is not True:
            return safe
        if (
            not trace.run_id
            or type(expected_ns) is not int
            or int(trace.dt_ns.sum()) != expected_ns
            or not isinstance(geometry.get("instrument"), list)
            or trace.bind_geometry(geometry)["evidence_sha256"]
            != geometry.get("evidence_sha256")
        ):
            return None
        return True

    rules = [
        v2.Rule(
            "runtime_valid",
            "validity",
            "fault",
            "solver and timestep valid",
            "bool",
            "episode",
            lambda m: fault in (None, "", "unreachable_pose"),
        ),
        v2.Rule(
            "geometry_valid",
            "quality",
            "geometry",
            "complete and compliant",
            "bool",
            "every substep",
            verified,
        ),
    ]
    completion = {}
    result = v2.evaluate(
        v2.validate([*rules, *(w.rule() for w in windows)]),
        dict(trace=trace, completion=completion),
    )
    result["completed_after_steps"] = completion
    return result
