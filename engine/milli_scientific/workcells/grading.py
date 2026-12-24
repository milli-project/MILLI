"""State-only grading. No commands, camera selection, solver markers or IK targets."""

import numpy as np
from engine.milli_scientific.evidence import Trace


def blocks(mask, minimum=1):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype("i1")))
    return [(int(a), int(b)) for a, b in edges.reshape(-1, 2) if b - a >= minimum]


def load(path):
    with np.load(path, allow_pickle=False) as f:
        return Trace(
            dict(zip(f["names"], f["units"])), f["dt_ns"], f["samples"], endpoint=f["endpoint"]
        )


class Evidence:
    """Expose complete integrated rows and a separate zero-duration final pose."""

    def __init__(self, trace, units):
        if not len(trace.samples) or not np.all(trace.dt_ns == 500000) or trace.endpoint is None:
            raise ValueError("requires contiguous 2 kHz trace including terminal guard")
        if any(trace.units.get(k) != v for k, v in units.items()):
            raise ValueError("missing measurement or wrong unit")
        self.trace = trace
        self.N = len(trace.dt_ns)
        self.ms = 0.5
        self.fails = []
        self.fields = {
            k: np.r_[trace.samples[:, i], trace.endpoint[i]] for k, i in trace.index.items()
        }

    def __getitem__(self, k):
        return self.fields[k]

    def steps(self, ms):
        return round(ms / self.ms)

    def require(self, ok, reason):
        if not bool(ok) and reason not in self.fails:
            self.fails.append(reason)
        return bool(ok)

    def finish(self, **metrics):
        return dict(pass_task=not self.fails, failures=self.fails, **metrics)

    def terminal(self, mask, ms):
        bad = np.flatnonzero(~mask)
        start = bad[-1] + 1 if len(bad) else 0
        duration = max(0, (self.N - start) * self.ms)
        return bool(mask[-1] and duration >= ms), duration
