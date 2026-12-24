"""Developer-only invalidation plan, never a substitute for release evaluation."""

from dataclasses import dataclass, fields
from milli_eval.common import fingerprint


@dataclass(frozen=True)
class RunKey:
    robot: str
    simulator: str
    components: dict
    layout: dict
    actions: str
    sensors: str
    measurements: str
    end_condition: str
    scoring: str
    appearance: str
    presentation: str

    def snapshot(self):
        result = {}
        for f in fields(self):
            value = getattr(self, f.name)
            if not value:
                raise ValueError(f"missing dependency: {f.name}")
            result[f.name] = fingerprint(value)
        return result


def recheck(before, after, *, evidence_complete, closed_loop):
    required = {f.name for f in fields(RunKey)}
    if set(before) != required or set(after) != required:
        raise ValueError("incomplete run key")
    changes = {k for k in before if before[k] != after[k]}
    rerun = (
        bool(changes - {"scoring", "sensors", "appearance", "presentation"})
        or not evidence_complete
    )
    visual = bool(changes & {"appearance", "sensors"})
    rerun = rerun or (closed_loop and visual)
    return dict(
        changed=sorted(changes),
        simulate=rerun,
        score=rerun or "scoring" in changes,
        views=rerun or visual,
        publish=bool(changes) or rerun,
    )
