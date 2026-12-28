"""Audit short M3 contact controls before plotting their step-size sensitivity."""
import json
import math

import numpy as np

from tools.m3_loads import fingerprint
from tools.m3_thread_friction import CONDITIONS


def summary(rows):
    """Require the complete paired design, without testing for a preferred trend."""
    groups = {}
    conditions = set(CONDITIONS)
    for row in rows:
        group = (row["trial"], row["start_ms"], row["duration_ms"])
        tick, key = row["step_us"], row["condition"]
        trials = groups.setdefault(group, {}).setdefault(tick, {})
        if (key in trials or key not in conditions or tick not in (31.25, 62.5, 125.)
                or tick*row["substeps"] != row["duration_ms"]*1000
                or not all(math.isfinite(x) for x in row.values() if type(x) in (float, int))):
            raise ValueError(f"Invalid or repeated condition {group}, {tick}, {key}")
        mu = {"lower": .3, "higher": .6}.get(key, .45)
        observed = row["effective_mu"]
        if (observed["thread"] != [[mu, mu]] or observed["guide"] not in ([], [[.45, .45]])):
            raise ValueError(f"Unexpected contact coefficient in {group}")
        trials[key] = row
    if not groups:
        raise ValueError("No friction tests")
    result = []
    for (trial, start, span), steps in sorted(groups.items()):
        if 125. not in steps or len(steps) < 2:
            raise ValueError("Need a native and a refined step")
        settings = set()
        for tick, trials in sorted(steps.items(), reverse=True):
            if trials.keys() != conditions:
                raise ValueError("Incomplete contact controls")
            for record in trials.values():
                settings.add((record["start_sha256"], record["motor_sha256"]))
            if len(settings) != 1:
                raise ValueError("Mismatched control stream or initial state")
            for control in ("female_only", "identity"):
                reference = dict(trials["native"], condition=control)
                if trials[control] != reference:
                    raise ValueError(f"{control} unexpectedly changed measured dynamics")
            items = [trials[k] for k in ("lower", "native", "higher")]
            result.append(dict(trial=trial, start_ms=start, duration_ms=span, step_us=tick,
                               mean_torque_mNm=[c["torque_mean_mNm"] for c in items],
                               rotation_deg=[c["rotation_deg"] for c in items],
                               advance_um=[c["advance_um"] for c in items]))
    return result


def attach(source, recording, folder):
    rows = [json.loads(line) for line in source.read_text().splitlines()]
    table = summary(rows)
    if recording["mode"] != "drive" or recording.get("variant", "base") != "base":
        raise ValueError("Only attach the original tightening test")
    with np.load(folder/"intervals.npz", allow_pickle=False) as a:
        lookup = dict(zip(a["sample_ms"], a["states"], strict=True))
        commands = a["commands"]
        for r in rows:
            begin = r["start_ms"]
            end = begin+r["duration_ms"]
            if (recording["trial"] != r["trial"] or begin not in lookup or end not in lookup
                    or r["motor_sha256"] != fingerprint(commands[begin:end])
                    or r["start_sha256"] != fingerprint(lookup[begin])
                    or (r["condition"] == "native" and r["step_us"] == 125.
                        and r["end_sha256"] != fingerprint(lookup[end]))):
                raise ValueError("Friction data belongs to a different M3 recording")
    return dict(cases=table, measurements=rows)
