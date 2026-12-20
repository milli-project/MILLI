"""Map verified evidence to the design quantity, preserving legacy episode scores verbatim.

An evaluator can report a useful diagnostic (such as percentage overshoot) as its
local 'primary'. It is *not* a dimensioned benchmark field. Only the named design
measurement below may be compared with the corresponding workcell limit.
"""

from math import isfinite
from .expanded import DESIGN

_FIELDS = {
    "S01": "offset_mm",
    "S11": "repeat_error_mm",
    "S20": "offset_mm",
    "S21": "center_mm",
    "S22": "maximum_x_mm",
    "S23": "lateral_mm",
    "S27": "pointer_mm",
    "S29": "mismatch_mm",
}
_DIAGNOSTIC = {
    "S20": ("waveform_error", "%"),
    "S21": ("span_error", "mm"),
    "S22": ("proof_slip", "mm"),
    "S23": ("coverage", "fraction"),
    "S25": ("final_eccentricity", "mm"),
    "S27": ("mass_error", "g"),
    "S29": ("radius_target_error", "mm"),
    "S30": ("bubble_radial", "mm"),
}


def load_error(trace):
    """Worst deviation of either channel across both first qualifying load plateaux."""
    from .expanded.spring import HELIX, contact_mask, load_windows
    from .grading import Evidence

    units = {
        **{"held/" + g: "bit" for g in HELIX},
        "foot": "N",
        "crown": "N",
        "signal": "N",
        "rotation": "deg",
        "ecc": "mm",
    }
    v = Evidence(trace, units)
    windows = load_windows(v, contact_mask(v))
    out = []
    for goal, hits in zip((2.0, 4.0), windows):
        if not hits:
            continue
        a, b = hits[0]
        item = dict(
            target_N=goal, start=int(a), exclusive_end=int(b), hold_ms=float((b - a) * v.ms)
        )
        for q in ("signal", "crown"):
            values = v[q][a:b]
            item[q] = dict(
                mean_N=float(values.mean()),
                min_N=float(values.min()),
                max_N=float(values.max()),
                error_N=float(abs(values - goal).max()),
            )
        out.append(item)
    if len(out) != 2:
        return None, out
    return max(x[ch]["error_N"] for x in out for ch in ("signal", "crown")), out


def measured(key, grade, trace=None):
    """One dimensional comparison. A pass also requires every process and contact gate."""
    design = DESIGN[key]["primary"]
    limit = design["upper_inclusive"]
    field = _FIELDS.get(key, "primary")
    context = {}
    if key == "S05":
        value = max(grade["near_mm"], grade["far_mm"])
        field = "max(near_mm,far_mm)"
    elif key == "S25":
        if trace is None:
            raise ValueError("S25 requires the 2 kHz trace for the dual-channel dwell windows")
        value, context["plateaux"] = load_error(trace)
        field = "max_abs_load_error_N"
    elif key == "S26":
        points = grade["points"]
        value = max(x["error_mm"] for x in points) if len(points) == 5 else None
        field = "max(points.error_mm)"
    elif key == "S30":
        value = max(abs(grade["ax_deg"]), abs(grade["ay_deg"]))
        field = "max(abs(ax_deg),abs(ay_deg))"
    else:
        value = grade.get(field)
        if field not in grade and grade["pass_task"]:
            raise ValueError((key, field))
    # Suppress fallback zeros and one-sided measurements. A zero introduced by
    # initializing an accumulator is not evidence of a perfectly aligned task.
    missing = {
        "S09": {"no_inspection", "incomplete_turn", "missed_adjustment"},
        "S11": {"two_seatings"},
        "S13": {"land"},
        "S14": {"count"},
        "S15": {"sequence"},
        "S17": {"proof"},
        "S18": {"unseatedhigh", "unseatedlow"},
        "S20": {"no_drive"},
        "S23": {"start", "short"},
        "S24": {"onset"},
        "S28": {"passes"},
    }
    absent = sorted(missing.get(key, set()).intersection(grade["failures"]))
    if key == "S16" and any(p <= 0.006 for p in grade["peak_N"]):
        absent.append("both_target_pads")
    if key == "S26" and len(grade["points"]) != 5:
        absent.append("five_distinct_landings")
    if key == "S25" and value is None:
        absent.append("both_load_windows")
    if absent:
        context["missing_observations"] = absent
        value = None
    if value is not None:
        value = abs(float(value))
        if not isfinite(value):
            raise ValueError((key, value))
    if key in _DIAGNOSTIC:
        label, unit = _DIAGNOSTIC[key]
        context["legacy_primary"] = dict(field=label, unit=unit, value=grade["primary"])
    return dict(
        **design,
        field=field,
        value=value,
        within_bound=(value <= limit if value is not None else None),
        **context,
    )
