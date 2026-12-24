"""Federate domain catalogs without changing historical plans or asset signatures."""

from collections import Counter
import json
import math
from pathlib import Path
import re
from urllib.parse import urlsplit

from engine.milli_robots import MODELS, available
from . import protocol_v2
from .common import fingerprint, require

SPEC = Path(__file__).resolve().parents[1] / "engine/milli_scientific/tasks.json"
DESIGN = "scientific-p1-v1"
SCIENTIFIC_PROTOCOL = "milli-scientific/1"
TEXT = "name slug device fact gap module sequence precision success reject test scene feedback".split()


def validate(rows):
    require(isinstance(rows, list) and len(rows) == 30, "incomplete Scientific design")
    names = set()
    for i, row in enumerate(rows, 1):
        require(type(row["id"]) is int and row["id"] == i, "unordered design ID")
        require(
            all(isinstance(row.get(k), str) and row[k].strip() for k in TEXT),
            f"S{i:02}: text",
        )
        require(
            re.fullmatch(r"[a-z0-9]+(-[a-z0-9]+)*", row["slug"])
            and row["slug"] not in names,
            "invalid or duplicate slug",
        )
        names.add(row["slug"])
        require(
            row["drawing"] in {"open", "partial", "public", "manual"}, "drawing scope"
        )
        require(
            row["arms"] in {1, 2} and row["tier"] in {"A", "B", "C"},
            "invalid platform spec",
        )
        require(re.search("[0-9]", row["precision"]), "quantified precision required")
        primary = row["primary"]
        limit = primary["upper_inclusive"]
        require(
            primary["label"]
            and primary["unit"] in {"mm", "um", "deg", "N", "%"}
            and type(limit) in {int, float}
            and math.isfinite(limit)
            and limit > 0,
            "invalid primary gate",
        )
        require(
            type(row["pilot"]) is bool
            and row["axes"]
            and set(row["axes"]) <= set(protocol_v2.AXES),
            "missing task capabilities",
        )
        require(
            row["coverage"] in {"核心开放", "局部开放", "同类参考"}
            and (row["coverage"] == "核心开放") == (row["drawing"] == "open"),
            "source scope mismatch",
        )
        require(row["sources"], "missing reference")
        for ref in row["sources"]:
            url = urlsplit(ref["url"])
            require(
                url.scheme in ("http", "https")
                and url.hostname
                and ref["label"]
                and ref["scope"],
                "invalid reference",
            )
    return rows


def designs():
    return validate(json.loads(SPEC.read_text(encoding="utf8")))


def scientific_robots():
    """Restrict Scientific to its commissioned mounts, independent of the Everyday roster."""
    from engine.milli_scientific.workcells.registry import ROBOTS

    mounts = json.loads((SPEC.parent / "workcells/installations.json").read_text(encoding="utf8"))
    installed = {key.partition("/")[2] for key in mounts}
    robots = tuple(robot for robot in available() if robot in installed)
    require(robots and set(mounts) == {f"{key}/{robot}" for key in ROBOTS for robot in robots},
            "incomplete or unregistered Scientific mounts")
    return robots


def scientific():
    """Register single-platform runs separately from the 63-task public scorecard."""
    from engine.milli_scientific.workcells.registry import ROBOTS
    robots = scientific_robots()
    result = {}
    for row in designs():
        key = "scientific/" + row["slug"]
        candidates = [k for k in robots if row["arms"] == 1 or MODELS[k].dual]
        workcell = f"S{row['id']:02d}"
        default_robot = ROBOTS[workcell]
        require(default_robot in candidates, "invalid workcell arm count")
        result[key] = dict(
            domain="scientific",
            native_id=key,
            task=key,
            zh=row["name"],
            robots=candidates.copy(),
            default_robot=default_robot,
            candidates=candidates,
            status="engineering",
            workcell=workcell,
            scorecard=False,  # Independent of the 63-task protocol.
            score_protocol=SCIENTIFIC_PROTOCOL,
            spec=row,
            spec_sha256=fingerprint(row),
        )
    return result


def catalog(*, include_designs=False):
    frozen = protocol_v2.catalog().copy()
    if include_designs:
        planned = scientific()
        require(not frozen.keys() & planned.keys(), "duplicate task key")
        frozen.update(planned)
    return frozen


def listing():
    rows = catalog(include_designs=True)
    return dict(
        version=DESIGN,
        legacy_sha256=protocol_v2.digest(),
        by_domain=dict(Counter(v["domain"] for v in rows.values())),
        # Preserve the public scorecard count.
        runnable=sum(bool(v["robots"]) for v in protocol_v2.catalog().values()),
        engineering_runnable=sum(v.get("status") == "engineering" for v in rows.values()),
        engineering_pairs=sum(len(v["robots"]) for v in rows.values() if v["domain"] == "scientific"),
        total_runnable=sum(bool(v["robots"]) for v in rows.values()),
        design_sha256=fingerprint([v["spec"] for v in rows.values() if "spec" in v]),
    )


def design(key):
    for row in scientific().values():
        if key in (row["task"], f"S{row['spec']['id']:02}"):
            return row
    raise ValueError(f"unknown Scientific task {key!r}")


def require_runnable(key, robot):
    record = design(key)
    if robot not in record["robots"]:
        if robot not in scientific_robots():
            raise ValueError(f"{key}: no qualified Scientific installation for {robot}")
        raise ValueError(f"{robot} does not support the proposed arm count")
    return record
