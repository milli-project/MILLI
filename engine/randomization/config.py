"""Configuration shared by the samplers. Dimensions are SI, angles are degrees."""
from copy import deepcopy
import json
import math
from pathlib import Path

from .seed import STREAMS, check_seed

ROOT = Path(__file__).resolve().parents[2]


def load(path):
    path = Path(path)
    if path.suffix.lower() in {".yaml", ".yml"}:
        import yaml
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    else:
        data = json.loads(path.read_bytes())
    return data


def keys(data, allowed, name):
    if not isinstance(data, dict):
        raise ValueError(f"{name} must be a mapping")
    unknown = set(data).difference(allowed)
    if unknown:
        raise ValueError(f"Unknown {name} settings: {', '.join(map(str, unknown))}")


def number(n, lo=-math.inf, hi=math.inf, *, integer=False):
    if (type(n) not in (float, int) or (integer and type(n) is not int)
            or not math.isfinite(n) or not lo <= n <= hi):
        raise ValueError(f"Invalid value {n!r}, expected {'integer' if integer else 'number'} in [{lo}, {hi}]")
    return n


def interval(value, *limits, **kw):
    if type(value) in (int, float):
        value = [value, value]
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError("Expected a value or an inclusive [min, max] range")
    a, b = [number(x, *limits, **kw) for x in value]
    if a > b:
        raise ValueError("Range minimum exceeds maximum")
    return a, b


def vector(value, *limits):
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError("Expected a three-component vector")
    return [number(x, *limits) for x in value]


def choices(values):
    if not isinstance(values, (list, tuple)) or not values or not all(
        isinstance(k, str) and k for k in values
    ):
        raise ValueError("Expected a non-empty list of names")
    return values


def resource(name, suffixes):
    if not isinstance(name, str) or Path(name).is_absolute():
        raise ValueError("Expected a repository-relative path")
    path = (ROOT / name).resolve()
    if not path.is_relative_to(ROOT) or path.suffix.lower() not in suffixes or not path.is_file():
        raise ValueError(f"Invalid or missing visual asset: {name!r}")
    return path.relative_to(ROOT).as_posix()


def normalize(config):
    data = deepcopy(config)
    if isinstance(data, dict) and "randomization" in data:
        keys(data, {"randomization"}, "document")
        data = data["randomization"]
    keys(data, {"enabled", "seed", "max_attempts", *STREAMS}, "randomization")
    if type(data.get("enabled", True)) is not bool:
        raise ValueError("enabled must be boolean")
    if "seed" in data:
        data["seed"] = check_seed(data["seed"])
    number(data.get("max_attempts", 32), 1, 256, integer=True)
    for name in STREAMS:
        if name not in data:
            continue
        section = data[name]
        if type(section) is bool:
            section = data[name] = {"enabled": section}
        if not isinstance(section, dict) or type(section.get("enabled", True)) is not bool:
            raise ValueError(f"Expected boolean or mapping for {name}")
        if not section.setdefault("enabled", True):
            del data[name]
        elif "seed" in section:
            section["seed"] = check_seed(section["seed"])
    return data
