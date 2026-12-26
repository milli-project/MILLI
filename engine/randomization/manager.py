"""One deterministic plan per reset. Rendering never consumes the simulation RNG."""
from copy import deepcopy
import json
from os import PathLike
from pathlib import Path

from . import background, lighting, materials, seed as streams
from .config import load, normalize, resource

_VISUAL = {"lighting": lighting, "background": background, "materials": materials}


class RandomizationManager:
    """Reusable configuration, with independent uint32 seeds for each channel."""

    def __init__(self, config=None, **overrides):
        if isinstance(config, (str, PathLike)):
            config = load(config)
        if isinstance(config, bool):
            config = dict(layout=True, lighting=True, background=True) if config else {"enabled": False}
        data = normalize({} if config is None else config)
        for name in streams.STREAMS:
            key = name + "_seed"
            if key in overrides:
                section = overrides.get(name, data.get(name, True))
                if section is False or (isinstance(section, dict) and not section.get("enabled", True)):
                    raise ValueError(f"{key} requires {name}")
                if section is not True and not isinstance(section, dict):
                    raise ValueError(f"Expected boolean or mapping for {name}")
                overrides[name] = {**({} if section is True else section), "seed": overrides.pop(key)}
        self._config = normalize({**data, **overrides})
        if self.enabled and ("layout" in self._config or "distractors" in self._config):
            from .layout import validate_config
            validate_config(self._config.get("layout", {}), self._config.get("distractors", {}))

    @classmethod
    def load(cls, source):
        return source if isinstance(source, cls) else cls(source)

    @property
    def config(self):
        return deepcopy(self._config)

    @property
    def enabled(self):
        return self._config.get("enabled", True) and any(k in self._config for k in streams.STREAMS)

    @property
    def has_visual(self):
        return self.enabled and any(k in self._config for k in _VISUAL)

    def sample(self, seed=None):
        """Resolve all visual parameters once. A reset seed overrides the root only."""
        if not self.enabled:
            return None
        cfg = self.config
        root, seeds = streams.resolve(cfg.get("seed") if seed is None else seed, cfg)
        visual = {key: module.sample(cfg[key], streams.generator(seeds[key]))
                  for key, module in _VISUAL.items() if key in cfg}
        if visual:
            visual["seeds"] = {key: seeds[key] for key in visual}
        return dict(version=1, seed=root, seeds=seeds, config=cfg, visual=visual)

    def apply(self, scene, *, seed=None, validator=None):
        """Start an editable episode atomically from its unperturbed instances."""
        record = self.sample(seed)
        if record is None:
            return None
        from . import layout, validation
        cfg, seeds = record["config"], record["seeds"]
        moves, extra = cfg.get("layout", {}), cfg.get("distractors", {})
        original = scene._baseline()
        if moves or extra:
            original.compile()
        attempts = cfg.get("max_attempts", 32) if moves or extra else 1
        for index in range(attempts):
            candidate = original._baseline()
            if moves or extra:
                candidate._items = layout.propose(
                    original, moves, extra, streams.generator(seeds["layout"], index),
                    streams.generator(seeds["distractors"], index))
            candidate._base_items = original._items.copy()
            record["attempt"] = index + 1
            candidate._randomization = record
            candidate.compile()
            try:
                if moves or extra:
                    validation.validate(original, candidate, moves, extra)
                if validator is not None and not validator(candidate):
                    raise ValueError("Layout rejected by custom validator")
            except ValueError as exc:
                if index + 1 == attempts:
                    raise ValueError(f"No valid layout in {attempts} attempt(s): {exc}") from exc
                continue
            scene.__dict__.update(candidate.__dict__)
            return scene.randomization


def save_record(path, record):
    """Write a JSON record without overwriting an existing experiment."""
    if record is None:
        raise ValueError("No randomization record available")
    text = json.dumps(record, indent=2, allow_nan=False) + "\n"
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        f.write(text)


def check_record(record):
    """Only accept a stored visual plan consistent with its declared resources."""
    if record.get("version") != 1:
        raise ValueError("Unsupported randomization version")
    visual = record["visual"]
    image = visual.get("background", {})
    if "file" in image:
        resource(image["file"], (*background.IMAGES, ".hdr", ".exr"))
    for material in visual.get("materials", []):
        for field in ("texture", "normal_map", "roughness_map"):
            if field in material:
                resource(material[field], background.IMAGES)
