"""Visual surface variation independent of collision and friction parameters."""
from copy import deepcopy

from .background import IMAGES
from .config import ROOT, choices, interval, keys, load, resource, vector

TABLE = load(ROOT / "assets/materials/table.json")
TEXTURES = load(ROOT / "assets/textures/catalog.json")
PRESETS = load(ROOT / "assets/materials/presets.json")
MAPS = load(ROOT / "assets/textures/pbr.json")


def _preset(item, names, config, rng):
    key = names[int(rng.integers(len(names)))]
    style = PRESETS[key]
    item.update(preset=key, tile_size=style["tile_size"])
    if "colors" not in config:
        item["color"] = vector(style["color"], 0, 1)
    for prop in ("roughness", "metallic"):
        if prop not in config:
            item[prop] = rng.uniform(*interval(style[prop], 0, 1))
    if "maps" in style:
        maps = MAPS[style["maps"]]
        for prop in ("texture", "normal_map", "roughness_map"):
            item[prop] = resource(maps[prop], IMAGES)
        item["texture_mean"] = vector(maps["texture_mean"], 0, 1)
        item["roughness_mean"] = maps["roughness_mean"]


def sample(config, rng):
    keys(config, {*TABLE, "textures", "presets", "seed", "enabled"}, "materials")
    cfg = {**TABLE, **config}
    names = choices(cfg["targets"])
    colors = [vector(c, 0, 1) for c in cfg["colors"]]
    if not colors or len(set(names)) != len(names):
        raise ValueError("Expected a non-empty palette and unique material targets")
    roughness = interval(cfg["roughness"], 0, 1)
    metallic = interval(cfg["metallic"], 0, 1)
    textures = cfg.get("textures", False)
    if textures is True:
        textures = TEXTURES
    if textures is not False:
        textures = [resource(t, IMAGES) for t in choices(textures)]
    presets = config.get("presets", False)
    if presets is True:
        presets = list(PRESETS)
    if presets is not False:
        if not set(choices(presets)) <= PRESETS.keys():
            raise ValueError("Unknown table material preset")
        # Preserve the original draw sequence for every non-table target.
        preset_rng = deepcopy(rng)
    results = []
    for name in names:
        item = dict(target=name, color=colors[int(rng.integers(len(colors)))],
                    roughness=rng.uniform(*roughness), metallic=rng.uniform(*metallic))
        if textures:
            item["texture"] = str(rng.choice(textures))
        if name == "table" and presets and "textures" not in config:
            _preset(item, presets, config, preset_rng)
        results.append(item)
    return results
