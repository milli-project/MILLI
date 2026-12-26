"""Sample additional parts from the existing asset catalog."""
import math


def add_distractors(items, assets, cfg, rng):
    """Append independent instances to an unpublished candidate layout."""
    from ..scene import Instance

    count = cfg.get("count", 1)
    if type(count) is not int:
        count = int(rng.integers(count[0], count[1], endpoint=True))
    if "categories" in cfg:
        categories = set(cfg["categories"])
        unknown = categories - {a.category for a in assets.values()}
        if unknown:
            raise ValueError(f"Unknown distractor categories: {sorted(unknown)}")
        pool = sorted(a.id for a in assets.values() if a.category in categories)
    else:
        pool = cfg.get("assets", ["bearing"])
    if not count and "assets" not in cfg and "categories" not in cfg:
        return
    unknown = set(pool) - assets.keys()
    if unknown:
        raise ValueError(f"Unknown distractor assets: {sorted(unknown)}")
    if any(assets[key].category in ("robots", "tooling") for key in pool):
        raise ValueError("Calibrated robots cannot be distractors")
    lo, hi = cfg.get("bounds", ((.28, -.2, .06), (.52, .2, .06)))
    angle = cfg.get("rotation_range", 180.)
    index = 0
    for _ in range(count):
        index += 1
        while f"distractor_{index}" in items:
            index += 1
        name = f"distractor_{index}"
        asset = pool[int(rng.integers(len(pool)))]
        xyz = tuple(rng.uniform(lo, hi).tolist())
        half = math.radians(rng.uniform(-angle, angle)) / 2
        quat = (math.cos(half), 0., 0., math.sin(half))
        items[name] = Instance(asset, name, xyz, quat, cfg.get("fixed", False))
