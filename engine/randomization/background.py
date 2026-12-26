"""Sample visual-only scenery beyond the working surface."""
from .config import ROOT, choices, keys, load, resource, vector
from .rooms import assemble

CATALOG = load(ROOT / "assets/backgrounds/catalog.json")
HDRI = load(ROOT / "assets/hdri/catalog.json")
IMAGES = (".png", ".jpg", ".jpeg")


def sample(config, rng):
    keys(config, {"type", "categories", "files", "colors", "enabled", "seed"}, "background")
    kind = config.get("type", "room")
    if kind not in ("room", "color", "image", "hdri"):
        raise ValueError("background.type must be room, color, image or hdri")
    colors = [vector(c, 0, 1) for c in config.get("colors", [[.53, .64, .75], [.75, .7, .65]])]
    if not colors:
        raise ValueError("Expected at least one background color")
    result = dict(type=kind, category=kind, color=colors[int(rng.integers(len(colors)))], props=[])
    if kind == "room":
        rooms = CATALOG["rooms"]
        names = choices(config.get("categories", list(rooms)))
        if not set(names) <= rooms.keys():
            raise ValueError("Unknown background category")
        name = str(rng.choice(names))
        result.update(category=name, room_version=1, props=assemble(name, rooms[name], rng))
    elif kind in ("image", "hdri"):
        files = choices(config.get("files", HDRI if kind == "hdri" else CATALOG["image"]))
        suffixes = (".hdr", ".exr") if kind == "hdri" else IMAGES
        result["file"] = str(rng.choice([resource(path, suffixes) for path in files]))
    return result
