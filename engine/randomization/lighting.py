"""Render-independent light parameters, in metres and linear RGB."""
import math
from .config import ROOT, choices, interval, keys, load, vector

STUDIO = load(ROOT / "assets/lights/studio.json")
TYPES = {"point", "sun", "spot", "area"}


def _tint(kelvin):
    # Approximate black-body RGB chromaticity. Preserve the requested Kelvin
    # value as well, so other renderers can apply their own spectral model.
    t = kelvin / 100
    if t <= 66:
        rgb = (255., 99.4708 * math.log(t) - 161.1196,
               0 if t <= 19 else 138.5177 * math.log(t - 10) - 305.0448)
    else:
        rgb = (329.6987 * (t - 60)**-.1332, 288.1222 * (t - 60)**-.0755, 255.)
    return [(min(255, max(0, x))/255)**2.2 for x in rgb]


def sample(config, rng):
    keys(config, {*STUDIO, "enabled", "seed", "color"}, "lighting")
    options = {**STUDIO, **config}
    types = choices(options["types"])
    if not set(types) <= TYPES:
        raise ValueError(f"Unknown light type in {types}")
    counts = interval(options["count"], 1, 8, integer=True)
    power = interval(options["intensity"], 0, 1000)
    size = interval(options["size"], .0001, 100)
    temperature = interval(options["temperature"], 1000, 40000)
    low, high = vector(options["position_min"]), vector(options["position_max"])
    if any(a > b for a, b in zip(low, high)):
        raise ValueError("Invalid light position range")
    target = vector(options["target"])
    tint = vector(options.get("color", [1, 1, 1]), 0, 1)
    lights = []
    for i in range(int(rng.integers(*counts, endpoint=True))):
        position = rng.uniform(low, high).tolist()
        if math.dist(position, target) < 1.e-6:
            raise ValueError("Light origin and target must differ")
        kelvin = round(rng.uniform(*temperature))
        lights.append(dict(name=f"random_light_{i}", type=str(rng.choice(types)),
                           position=position, target=target, temperature=kelvin,
                           color=[a*b for a, b in zip(_tint(kelvin), tint)],
                           size=rng.uniform(*size), intensity=rng.uniform(*power)))
    return dict(lights=lights,
                exposure=rng.uniform(*interval(options["exposure"], -10, 10)),
                ambient=rng.uniform(*interval(options["ambient"], 0, 1)))
