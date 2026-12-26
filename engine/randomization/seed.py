"""Stable stream IDs. New channels must not renumber existing experiments."""
from numbers import Integral
from secrets import randbits

import numpy as np

STREAMS = {"layout": 1, "lighting": 2, "background": 3, "materials": 4, "distractors": 5}


def check_seed(value):
    if isinstance(value, bool) or not isinstance(value, Integral) or not 0 <= value < 2**32:
        raise ValueError("seed must be a uint32")
    return int(value)


def resolve(root, channels):
    root = randbits(32) if root is None else check_seed(root)
    seeds = {}
    for key, stream in STREAMS.items():
        explicit = channels.get(key, {}).get("seed")
        # Preserve the native sampler's seed convention for recorded tasks.
        if explicit is not None:
            seeds[key] = check_seed(explicit)
        elif key == "layout":
            seeds[key] = root
        else:
            seeds[key] = int(np.random.SeedSequence([root, stream]).generate_state(1)[0])
    return root, seeds


def generator(seed, attempt=0):
    return np.random.default_rng([seed, attempt])
