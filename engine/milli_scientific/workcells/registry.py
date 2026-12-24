"""Engineering registrations only. Importable without MuJoCo or the rendering stack."""

from .expanded import hardware, registered

BASE_ROBOTS = {"S01": "panda", "S05": "panda", "S11": "dual_piper", "S26": "piper"}
ROBOTS = dict(sorted({**BASE_ROBOTS, **{k: hardware(k) for k in registered()}}.items()))
