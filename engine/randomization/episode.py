"""Native task adapter. Keep calibrated samplers, scoring and policy packets intact."""
from contextlib import ExitStack, contextmanager
from copy import deepcopy
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ..milli_robots.signals import plain
from .seed import check_seed

_PLAN = "MILLI_RANDOMIZATION_FILE"


@contextmanager
def _worker_plan(visual):
    # Like milli_sim.session's cwd, this belongs to a single process/session.
    # Lazy cameras may launch their first worker well after reset().
    previous = os.environ.get(_PLAN)
    with TemporaryDirectory(prefix="milli-visual-") as tmp:
        path = Path(tmp).resolve() / "visual.json"
        path.write_text(json.dumps(visual, allow_nan=False), encoding="utf-8")
        os.environ[_PLAN] = str(path)
        try:
            yield
        finally:
            if previous is None:
                os.environ.pop(_PLAN, None)
            else:
                os.environ[_PLAN] = previous


class RandomizedEpisode:
    def __init__(self, case, create, manager, settings):
        cfg = manager.config
        if "distractors" in cfg or set(cfg.get("layout", {})) - {"seed", "enabled"}:
            raise ValueError("Native tasks use calibrated layouts. Use Scene.randomize for "
                             "placement overrides and distractors.")
        self._case = case
        self._create = create
        self._manager = manager
        self._stack = ExitStack()
        self._env = None
        self._record = None
        self._pending = None
        self._closed = False
        self._rgb = settings.get("observation", "rgb_proprio").startswith("rgb")
        self._cycles = settings.get("cycles", 0)

    def __getattr__(self, name):
        if self._env is None:
            raise AttributeError(f"reset the task before accessing {name}")
        return getattr(self._env, name)

    @property
    def randomization(self):
        return deepcopy(self._record)

    def prepare(self, seed=None):
        """Bind a layout before constructing the policy, as in the collection API."""
        self._pending = self._start(seed)
        return self._record["seeds"]["layout"]

    def reset(self, *, seed=None, options=None):
        if options:
            raise ValueError("per-episode overrides disabled")
        if self._pending is not None and (seed is None or check_seed(seed) in
                                          (self._record["seed"], self._record["seeds"]["layout"])):
            first, self._pending = self._pending, None
            return first
        return self._start(seed)

    def _start(self, seed):
        if self._closed:
            raise RuntimeError("closed environment")
        fixed = getattr(self._case, "seed", None)
        record = self._manager.sample(seed)
        if fixed is not None:
            # The root still controls appearance. Never move a registered trial.
            requested = record["config"].get("layout", {}).get("seed", fixed)
            if fixed != requested:
                raise ValueError(f"Registered layout requires seed {fixed}")
            record["seeds"]["layout"] = fixed
        actual = record["seeds"]["layout"]
        record["native"] = dict(task=self._case.task, robot=self._case.arm, seed=actual,
                                fixed=fixed is not None)
        # A worker caches the scene and its lights. Do not reuse it across plans.
        self._release()
        with ExitStack() as stack:
            if record["visual"] and (self._rgb or self._cycles):
                stack.enter_context(_worker_plan(record["visual"]))
            env = self._create()
            stack.callback(env.close)
            first = env.reset(seed=actual)
            record["manifest"] = plain(getattr(env, "manifest", None))
            self._stack = stack.pop_all()
            self._env, self._record = env, record
            return first

    def step(self, action):
        if self._pending is not None or self._env is None:
            raise RuntimeError("reset before step")
        return self._env.step(action)

    def specification(self):
        return dict(self._env.specification(), randomization=self.randomization)

    def _release(self):
        self._env = self._record = self._pending = None
        self._stack.close()

    def close(self):
        self._closed = True
        self._release()
