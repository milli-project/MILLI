"""Experimental control panel tasks. Separate from the frozen MILLI catalog."""
from contextlib import contextmanager
from dataclasses import dataclass

from . import workshop
from .rules import LEVELS, TASKS

VERSION = "panel-1"
ALL_TASKS = TASKS + workshop.TASKS


@dataclass(frozen=True)
class Case:
    start = "feed"
    name: str
    difficulty: str

    @property
    def arm(self):
        return "dual_piper" if self.name == "interlock" else "piper"

    @property
    def task(self):
        return ("workshop/" if self.name in workshop.TASKS else "panel/")+self.name

    @property
    def version(self):
        return workshop.VERSION if self.name in workshop.TASKS else VERSION

    @property
    def cameras(self):
        from engine.milli_robots import resolve
        return resolve(self.arm).cameras

    def scene(self, seed):
        if self.name in workshop.TASKS:
            return workshop.station(self.name, self.difficulty, seed)
        from .scene import Panel
        return Panel(self.name, self.difficulty, seed)


@contextmanager
def environment(task, *, difficulty="nominal", observation="proprio", command="joint",
                hz=50, language="zh", horizon=None, width=320, stride=1,
                renderer="mujoco", samples=4, render_threads=1):
    """Open one native MuJoCo station. Resolve output paths before entering."""
    from milli_sim import session
    from engine.milli_robots.protocol import protocol
    if renderer not in ("mujoco", "cycles"):
        raise ValueError("renderer must be mujoco or cycles")
    if task not in ALL_TASKS or difficulty not in LEVELS:
        raise ValueError("unknown panel task or difficulty")
    case = Case(task, difficulty)
    with session():
        from .env import PanelEnv
        spec = protocol("feed", case.cameras, seconds=15, hz=hz, language=language,
                        observation=observation, command=command, horizon=horizon,
                        width=width, stride=stride, samples=samples, render_threads=render_threads)
        env = PanelEnv(case, spec)
        env.backend = renderer
        try:
            yield env
        finally:
            env.close()
