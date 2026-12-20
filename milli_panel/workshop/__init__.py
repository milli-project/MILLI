"""Opt-in extensions sharing the panel runner and PiPER protocol."""

TASKS = ("dial", "thread", "pull", "conveyor", "inspect", "recover")
VERSION = "workshop-1"
FAULTS = dict(dial="underturn", thread="stop_before_eye", pull="short_pull", conveyor="miss_pick",
              inspect="reject_good_part", recover="return_to_wrong_socket")


def station(name, level, seed):
    from .dial import Dial
    from .thread import Pull, Thread
    from .transfer import Conveyor, Inspect, Recover
    cls = dict(dial=Dial, thread=Thread, pull=Pull, conveyor=Conveyor, inspect=Inspect, recover=Recover)
    return cls[name](name, level, seed)
