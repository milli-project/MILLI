"""Opt-in extensions sharing the panel runner and PiPER protocol."""

TASKS = ("dial", "thread", "pull", "conveyor", "inspect", "recover", "index", "sleeve")
VERSION = "workshop-4"
FAULTS = dict(dial="underturn", thread="stop_before_eye", pull="short_pull", conveyor="miss_pick",
              inspect="reject_good_part", recover="return_to_wrong_socket",
              index="adjacent_detent", sleeve="wrong_shaft")


def station(name, level, seed):
    if name == "index":
        from .indexing import Index
        return Index(name, level, seed)
    if name == "sleeve":
        from .sleeve import Sleeve
        return Sleeve(name, level, seed)
    from .dial import Dial
    from .thread import Pull, Thread
    from .conveyor import Conveyor
    from .inspection import Inspect
    from .recovery import Recover
    cls = dict(dial=Dial, thread=Thread, pull=Pull, conveyor=Conveyor, inspect=Inspect, recover=Recover)
    return cls[name](name, level, seed)
