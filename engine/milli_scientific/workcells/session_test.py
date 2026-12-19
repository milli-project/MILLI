"""One safe 20 ms command must produce a negative grade with complete evidence."""

from tempfile import TemporaryDirectory
from pathlib import Path
import numpy as np
from .session import Session, PUBLIC
from .verification import ensure, verify_pack


def hold(ob):
    targets = ob["target_gripper"]
    return np.column_stack((ob["target_q"].reshape(len(targets), -1), targets)).ravel()


def check(k, out):
    with Session(k, out) as s:
        obs = s.observe()
        try:
            s.finish()
        except ValueError:
            pass
        else:
            raise AssertionError("accepted zero ticks")
        try:
            s.image("missing")
        except ValueError:
            pass
        else:
            raise AssertionError("accepted unknown camera")
        a = hold(obs)
        ensure(s.space.contains(a), "initial pose")
        ensure(s.step(a)["tick"] == 1, "unexpected elapsed time")
        g = s.finish()
        ensure(not g["success"] and not g["score"]["pass_task"], "accepted idle control")
        try:
            s.step(a)
        except RuntimeError:
            pass
        else:
            raise AssertionError("post-terminal command")
    ep = verify_pack(out)
    ensure(ep["geometry"]["steps"] == 40 and ep["state_hash"] == g["state"], "telemetry")
    try:
        with Session(k, out):
            pass
    except FileExistsError:
        pass
    else:
        raise AssertionError("overwriting evidence")
    print(k, "idle correctly rejected", flush=True)


if __name__ == "__main__":
    fail = []
    with TemporaryDirectory() as d:
        for k in PUBLIC:
            try:
                check(k, Path(d) / k)
            except Exception:
                import traceback

                traceback.print_exc()
                fail.append(k)
    if fail:
        raise SystemExit("failed on " + str(fail))
