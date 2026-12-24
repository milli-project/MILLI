"""Paired counterfactual. Hold the instruction fixed, change the physical start only.

A recorded joint command sequence has no access to new information. Compare it with
the feedback policy's actual run on *the very same changed initial state*. Neither
relaxes the grader. These diagnostic rollouts are not counted in the scored trials.
"""

import numpy as np
from pathlib import Path
from .benchtest import run, dump
from .assurance import same
from .verification import verify_pack, ensure
from .session import PUBLIC
import argparse

PAIRS = {
    "S01": ("trials/S01_00", "coverage/S01_x33"),
    "S05": ("trials/S05_00", "coverage/S05_x05"),
    "S11": ("trials/S11_00", "coverage/S11_x06"),
    "S26": ("coverage/S26_x06", "pbr/S26_west"),
}


def compare(root, k, out):
    base, test = (root / pr for pr in PAIRS[k])
    fixed, changed = verify_pack(base), verify_pack(test)
    for ep in (fixed, changed):
        ensure(ep["key"] == k and ep["evaluation"]["pass_task"], "expected supported completion")
    old = fixed["identity"]["layout"]
    new = changed["identity"]["layout"]
    same({n: old[n] for n in PUBLIC[k]}, {n: new[n] for n in PUBLIC[k]}, "different instructions")
    if k == "S01":
        ensure(
            abs(old["start"] - old["target"]) == abs(new["start"] - new["target"]) == 1,
            "different distance",
        )
    if k == "S26":
        from .benchtest import setup

        same(
            setup(k, fixed["seed"], fixed["variant"])[1].nominal.tolist(),
            setup(k, changed["seed"], changed["variant"])[1].nominal.tolist(),
            "different prior",
        )
    out = out / k
    if not (out / "paired.json").exists():
        run(
            k,
            out,
            changed["seed"],
            changed["variant"],
            debug=False,
            full=True,
            mesh=50,
            play=base / "episode.npz",
        )
    stale = verify_pack(out, strict=False)
    same(stale["identity"], changed["identity"], "mismatched changed scene")
    same(stale["action_hash"], fixed["action_hash"], "mismatched command")
    with (
        np.load(out / "episode.npz") as a,
        np.load(base / "episode.npz") as b,
        np.load(test / "episode.npz") as d,
    ):
        for n in ("actions", "instrument"):
            ensure(np.array_equal(a[n], b[n]), n)
        ensure(np.array_equal(a["initial"], d["initial"]), "initial state")
        ensure(not np.array_equal(b["initial"], d["initial"]), "unchanged task")
        common = min(len(b["actions"]), len(d["actions"]))
        differences = np.flatnonzero(
            np.max(abs(b["actions"][:common] - d["actions"][:common]), axis=1) > 1.0e-7
        )
        ensure(len(differences) > 0, "same commands")
        first = int(differences[0])
    result = dict(
        key=k,
        source=base.name,
        changed=test.name,
        first_new_command=first,
        old_action=fixed["action_hash"],
        new_action=changed["action_hash"],
        initial_state=changed["identity"]["initial_sha256"],
        feedback=changed["evaluation"],
        open_loop=stale["evaluation"],
        checks=dict(on_contacts=stale["geometry"]["valid"], on_mesh=stale["mesh"]["valid"]),
    )
    dump(out / "paired.json", result)
    print(
        k,
        "command change",
        first,
        "open-loop",
        stale["evaluation"]["pass_task"],
        "feedback",
        changed["evaluation"]["pass_task"],
        flush=True,
    )
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("keys", nargs="*")
    args = p.parse_args()
    for k in args.keys or PAIRS:
        compare(args.root, k, args.out)
