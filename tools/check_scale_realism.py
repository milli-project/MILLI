"""Compare two S26 Cycles episodes and verify re-rendered candidate frames."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from PIL import Image

from engine.milli_scientific.workcells.assurance import capture_checks, read


def require(test, message):
    if not test:
        raise ValueError(message)


def episode(path, profile):
    ep = read(path / "episode.json")
    record = read(path / "engineering.json")
    report = record["report"]
    require(ep["key"] == "S26" and ep.get("visual_profile") == profile
            and ep["observation_backend"] == "cycles", f"Wrong S26 appearance at {path}")
    require(ep["state_hash"] == report["state"] and ep["action_hash"] == report["action_hash"]
            and ep["evaluation"] == report["score"]
            and ep["capture_receipts"] == record["capture_receipts"], f"Mixed records at {path}")
    audit = capture_checks(path, ep)
    errors = [p["error_mm"] for p in ep["evaluation"]["points"]]
    require(report["strict"] and len(errors) == 5 and max(errors) == report["measurement"]["value"]
            and report["measurement"]["within_bound"], f"Failed five-point test at {path}")
    for frame, receipt in zip(ep["captures"], ep["capture_receipts"], strict=True):
        with Image.open(path / frame["file"]) as im:
            require(sha256(im.convert("RGB").tobytes()).hexdigest() == receipt,
                    f"Stale RGB receipt at {path}")
    return ep, dict(errors_mm=errors, max_error_mm=max(errors), **audit)


def check(baseline, candidate, replay):
    before, a = episode(baseline, None)
    after, b = episode(candidate, "s26-print-v4")
    # Actions and trajectories may diverge in closed loop. Only the initial
    # conditions, camera observations schedule and budgets must be matched.
    for k in ("seed", "variant", "params", "identity", "setup_options", "samples", "captures"):
        require(before[k] == after[k], f"Unmatched {k}")
    require(before["capture_receipts"][0] != after["capture_receipts"][0], "No visible reset change")
    verified = []
    for frame in after["captures"]:
        path = replay / frame["file"]
        meta = read(path.with_suffix(".json"))
        require(meta["tick"] == frame["tick"] and meta["lens"] == frame["lens"]
                and meta["samples"] == after["samples"] and meta["max_projection_error_px"] < .002
                and meta["sha256"] == sha256(path.read_bytes()).hexdigest(), f"Replay mismatch at {path}")
        with Image.open(path) as rgb, Image.open(candidate / frame["file"]) as received:
            require(rgb.size == received.size
                    and rgb.convert("RGB").tobytes() == received.convert("RGB").tobytes(),
                    f"Different replay pixels at {path}")
        verified.append(frame["tick"])
    return dict(seed=after["seed"], samples=after["samples"], realistic=a, reference=b,
                exact_replay_control_steps=verified)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("baseline", "candidate", "replay"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    print(json.dumps(check(args.baseline, args.candidate, args.replay), indent=2))
