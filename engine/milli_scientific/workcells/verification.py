"""Independent controls replay, cross-checks and fault injection on recorded evidence.

Faults are applied to private copies of measurements only. They exercise the grader,
never the integrator, the saved episode, or its classification.
"""

from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace
import json
import argparse
import numpy as np

from engine.milli_scientific.evidence import Trace
from engine.milli_living.mesh_audit import _closed, audit_meshes
from .benchtest import dump, run, setup
from .grading import load
from .recording import check_manifest, verify_record
from .skin import reopen, skin

TASKS = json.loads(Path(__file__).with_name("suite.json").read_text())


def ensure(ok, message):
    if not ok:
        raise ValueError(message)


def digest(a):
    return sha256(np.ascontiguousarray(a).tobytes()).hexdigest()


def check_evaluation(ep, current):
    """Require today's verdict, allowing only S15's legacy duration encoding."""
    stored = ep["evaluation"]
    if ep["key"] == "S15" and "timing_revision" not in stored:
        from .expanded.height import TIMING_REVISION

        # Project the new result onto the old wire format. Never restore a
        # reset count, reference, failure list or pass flag from the archive.
        projected = current.copy()
        ensure(projected.pop("timing_revision", None) == TIMING_REVISION, "S15 timing revision")
        if projected.pop("last_seat_at_guard"):
            durations = projected["seated_ms"].copy()
            durations[-1] += 0.5
            projected["seated_ms"] = durations
        ensure(projected == stored, f"stored score differs under {TIMING_REVISION}")
    else:
        ensure(current == stored, "stored score differs")


def trials(root, names):
    for spec in TASKS:
        if names and spec["key"] not in names:
            continue
        yield spec, root / spec["key"]


def verify_pack(path, strict=True):
    """Check the correspondence between integrated steps, commands, feedback and task grading."""
    ep = json.loads((path / "episode.json").read_text())
    check_manifest(path, ep)
    key = ep["key"]
    unit = ep["identity"]
    n = round(ep["physics_s"] * 50)
    ensure(unit["hz"] == 50 and unit["dt_ns"] == 500000 and ep["full"], "clocks")
    ensure(ep["geometry"]["steps"] == 40 * n, "contact count")
    with np.load(path / "episode.npz") as a:
        ensure(a["states"].shape[0] == n + 1 and a["actions"].shape[0] == n, "poses")
        ensure(a["instrument"].shape == (n, 2 if key == "S05" else int(key in {"S03","S17","S19","S22"})), "aux stream")
        ensure(
            a["feedback"].shape[0] == n + 1 and a["ctrls"].shape[0] == n + 1, "observation history"
        )
        ensure(all(np.isfinite(a[k]).all() for k in a.files), "invalid packet")
        ensure(ep["action_hash"] == digest(a["actions"]), "joint command digest")
        ensure(ep["state_hash"] == digest(a["states"]), "pose digest")
        ensure(unit["initial_sha256"] == digest(a["initial"]), "reset digest")
        with np.load(path / "dense.npz") as q:
            ensure(
                len(q["q"]) == 40 * n + 1 and np.array_equal(q["q"][::40], a["states"]),
                "dense stream",
            )
    t = load(path / "measure.npz")
    ensure(
        len(t.samples) == 40 * n and t.endpoint is not None and np.all(t.dt_ns == 500000),
        "trace stream",
    )
    ensure(ep.get("mesh", {}).get("frames") == n + 1, "missing or incomplete boundary mesh check")
    for c in ep["captures"]:
        ensure(0 <= c["tick"] <= n and (path / c["file"]).is_file(), "camera record")
    if strict:
        from milli_eval.protocol_v2 import _everyday_motion_ok

        ensure(ep["geometry"]["valid"] and ep["mesh"]["valid"], "physical or visual gate failed")
        # Keep the wire format stable. The common motion gate expects the
        # independently generated mesh result nested under the contact report.
        shared = dict(geometry=dict(ep["geometry"], mesh=ep["mesh"]), ticks=40 * n, fault="")
        ensure(_everyday_motion_ok(shared) is True, "common motion gate incomplete or failed")
        surf = json.loads((path / "surfaces-50-0.1.json").read_text())
        ensure(
            surf["state_hash"] == ep["state_hash"] and surf["physics"] == unit["compiled"],
            "different trial",
        )
        ensure(
            surf["visible"]["valid"] and surf["visible"]["frames"] == n + 1, "visual check failed"
        )
    return ep


def exact_replay(path, out, *, return_trial=False):
    """Only feed joint commands and, where applicable, separate sampling-card inputs."""
    orig = verify_pack(path)
    b, ep = run(
        orig["key"],
        out,
        seed=orig["seed"],
        variant=orig["variant"],
        setup_options=orig.get("setup_options"),
        debug=False,
        full=True,
        mesh=50,
        play=path / "episode.npz",
    )
    ep = json.loads((out / "episode.json").read_text())
    ensure(ep["identity"] == orig["identity"], "identity differs")
    ensure(ep.get("setup_options") == orig.get("setup_options"), "setup differs")
    checks = {}
    for fn in ("episode.npz", "measure.npz", "dense.npz"):
        with np.load(path / fn) as a, np.load(out / fn) as r:
            ensure(a.files == r.files, fn + " field names differ")
            for k in a.files:
                x, y = a[k], r[k]
                same = x.shape == y.shape and x.dtype == y.dtype and digest(x) == digest(y)
                checks[fn + "/" + k] = same
                ensure(same, fn + " / " + k + " mismatch")
    check_evaluation(orig, ep["evaluation"])
    for k in ("geometry", "mesh"):
        from engine.milli_robots.signals import plain

        ensure(plain(ep[k]) == orig[k], k + " replay verdict differs")
    result = dict(
        key=orig["key"],
        run=path.name,
        identity=orig["identity"]["compiled"],
        state=ep["state_hash"],
        action=ep["action_hash"],
        recording=verify_record(path, b, render=True),
        passed=all(checks.values()),
        checks=checks,
        steps=ep["geometry"]["steps"],
    )
    dump(out / "exact.json", result)
    print(path.name, "exact", len(checks), result["steps"], flush=True)
    return (result, b) if return_trial else result


class Mutations:
    def __init__(self, t, scene, module):
        self.trace = t
        self.scene = scene
        self.module = module
        self.fields = t.index
        self.items = []
        self.baseline = self.module.score(t, scene)
        ensure(self.baseline["pass_task"], "invalid baseline")

    def test(self, name, expected, changes, reason=None):
        """changes contains (field, time slice including the guard, synthetic replacement)."""
        original = self.trace
        v = np.vstack((original.samples, original.endpoint))
        for field, span, value in changes:
            v[span, self.fields[field]] = value
        trace = Trace(original.units, original.dt_ns, v[:-1], endpoint=v[-1])
        result = self.module.score(trace, self.scene)
        actual = result["pass_task"]
        self.items.append(
            dict(test=name, expected=expected, observed=actual, failures=result["failures"])
        )
        ensure(
            actual == expected, f"{name} expected {expected}, got {actual}, {result['failures']}"
        )
        if reason:
            ensure(reason in result["failures"], name + " missing rejection reason " + reason)

    def boundary(self, field, name, values, limit, span=slice(-201, None), reason=None):
        for x in values:
            self.test(
                name + f" {x:g}", x <= limit, [(field, span, x)], reason if x > limit else None
            )


def faults(path, report):
    ep = verify_pack(path)
    module, scene = setup(ep["key"], ep["seed"], ep["variant"])
    b, record = reopen(path)
    scene = b.scene
    t = load(path / "measure.npz")
    tests = Mutations(t, scene, module)
    check = tests.test
    key = ep["key"]
    end = slice(-301, None)
    if key == "S01":
        # Circular chord at a perfectly registered 50.8 mm station, then independent gates.
        for ang in (0.33, 0.34, 0.51):
            d = 2 * 50.8 * np.sin(np.radians(ang / 2))
            check(
                f"phase {ang:g} deg / {d:.5f} mm",
                ang < 0.34,
                [("angle", end, 60.0 + ang), ("err", end, d)],
            )
        tests.boundary("err", "centre mm", [0.29, 0.30, 0.31], 0.3)
        tests.boundary("stroke", "detent remaining mm", [0.113, 0.114, 0.115], 0.114)
        check("preload lost at the end", False, [("ball_N", -1, 0.0)], "phase_light_or_latch")
        check("touch glass for one step", False, [("glass", 30000, 1)], "touched_filter")
        check("stop against a finger", False, [("hand", end, 1)], "phase_light_or_latch")
        check("rebound at final pose", False, [("angle", -1, 59.3)], "phase_light_or_latch")
        check("offload half index", False, [("held", slice(None), 0)], "unilateral_shoulder")
        hold = ("hand", 1.0, 600)
    elif key == "S05":
        for port in ("near", "far"):
            for val in (0.29, 0.3, 0.31):
                check(
                    f"{port} mm {val:g}",
                    val <= 0.3,
                    [(port + "_y", end, val), (port + "_z", end, 0.0)],
                )
        for field, val, reason in (
            ("A/yaw_support", 0.0, "magnetic_lift"),
            ("B/pitch_gap", 10.1, "magnetic_lift"),
            ("edge", -0.001, "lost_reflection"),
            ("order", 1, "lost_reflection"),
            ("A/datum_angle", 0.25, "datum_moved"),
            ("B/yaw_travel", 0.09, "lead_error"),
        ):
            check(f"single step {field}", False, [(field, 1024, val)], reason)
        check("card remains deployed", False, [("far_card", end, -89.6)], "exit_or_alignment")
        check("no final strike", False, [("end", -1, 0)], "exit_or_alignment")
        check("support gap at limit", True, [("A/yaw_gap", 1024, 10.0)])
        check(
            "second reflection misses aperture", False, [("far_z", end, 1.03)], "exit_or_alignment"
        )
        hold = ("end", 0.0, 1000)
    elif key == "S11":
        tests.boundary("error", "bezel deg", [1.7, 1.8, 1.9], 1.8, reason="repeat_or_zero")
        tests.boundary(
            "depth", "contact depth mm", [0.009, 0.01, 0.011], 0.01, reason="probe_overload"
        )
        tests.boundary(
            "ball_N", "contact force N", [1.39, 1.40, 1.41], 1.4, reason="probe_overload"
        )
        p = tests.baseline
        for dx in (0.009, 0.010, 0.011):
            stroke = p["first_mm"] + dx
            at = slice(-601, None)
            check(
                f"retest difference mm {dx:g}",
                dx <= 0.01,
                [("stroke", at, stroke), ("turns", at, -36.0 * stroke), ("top", at, stroke + 9.15)],
                "repeatability" if dx > 0.01 else None,
            )
        check("single step on bevel", False, [("face", -30, 0)], "bevel_contact")
        check("adjustment after retest", False, [("adjust", -1, 12)], "retouched_bezel")
        check(
            "missing lift support",
            False,
            [("lift", slice(0, p["first_contact"]), 0)],
            "unsupported_feed",
        )
        check("loading nose stays on sample", False, [("end_N", -1, 0.05)], "pusher_not_withdrawn")
        check("wrong small hand", False, [("turns", -1, -66.6)], "repeat_or_zero")
        hold = ("hands", 1.0, 600)
    else:
        p = tests.baseline["points"][-1]
        x, y = p["target_mm"]
        last = slice(p["release"], None)
        for field, center in (("x", x), ("y", y)):
            for d in (0.74, 0.75, 0.76):
                changes = [("x", last, x), ("y", last, y), (field, last, center + d)]
                check(
                    f"{field} offset mm {d:g}",
                    d <= 0.75,
                    changes,
                    "point_4_not_stable" if d > 0.75 else None,
                )
        tests.boundary("speed", "release speed mm/s", [0.19, 0.20, 0.21], 0.20)
        tests.boundary("tilt", "tilt deg", [0.99, 1.0, 1.01], 1.0)
        for slip in (0.09, 0.1, 0.11):
            check(
                f"release slip mm {slip:g}",
                slip <= 0.1,
                [("x", last, x), ("y", last, y), ("x", -1, x + slip)],
                "slid" if slip > 0.1 else None,
            )
        check("support disappears", False, [("sole_N", -1, 0)], "point_4_not_stable")
        check("edge drag", False, [("bottom", slice(None), 1.0)], "dragged_between_positions")
        check("contact reappears", False, [("fingers", -1, 1)], "contact_after_last_release")
        check("nonsole touch", False, [("bad", 1, 1)], "nonsole_contact")
        hold = ("speed", 1.0, 800)
    field, bad, samples = hold
    for frames in (samples - 1, samples, samples + 1):
        check(
            f"uninterrupted tail ms {frames * 0.5:g}",
            frames >= samples,
            [(field, -frames - 2, bad)],
        )
    # Trace format is fail-closed, even for a correct terminal pose.
    for name, new in (
        ("missing endpoint", Trace(t.units, t.dt_ns, t.samples)),
        ("wrong time base", Trace(t.units, 2 * t.dt_ns, t.samples, endpoint=t.endpoint)),
        (
            "wrong unit",
            Trace(
                {**t.units, next(iter(t.units)): "corrupt"}, t.dt_ns, t.samples, endpoint=t.endpoint
            ),
        ),
    ):
        try:
            module.score(new, scene)
        except ValueError:
            tests.items.append(
                dict(test=name, expected=False, observed=False, failures=["invalid_trace"])
            )
        else:
            raise ValueError(name)
    ensure(module.score(load(path / "measure.npz"), scene)["pass_task"], "baseline changed")
    report.mkdir(parents=True, exist_ok=True)
    dump(report / (key + "-faults.json"), dict(source=ep["state_hash"], cases=tests.items))
    print(key, "faults", len(tests.items), flush=True)
    return tests.items


def injected_obstacle(b, states, evt):
    """Positive control for the native mesh audit: the test cube is only in a copy of
    the audit inventory. It has no MuJoCo contact bit and cannot affect the robot."""
    import trimesh
    import mujoco as mj
    from .skin import triangle_soup

    m, d = b.m, b.d
    ref = next(e["tick"] for e in evt if e["event"] == "grasp-confirmed")
    row = states[ref : ref + 1]
    d.qpos[:] = row[0]
    mj.mj_forward(m, d)
    ids = np.flatnonzero((b.scene.pads != 0) & (m.geom_group == 2))
    pad = int(ids[-1])
    p, _ = triangle_soup(m, pad)
    anchor = d.geom_xpos[pad] * 1000 + p[0] @ d.geom_xmat[pad].reshape(3, 3).T
    obj = trimesh.creation.box(extents=[4.0, 4.0, 4.0])

    def checker(offset):
        item = SimpleNamespace(
            label="QA_block",
            body=m.body(0).name,
            vertices=obj.vertices + anchor + offset,
            faces=obj.faces,
        )
        return audit_meshes(
            m, SimpleNamespace(kit=SimpleNamespace(surfaces=[item])), b.arms, row, 50, 0.10
        )

    ok = checker(np.array([0.0, 0.0, 1500.0]))
    hit = checker(0.0)
    ensure(ok["valid"], "false alarm on remote obstruction")
    ensure(
        not hit["valid"] and any("QA_block" in h["pair"][1] for h in hit["hits"]),
        "missed invisible block",
    )
    return dict(
        command=ref,
        vertex=anchor,
        clear=ok["valid"],
        detected=not hit["valid"],
        collision=next(h for h in hit["hits"] if "QA_block" in h["pair"][1]),
    )


def geometry_control(path, report):
    b, ep = reopen(path)
    shapes = skin(b.m, b.scene).kit.surfaces
    open_shapes = [(v.body, v.label) for v in shapes if not _closed(v.faces, len(v.vertices))]
    with np.load(path / "episode.npz") as data:
        probe = injected_obstacle(b, data["states"], ep["events"])
    report.mkdir(parents=True, exist_ok=True)
    dump(
        report / (ep["key"] + "-geometry.json"),
        dict(
            state=ep["state_hash"],
            parts=len(shapes),
            open_shapes=open_shapes,
            negative_control=probe,
        ),
    )
    print(
        ep["key"],
        "obstruction control",
        probe["collision"]["depth_mm"],
        "open",
        open_shapes,
        flush=True,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["run", "validate", "replay", "faults", "geometry"])
    parser.add_argument("root", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("ids", nargs="*")
    args = parser.parse_args()
    ensure(not set(args.ids) - {r["key"] for r in TASKS}, "unknown case")
    for spec, path in trials(args.root, args.ids):
        key = spec["key"]
        if args.mode == "run":
            from .skin import verify

            run(
                spec["station"],
                path,
                seed=spec["seed"],
                variant=spec["variant"],
                params=spec["params"],
                debug=False,
            )
            verify(path, 50, True, 0.1)
        ep = verify_pack(path)
        ensure(
            [ep["key"], ep["seed"], ep["variant"], ep["params"]]
            == [spec["station"], spec["seed"], spec["variant"], spec["params"]],
            key + " identity",
        )
        ensure(ep["evaluation"]["pass_task"] == spec["pass"], key + " verdict")
        if args.mode == "replay":
            exact_replay(path, args.destination / key)
        if args.mode == "faults":
            faults(path, args.destination)
        if args.mode == "geometry":
            geometry_control(path, args.destination)
        if args.mode == "validate":
            print(key, "ok", flush=True)


if __name__ == "__main__":
    main()
