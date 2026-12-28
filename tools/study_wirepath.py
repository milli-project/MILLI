"""AC-One B03 routing with a matched K3 challenge and per-tick physical witnesses.

Run with bash milli python -m tools.study_wirepath OUT. No rendering. This
uses the engineering reference, not the public observation-only policy track.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np

import milli_sim


def prepare(seed, precision, variant):
    from wirepath.station import Rig, design, Monitor

    rig = Rig(design(seed, "jitter", precision, variant))
    meter = Monitor(rig)
    return rig, meter


def simulate(out, seed, precision, variant, control_from=None):
    from wirepath.station import tape, reference, stop, save_observer

    x, meter = prepare(seed, precision, variant)
    if control_from is None:
        u, _, phases = tape(x, reference(seed))
    else:
        original = json.loads((control_from/"result.json").read_text())
        if (original["seed"], original["precision"], original["variant"]) != (seed, precision, "nominal"):
            raise ValueError("Expected matched nominal commands")
        if sha256((control_from/"commands.npz").read_bytes()).hexdigest() != original["commands_sha256"]:
            raise ValueError("Changed nominal command archive")
        with np.load(control_from/"commands.npz") as src:
            u, phases = src["controls"], src["phases"]
        if sha256(u.data).hexdigest() != original["control_sha256"]:
            raise ValueError("Control mismatch")
    low, high = x.m.actuator_ctrlrange.T
    if (not np.all((u >= low) & (u <= high)) or not np.array_equal(u[:, [6, 14]], u[:, [7, 15]])
            or u.shape != (len(phases), 16)):
        raise ValueError("Invalid AC-One input")
    dwell = round(.001 / x.c.dt)
    witness = np.empty((len(u)*dwell, meter.width))
    np.savez_compressed(out/"commands.npz", controls=u, phases=phases)
    start = time.monotonic()
    for i, cmd in enumerate(u):
        chunk = witness[i*dwell:(i+1)*dwell]
        x.d.ctrl[:] = cmd
        meter.advance(x.d, chunk)
        fault = stop(chunk)
        if i+1 == len(u) or phases[i+1] != phases[i] or fault:
            print(variant, i+1, phases[i], fault, round(time.monotonic()-start, 1), flush=True)
        if fault:
            break
    witness = witness[:(i+1)*dwell]
    if x.d.qfrc_applied.any() or x.d.xfrc_applied.any() or x.d.warning.number.any():
        raise ArithmeticError("Residual applied forces or simulation warning")
    rate = meter.summary()
    save_observer(out/"witness.npz", witness)
    result = dict(seed=seed, precision=precision, variant=variant, version=mj.__version__,
                  model_sha256=sha256(x.xml.encode()).hexdigest(),
                  control_sha256=sha256(u.data).hexdigest(), witness_sha256=sha256(witness.data).hexdigest(),
                  commands_sha256=sha256((out/"commands.npz").read_bytes()).hexdigest(),
                  ticks=len(witness), planned_ticks=len(u)*dwell, fault=fault, rate=rate,
                  analysis=analyze(x, witness, phases, rate))
    with (out/"result.json").open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
    print(result["analysis"]["grade"]["failed"], flush=True)


def analyze(x, r, phases, rate):
    from wirepath.grade import judge

    c = x.c
    grade = judge(x, r, rate, "proof")
    times = np.arange(len(r)) // round(.001/c.dt)
    masks = phases[times]
    observed = {}
    for phase in ("seat3", "hold3", "release3", "unload", "draw", "tension", "replace", "free"):
        indices = np.flatnonzero(masks == phase)
        if not indices.size:
            continue
        t = r[indices]
        observed[phase] = dict(ticks=len(t), min_radius_mm=1000./max(t[:, 3].max(), 1.e-9),
                               peak_overlap_um=t[:, 104].max()*1e6,
                               mean_k3_down_N=-t[:, 70].mean(), peak_k3_down_N=-t[:, 70].min(),
                               mean_left_up_N=t[:, 115].mean(),
                               mean_lift_mm=t[:, 9].mean()*1000-c.origin[2],
                               max_k3_z_mm=t[:, 62].max()*1000,
                               max_k3_angle_deg=float(np.degrees(t[:, 28:30].max())))
    return dict(grade=grade, phases=observed, step_us=c.step, wire_mm=c.diameter,
                segment_mm=c.h, clip_shift_mm=list(c.shift), clip_throat_mm=c.throat)


def pull_events(x, r, phases):
    """Report early K3 engagement separately from the final-attempt verdict."""
    from wirepath.grade import passage

    c = x.c
    dwell = round(.001/c.dt)
    draw = np.flatnonzero(phases == "draw")
    if not len(draw) or draw[0]*dwell >= len(r):
        return None
    boundary = int(draw[0]*dwell)
    _, _, caught, gap, _, _, _, crossed, locked = passage(x.m, c, r[:boundary], 2)
    _, _, after, _, _, *_ = passage(x.m, c, r[boundary:], 2)
    losses = np.flatnonzero(~after)
    lost = boundary+int(losses[0]) if caught[-1] and len(losses) else None
    start = np.flatnonzero(phases == "replace")
    limit = min(len(r), int(start[0])*dwell) if len(start) else len(r)
    peak = boundary+int(np.argmin(r[boundary:limit, 70]))
    return dict(crossed_s=None if crossed is None else crossed*c.dt,
                locked_s=None if locked is None else locked*c.dt,
                pre_pull_gap_mm=gap[-1], pre_pull_caught=bool(caught[-1]),
                first_loss_s=None if lost is None else lost*c.dt,
                lift_at_loss_mm=None if lost is None else r[lost, 9]*1000-c.origin[2],
                peak_s=peak*c.dt, peak_retention_N=-r[peak, 70])


def verify(out, control_from=None):
    from wirepath.meter import read_observer, stop

    result = json.loads((out/"result.json").read_text())
    x, _ = prepare(result["seed"], result["precision"], result["variant"])
    if mj.__version__ != result["version"] or sha256(x.xml.encode()).hexdigest() != result["model_sha256"]:
        raise ValueError("Model mismatch")
    path = out/"commands.npz"
    if sha256(path.read_bytes()).hexdigest() != result["commands_sha256"]:
        raise ValueError("Changed command archive")
    with np.load(path) as src:
        u, phases = src["controls"], src["phases"]
    low, high = x.m.actuator_ctrlrange.T
    if (u.shape != (len(phases), 16) or not np.all((u >= low) & (u <= high))
            or not np.array_equal(u[:, [6, 14]], u[:, [7, 15]])):
        raise ValueError("Invalid recorded commands")
    if control_from is not None:
        base = json.loads((control_from/"result.json").read_text())
        if base["variant"] != "nominal" or any(base[k] != result[k] for k in
                ("seed", "precision", "version", "control_sha256", "planned_ticks")):
            raise ValueError("Expected a matched nominal reference")
        with np.load(control_from/"commands.npz") as source:
            np.testing.assert_array_equal(source["controls"], u)
            np.testing.assert_array_equal(source["phases"], phases)
    r = read_observer(out/"witness.npz")
    dwell = round(.001/x.c.dt)
    if (sha256(r.data).hexdigest() != result["witness_sha256"] or len(r) != result["ticks"]
            or sha256(u.data).hexdigest() != result["control_sha256"] or len(r) % dwell
            or len(u)*dwell != result["planned_ticks"] or len(u) != len(phases)
            or len(r) > len(u)*dwell or (not result["fault"] and len(r) != len(u)*dwell)
            or stop(r[-dwell:]) != result["fault"] or (len(r) > dwell and stop(r[:-dwell]))):
        raise ValueError("Invalid integration history")
    recomputed = analyze(x, r, phases, result["rate"])
    if json.loads(json.dumps(recomputed, allow_nan=False)) != result["analysis"]:
        raise ValueError("Changed grade or phase metrics")
    print(out.name, len(r), result["fault"], recomputed["grade"]["failed"])
    print(json.dumps(pull_events(x, r, phases), allow_nan=False))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seed", type=int, default=11047)
    p.add_argument("--precision", choices=["full", "fine", "screen"], default="full")
    p.add_argument("--variant", choices=["nominal", "broken3", "weak", "firm", "jam3", "loose"], default="nominal")
    p.add_argument("--control-from", type=Path)
    p.add_argument("--verify", action="store_true")
    args = p.parse_args()
    out = args.out.resolve()
    src = args.control_from.resolve() if args.control_from else None
    with milli_sim.session():
        if args.verify:
            return verify(out, src)
        out.mkdir(parents=True, exist_ok=False)
        simulate(out, args.seed, args.precision, args.variant, src)


if __name__ == "__main__":
    main()
