"""Axial pull on an initially seated 6004 race under a released DSH-20 ring.

Run from the project root with bash milli python -m tools.study_spindle DIR.
Standalone force bench. No robot, scoring, rendering or edits to station assets.
"""
import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from xml.etree import ElementTree

import mujoco as mj
import numpy as np

import milli_sim


COLUMNS = ("time_ms", "rise_mm", "ring_z_mm", "pull_N", "shoulder_z_N",
           "journal_z_N", "race_to_ring_z_N", "channel_normal_N",
           "channel_to_ring_z_N", "lip_to_ring_z_N", "penetration_um")
VARIANTS = ("nominal", "wide_channel", "shallow_channel", "lubricated", "dry",
            "narrow_strip", "thick_strip", "short_race")
PRECISION = ("full", "convergence", "fine")


def prepare(seed, precision, variant, lip):
    from spindlering.station import Workbench, design, expand

    c = replace(design(seed, "fixture", precision, variant), lips=lip)
    bench = Workbench(c)
    bench.station()
    bench.rounds()
    m = bench.model()
    d = mj.MjData(m)
    # Independent micrometre-scale centring errors. Same draw for both lip states.
    errors = np.random.default_rng(seed).uniform(-.005, .005, (2, 2))
    race = c.hub.copy()
    race[:2] += errors[0]
    race[2] += c.drop
    d.joint("outer_race").qpos[:3] = c.world(race) * .001
    opening = expand(c, c.groove + .030)
    ring = np.r_[errors[1] - [opening["dx"], 0.], 0.]
    d.joint("ring").qpos[:3] = c.world(ring) * .001
    for side in "pm":
        for i, angle in enumerate(opening["q"], 1):
            d.joint(f"arc{side}{i}").qpos[0] = angle
    mj.mj_forward(m, d)
    if d.ncon or m.neq:
        raise ValueError("Expected contact-free, unconstrained initial assembly")
    meta = dict(seed=seed, precision=precision, variant=variant, lip=lip,
                model_sha256=sha256(ElementTree.tostring(bench.root)).hexdigest(),
                step_us=c.step, errors_um=(errors * 1000).tolist(),
                eye_force_N=opening["F"], shaft_mm=2*c.shaft, groove_mm=2*c.groove,
                free_bore_mm=2*c.radius, hole_mm=2*c.bore, thickness_mm=c.t,
                width_mm=c.axial, race_width_mm=c.width_b,
                play_mm=c.axial-c.t, stop_mm=c.seat+12.-c.width_b+c.axial-c.t,
                race_g=m.body_subtreemass[m.body("bearing").id]*1000,
                ring_g=m.body_subtreemass[m.body("crown").id]*1000)
    return m, d, c, meta


def reactions(m, d, wrench):
    from spindlering.mechanism import BLOCK, GROOVE, LIP, RACE, SHAFT, SHOULDER

    support = journal = clip = channel = shear = lip = overlap = 0.
    for i, contact in enumerate(d.contact):
        a, b = m.geom_contype[contact.geom]
        mj.mj_contactForce(m, d, i, wrench)
        # Contact frame rows are world-space axes. Positive here acts on geom 2.
        fz = contact.frame[2::3] @ wrench[:3]
        overlap = max(overlap, -contact.dist*1e6)
        if a & BLOCK or b & BLOCK:
            other, vertical = (a, fz) if b & BLOCK else (b, -fz)
            if other == GROOVE:
                channel += wrench[0]
                shear += vertical
            elif other == LIP:
                lip += vertical
            elif other & RACE:
                clip += vertical
            else:
                raise ValueError(f"Unexpected ring contact {a}, {b}")
        else:
            other, vertical = (a, fz) if b & RACE else (b, -fz)
            if other == SHOULDER:
                support += vertical
            elif other == SHAFT:
                journal += vertical
            else:
                raise ValueError(f"Unexpected bearing contact {a}, {b}")
    return support, journal, clip, channel, shear, lip, overlap


def simulate(seed, precision, variant, lip, release_only=False):
    m, d, c, info = prepare(seed, precision, variant, lip)
    if release_only:
        info["release_only"] = True
    bearing = m.body("bearing").id
    crown = m.body("crown").id
    eyes = [(m.site("eye"+side).id, sign) for side, sign in (("p", 1), ("m", -1))]
    wrench = np.empty(6)
    speed = d.joint("outer_race").qvel
    dt_ms = c.step / 1000.
    rows = []
    for i in range(round((5. if release_only else 120.)/dt_ms)):
        ms = i*dt_ms
        # Remove equal/opposite spreading forces over 2 ms. After that the
        # ring moves only by gravity, elastic recovery and contact.
        d.qfrc_applied.fill(0.)
        if ms < 2.:
            mj.mj_fwdPosition(m, d)
            force = info["eye_force_N"] * (1.+np.cos(np.pi*ms/2.))*.5
            for site, sign in eyes:
                mj.mj_applyFT(m, d, sign*force*c.R[:, 1], np.zeros(3),
                              d.site_xpos[site], m.site_bodyid[site], d.qfrc_applied)
        # Constant pull followed by overload. Viscous fixture limits approach
        # speed only through applied force. No position or velocity clamping.
        demand = np.interp(ms, (5., 10., 80., 110.), (0., 2.3, 2.3, 24.))
        pull = demand - 120.*speed[2] if ms >= 5. else 0.
        d.xfrc_applied[bearing, 2] = pull
        mj.mj_step(m, d)
        # xpos and contact forces refer to the pre-integration state of mj_step.
        rise = d.xpos[bearing, 2]*1000.-c.Z-c.hub[2]
        z = d.xpos[crown, 2]*1000.-c.Z
        rows.append((ms, rise, z, pull, *reactions(m, d, wrench)))
        if rise > .5:
            break
    trace = np.asarray(rows)
    if d.warning.number.any() or not np.isfinite(trace).all() or not np.isfinite(d.qpos).all():
        raise ArithmeticError("Invalid dynamics")
    return info, trace


def summarize(meta, trace):
    t = dict(zip(COLUMNS, trace.T))
    ms = t["time_ms"]
    hold = (ms >= 30.) & (ms < 80.)
    end = ms >= 115.

    def mean(mask, duration):
        if mask.sum() != round(duration*1000/meta["step_us"]):
            return None
        return {k: float(v[mask].mean()) for k, v in t.items() if k != "time_ms"}

    exceed = np.flatnonzero(t["rise_mm"] > meta["stop_mm"]+.010)
    peak = np.argmax(t["penetration_um"])
    # Two necessary conditions taken from grade.judge. These are only a
    # numerical screen. There is no station success verdict on this bench.
    flags = []
    if t["channel_normal_N"].max() >= 365.:
        flags.append("ring_load")
    if t["penetration_um"].max() >= 33.:
        flags.append("overlap")
    return dict(**meta, screen_failures=flags, steps=len(ms), last_ms=ms[-1], hold=mean(hold, 50.), end=mean(end, 5.),
                peak_um=t["penetration_um"][peak], peak_ms=ms[peak],
                max_rise_mm=t["rise_mm"].max(), max_channel_N=t["channel_normal_N"].max(),
                first_overtravel_ms=ms[exceed[0]] if len(exceed) else None,
                first_overtravel_N=t["pull_N"][exceed[0]] if len(exceed) else None)


def verify(out):
    """Rebuild initial models and check paired traces without rerunning integration."""
    pairs = {}
    for line in (out/"results.jsonl").read_text().splitlines():
        record = json.loads(line)
        seed, variant, precision, lip = (record[k] for k in ("seed", "variant", "precision", "lip"))
        if variant not in VARIANTS or precision not in PRECISION or type(seed) is not int or type(lip) is not bool:
            raise ValueError("Invalid design")
        key = f"{variant}-{seed}-{precision}-{int(lip)}"
        pair = pairs.setdefault((seed, variant, precision, bool(record.get("release_only"))), {})
        if lip in pair:
            raise ValueError(f"Repeated run {key}")
        with np.load(out/f"{key}.npz") as data:
            trace = data["trace"]
            if tuple(data["columns"]) != COLUMNS or trace.shape != (record["steps"], len(COLUMNS)):
                raise ValueError(f"Trace schema mismatch: {key}")
        _, d, _, meta = prepare(seed, precision, variant, lip)
        if not np.isfinite(trace).all() or not len(trace):
            raise ValueError(f"Invalid samples: {key}")
        dt = meta["step_us"]/1000.
        np.testing.assert_allclose(trace[:, 0], np.arange(len(trace))*dt, rtol=0, atol=1e-10)
        if record.get("release_only"):
            meta["release_only"] = True
        expected = round((5. if meta.get("release_only") else 120.)/dt)
        if (len(trace) > expected or np.any(trace[:-1, 1] > .5)
                or (len(trace) < expected and trace[-1, 1] <= .5)):
            raise ValueError(f"Unexpected stop: {key}")
        if not lip and np.any(trace[:, COLUMNS.index("lip_to_ring_z_N")]):
            raise ValueError(f"Reaction on missing lip: {key}")
        if record != dict(key=key, mujoco=mj.__version__, **summarize(meta, trace)):
            raise ValueError(f"Model, simulator or summary mismatch: {key}")
        pair[lip] = (d.qpos.copy(), trace)
    if not pairs:
        raise ValueError("No experiments")
    for design, pair in pairs.items():
        if len(pair) != 2:
            raise ValueError(f"Missing control for {design}")
        np.testing.assert_array_equal(pair[True][0], pair[False][0])
        a, b = pair[True][1], pair[False][1]
        n = min(len(a), len(b))
        print(*design[:3], "release" if design[3] else "pull", "identical", np.array_equal(a, b),
              "common steps", n, "max paired rise difference (um)",
              1000.*np.max(np.abs(a[:n, 1]-b[:n, 1])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seeds", type=int, nargs="+", default=[41])
    parser.add_argument("--variants", choices=VARIANTS, nargs="+", default=["nominal"])
    parser.add_argument("--precision", choices=PRECISION, nargs="+", default=["convergence"])
    parser.add_argument("--release-only", action="store_true", help="Stop at 5 ms before the axial pull")
    parser.add_argument("--verify", action="store_true", help="Check a saved directory without stepping")
    args = parser.parse_args()
    out = args.out.resolve()
    if args.verify:
        with milli_sim.session():
            return verify(out)
    for values in (args.seeds, args.variants, args.precision):
        if len(set(values)) != len(values):
            parser.error("Duplicate runs requested")
    out.mkdir(parents=True, exist_ok=False)
    with milli_sim.session(), (out/"results.jsonl").open("x") as stream:
        for seed in args.seeds:
            for variant in args.variants:
                for precision in args.precision:
                    for lip in (True, False):
                        key = f"{variant}-{seed}-{precision}-{int(lip)}"
                        info, trace = simulate(seed, precision, variant, lip, args.release_only)
                        np.savez_compressed(out/f"{key}.npz", columns=COLUMNS, trace=trace)
                        result = summarize(info, trace)
                        print(json.dumps(dict(key=key, mujoco=mj.__version__, **result),
                                         allow_nan=False), file=stream, flush=True)
                        print(key, result["max_rise_mm"], result["peak_um"], flush=True)


if __name__ == "__main__":
    main()
