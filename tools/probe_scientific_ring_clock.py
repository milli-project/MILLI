"""S04 post-release angular velocity. Fork the exact settled-arm history without changing its end time."""

import argparse
import json
import math
from itertools import pairwise
from pathlib import Path

import mujoco as mj
import numpy as np

from engine.milli_living.env import physics_id
from engine.milli_robots.motion import interpolate
from engine.milli_scientific.workcells.grading import blocks, load
from engine.milli_scientific.workcells.placement import build
from engine.milli_scientific.workcells.verification import verify_pack
from tools.check_scientific_campaign import protocol, read, require

STATE = mj.mjtState.mjSTATE_INTEGRATION
DT = 0.0005


def snapshot(m, d):
    state = np.empty(mj.mj_stateSize(m, STATE))
    mj.mj_getState(m, d, state, STATE)
    return state


def commands(saved):
    ctrl = saved["ctrls"]
    return np.array(
        [u for a, b in pairwise(ctrl) for u, n in interpolate(a, b, 40, DT) for _ in range(n)]
    )


def prepare(path, archived_ccd):
    ep = verify_pack(path)
    protocol(
        "S04",
        ep,
        read(path / "engineering.json"),
        backend=ep["observation_backend"],
        seed=0,
        samples=12,
        profile="reference",
    )
    _, trial = build("S04", 0, None, full=False, **ep["setup_options"])
    m = trial.m
    # The failing free-support revision preceded the tighter local contact tolerance.
    # Accept only a clone matching the full archived physics fingerprint.
    if archived_ccd is not None:
        m.opt.ccd_tolerance = archived_ccd
    require(physics_id(m) == ep["identity"]["compiled"], "different physical model")
    require(
        m.opt.timestep == DT and m.opt.cone == mj.mjtCone.mjCONE_ELLIPTIC,
        "different physics clock or contact law",
    )
    trace = load(path / "measure.npz")
    count = len(trace.samples)
    start = count - 3600
    require(
        start >= 0 and start % 40 == 0 and np.all(trace.dt_ns == 500000),
        "need 1.8 second release window",
    )
    require(not trace.samples[start:, trace.index["pads"]].any(), "arm still in contact")
    expected = trace.samples[
        start:, [trace.index[k] for k in ("omega", "deg", "bearing0", "bearing1", "bearing2")]
    ]
    events = [a + start for a, b in blocks(abs(expected[:, 0]) >= 0.25)]
    with np.load(path / "episode.npz", allow_pickle=False) as data:
        mj.mj_setState(m, trial.d, data["initial"], STATE)
        trial.states[0] = trial.d.qpos.copy()
        trial.samples[0] = trial.d.qvel.copy()
        for u in data["actions"][: start // 40]:
            trial.act(u)
        require(
            np.array_equal(trial.states, data["states"][: start // 40 + 1]),
            "different pre-release state",
        )
        require(
            np.array_equal(trial.samples, data["velocity"][: start // 40 + 1]),
            "different pre-release velocity",
        )
        ctrl = commands(data)
    return m, start, snapshot(m, trial.d), ctrl, events, expected, ep["action_hash"]


def integrate(m, state, ctrl, start, stop, factor, watch=()):
    """Retain the exact 500 Hz control targets and 50 Hz forwards at all refinement factors."""
    d = mj.MjData(m)
    mj.mj_setState(m, d, state, STATE)
    joint = m.joint("analyzer")
    omega, angle = joint.dofadr[0], joint.qposadr[0]
    ring = m.body("analyzer").id
    roller = {m.body(f"roller/{i}").id: i for i in range(3)}
    snapshots = {}
    rows = np.zeros(((stop - start) * factor, 6))
    offset = 0
    for k in range(start, stop):
        if k in watch:
            snapshots[k] = snapshot(m, d)
        d.ctrl[:] = ctrl[k]
        for _ in range(factor):
            mj.mj_step(m, d)
            row = rows[offset]
            offset += 1
            row[0] = math.degrees(d.qvel[omega])
            row[1] = math.degrees(d.qpos[angle])
            for c in d.contact:
                if c.efc_address < 0:
                    continue
                a, b = m.geom_bodyid[c.geom]
                if ring not in (a, b):
                    continue
                other = b if a == ring else a
                require(other in roller, "external ring contact")
                row[2 + roller[other]] += d.efc_force[c.efc_address]
            row[5] = np.max(d.solver_niter)
        if (k + 1) % 40 == 0:
            mj.mj_forward(m, d)
    require(not d.warning.number.any() and np.isfinite(rows).all(), "nonfinite dynamics or warning")
    return rows, snapshots


def stats(samples, factor):
    omega, angle = samples[:, 0], samples[:, 1]
    spike = np.flatnonzero(abs(omega) >= 0.25)
    highest = int(np.argmax(abs(omega)))
    return {
        "peak_dps": float(abs(omega[highest])),
        "peak_ms": highest * 0.5 / factor,
        "speed_excursions": len(blocks(abs(omega) >= 0.25)),
        "speed_excursions_last300ms": len(blocks(abs(omega[-600 * factor :]) >= 0.25)),
        "speed_suffix_ms": float(
            (len(omega) - (spike[-1] + 1 if len(spike) else 0)) * 0.5 / factor
        ),
        "peak_normal_N": float(samples[:, 2:5].max()),
        "max_iterations": int(samples[:, 5].max()),
        "angle_span_deg": float(np.ptp(angle)),
        "end_deg": float(angle[-1]),
    }


def contact_directions(m, state, ctrl):
    """Measure normals from ring towards roller in the actual integrated contact manifold."""
    d = mj.MjData(m)
    mj.mj_setState(m, d, state, STATE)
    d.ctrl[:] = ctrl
    mj.mj_step(m, d)
    ring = m.body("analyzer").id
    records = []
    for c in d.contact:
        a, b = m.geom_bodyid[c.geom]
        if ring not in (a, b) or c.efc_address < 0:
            continue
        i = 0 if a == ring else 1
        roller = m.geom_bodyid[c.geom[1 - i]]
        delta = d.xpos[roller] - d.xpos[ring]
        normal = c.frame[:3] * (1 if i == 0 else -1)
        records.append(
            {
                "roller": m.body(roller).name,
                "rim": m.geom(c.geom[i]).name,
                "radial_cosine": float(delta @ normal / np.linalg.norm(delta)),
                "normal_N": float(d.efc_force[c.efc_address]),
            }
        )
    return records


def diagnose(path, archived_ccd=None):
    m, start, initial, ctrl, events, expected, action = prepare(path, archived_ccd)
    stop = len(ctrl)
    original = m.opt.timestep, m.opt.tolerance, m.opt.iterations, m.opt.disableflags
    baseline, snapshots = integrate(m, initial, ctrl, start, stop, 1, set(events))
    require(
        np.array_equal(baseline[:, :5], expected), "nominal integration differs from the archive"
    )
    result = {
        "actions": action,
        "start_step": start,
        "end_step": stop,
        "excursions": events,
        "archived_model": physics_id(m),
        "archived_ccd": m.opt.ccd_tolerance,
        "settings": [],
        "contact_tolerances": [],
        "local_steps": [],
    }
    _, tolerance, iterations, flags = original
    saved_ccd = m.opt.ccd_tolerance
    try:
        for ccd in dict.fromkeys([saved_ccd, 1e-9, 1e-10, 1e-12]):
            m.opt.ccd_tolerance = ccd
            checks = []
            for k, state in snapshots.items():
                rows, _ = integrate(m, state, ctrl, k, k + 1, 1)
                checks.append(
                    {
                        "step": k,
                        "speed_dps": float(rows[0, 0]),
                        "roller_normals_N": rows[0, 2:5].tolist(),
                        "contacts": contact_directions(m, state, ctrl[k]),
                    }
                )
            data = baseline if ccd == saved_ccd else integrate(m, initial, ctrl, start, stop, 1)[0]
            detail = {"ccd": ccd, "local": checks, **stats(data, 1)}
            if ccd == 1e-10:
                detail["refinements"] = []
                for factor in (2, 4, 8):
                    m.opt.timestep = DT / factor
                    fine = integrate(m, initial, ctrl, start, stop, factor)[0]
                    detail["refinements"].append(
                        {
                            "dt_us": 500 / factor,
                            **stats(fine, factor),
                            "max_angle_change_deg": float(
                                abs(fine[factor - 1 :: factor, 1] - data[:, 1]).max()
                            ),
                        }
                    )
                m.opt.timestep = DT
            result["contact_tolerances"].append(detail)
        m.opt.ccd_tolerance = saved_ccd
        # Branch exactly at each nominal peak, keeping solver warm-start and arm controls.
        # Integrate just one original 0.5 ms interval at progressively finer resolution.
        for k, state in snapshots.items():
            event = {"step": k, "series": []}
            for f in (1, 2, 4, 8, 16, 32):
                m.opt.timestep = DT / f
                local, _ = integrate(m, state, ctrl, k, k + 1, f)
                if f == 1:
                    require(
                        np.array_equal(local, baseline[k - start : k - start + 1]),
                        "local branch mismatch",
                    )
                event["series"].append(
                    {
                        "dt_us": 500 / f,
                        "peak_dps": float(abs(local[:, 0]).max()),
                        "end_dps": float(local[-1, 0]),
                        "peak_N": float(local[:, 2:5].max()),
                        "normal_impulse_mNs": (local[:, 2:5].mean(0) * 0.5).tolist(),
                    }
                )
            result["local_steps"].append(event)
        for name, tol, it, disable, factors in (
            ("nominal", tolerance, iterations, flags, [1, 2, 4, 8, 16]),
            ("tight", 1e-13, iterations, flags, [1, 2, 4]),
            ("more_iterations", tolerance, 128, flags, [1]),
            (
                "cold",
                tolerance,
                iterations,
                flags | int(mj.mjtDisableBit.mjDSBL_WARMSTART),
                [1, 2, 4],
            ),
        ):
            m.opt.tolerance, m.opt.iterations, m.opt.disableflags = tol, it, disable
            for f in factors:
                m.opt.timestep = DT / f
                data = (
                    baseline
                    if name == "nominal" and f == 1
                    else integrate(m, initial, ctrl, start, stop, f)[0]
                )
                result["settings"].append(
                    {
                        "solver": name,
                        "dt_us": 500 / f,
                        "tolerance": tol,
                        "iteration_cap": it,
                        **stats(data, f),
                        "max_drift_from_original_deg": float(
                            abs(data[f - 1 :: f, 1] - baseline[:, 1]).max()
                        ),
                    }
                )
    finally:
        m.opt.ccd_tolerance = saved_ccd
        m.opt.timestep, m.opt.tolerance, m.opt.iterations, m.opt.disableflags = original
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument(
        "--archived-ccd",
        type=float,
        help="Original contact tolerance, checked against the physical fingerprint",
    )
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    result = diagnose(args.episode, args.archived_ccd)
    with args.out.open("x") as f:
        print(json.dumps(result, indent=2, allow_nan=False), file=f)
