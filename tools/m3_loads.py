"""Reduce verified M3 traces into signed torque, seating and pitch diagnostics.

Works offline on tools.check_m3_process archives. No labelled trajectory stage
is used to find motion or to grade the process. All columns come from the
native, pre-integration witness; the final state is retained separately.
"""
import argparse
import hashlib
import json
from pathlib import Path
from shutil import copyfile

import numpy as np

import milli_sim


COLUMNS = ("time_s", "depth_mm", "clockwise_turns", "tilt_deg", "drive_mNm", "downward_N",
           "thread_normal_N", "seat_z_N", "socket_normal_N", "overlap_um", "speed_ratio",
           "jaw_um", "jaw1_key_N", "jaw2_key_N")

# Same five contact pairs as fastener.grade.safety / jaw_penetration.
# The key-holder pair participates even when the fingers have released.
GRIP_COLUMNS = (37, 38, 39, 45, 46)
GRIP_REGIONS = ("holder", "jaw1_key", "jaw2_key", "jaw1_head", "jaw2_head")


def grip_record(trace, dt):
    """Locate short overlap incidents before averaging into plot windows."""
    contacts = trace[:, GRIP_COLUMNS]
    tick, region = np.unravel_index(contacts.argmax(), contacts.shape)
    limit = np.max(contacts, axis=1) >= 100.
    return dict(peak_um=float(contacts[tick, region]), peak_step=int(tick),
                pair=GRIP_REGIONS[region], duration_ms=float(limit.sum()*dt*1000),
                incidents=int(limit[0]) + int(np.count_nonzero(limit[1:] & ~limit[:-1])))


def run_name(meta):
    variant = meta.get("variant", "base")
    if variant not in ("base", "smooth", "relieved") or (variant == "relieved" and meta["mode"] != "undo"):
        raise ValueError("Unsupported command stream")
    suffix = "" if variant == "base" else "-" + variant
    return f'{meta["trial"]}-{meta["mode"]}{suffix}'


def fingerprint(array):
    return hashlib.sha256(np.ascontiguousarray(array).data).hexdigest()


def raw(folder):
    """Require a finished, authentic target stream and consistent full-rate evidence."""
    from fastener.baseline import plan
    from fastener.sensing import model
    from fastener.accept import inspect
    from fastener.grade import decision

    report = json.loads((folder/"process.json").read_bytes())
    setup = json.loads((folder/"setup.json").read_bytes())
    if not report["complete"] or any(report[k] != v for k, v in setup.items()):
        raise ValueError(f"Incomplete or mixed recording {folder}")
    idx, mode = report["trial"], report["mode"]
    m, _ = model(idx)
    variant = report.get("variant", "base")
    run_name(report)
    initial, targets, _ = plan(idx, mode, variant)
    if (fingerprint(initial) != report["reset_sha256"] or fingerprint(targets) != report["motor_sha256"]
            or len(targets) != report["commands"] or report["commands"] != report["total_ms"]
            or report["solver_dt_s"] != m.opt.timestep or report["substeps"] != round(.001/m.opt.timestep)):
        raise ValueError(f"Unknown archive, target or clock at {folder}")
    r = np.load(folder/"substeps.npy", mmap_mode="r", allow_pickle=False)
    if (r.shape != (report["substeps"]*len(targets), 64) or r.dtype != np.float64
            or fingerprint(r) != report["raw_sha256"] or not np.isfinite(r).all()):
        raise ValueError(f"Missing or corrupt full-rate samples at {folder}")
    np.testing.assert_allclose(r[:, 0], np.arange(len(r))*m.opt.timestep, rtol=0, atol=2e-7)
    with np.load(folder/"intervals.npz", allow_pickle=False) as a:
        stamps, states = a["sample_ms"], a["states"]
        np.testing.assert_array_equal(stamps, np.r_[np.arange(20, len(targets), 20), len(targets)])
        np.testing.assert_array_equal(targets, a["commands"])
        np.testing.assert_array_equal(initial, a["initial"])
        np.testing.assert_array_equal(states[:, 43:51], targets[stamps-1])
        np.testing.assert_array_equal(states[-1], a["final"])
        np.testing.assert_allclose(states[:, 0] - initial[0], stamps*.001, rtol=0, atol=2e-7)
        if "checkpoints_sha256" in report and fingerprint(states) != report["checkpoints_sha256"]:
            raise ValueError(f"Corrupt state history at {folder}")
        if fingerprint(a["final"]) != report["end_sha256"]:
            raise ValueError(f"Wrong final state at {folder}")
        residuals = inspect(r, states, stamps, initial, a["final"], m.opt.timestep, m.body("fixture").pos)
        for k, errors in report["impulse"].items():
            for name, value in errors.items():
                np.testing.assert_allclose(residuals[k][name], value, rtol=1e-9, atol=1e-16)
        checks = np.max(a["checks"], axis=0)
        np.testing.assert_array_equal(checks, [*report["witness_delta_mNm_N"], report["max_direct_mNm"]])
    if np.max(checks[:2]) > 1.e-8:
        raise ValueError("Socket force and moment do not agree with the independent reaction")
    if "limits" in report:
        limits = report["limits"]
        if (limits["ticks"] != len(r) or limits["travel_excess"] != max(limits["travel"])
                or len(limits["travel"]) != m.nu):
            raise ValueError("Inconsistent travel witness")
        expected = decision(r, m.opt.timestep, mode, limits, m.opt.iterations)
        if json.loads(json.dumps(expected, allow_nan=False)) != report["decision"]:
            raise ValueError("Recorded engineering decision does not match evidence")
    return report, r


def motion(r, mode):
    """Displacement statistics, in physical signs even when the action reverses."""
    # Clockwise is positive in column 2. The signal at column 8 is signed
    # right-handed Mz in mN m. Thus clockwise drive has a negative Mz.
    turns, depth = r[:, 2]-r[0, 2], r[:, 1]
    direction = -1. if mode == "undo" else 1.
    delta = np.diff(turns)
    forward = np.maximum(direction*delta, 0.)
    moment = -direction*r[:, 8]
    progress = direction*turns
    stats = dict(start_depth_mm=float(depth[0]), end_depth_mm=float(depth[-1]),
                 clockwise_turns=float(turns[-1]), seat_peak_z_N=float(r[:, 17].max()),
                 peak_abs_torque_mNm=float(np.abs(moment).max()),
                 peak_downward_N=float(r[:, 9].max()), pitch_mm=None,
                 peak_overlap_um=float(r[:, 36:48].max()))
    if mode == "store":
        # The return-to-rack trace has no prescribed rotational motion.
        return stats
    interval = (progress > 1.) & (progress < 11.5)
    if np.count_nonzero(interval) >= 2 and np.ptp(turns[interval]) > 1.:
        slope, intercept = np.polyfit(turns[interval], depth[interval], 1)
        residual = depth[interval] - (turns[interval]*slope+intercept)
        stats.update(pitch_mm=float(slope), pitch_residual_p95_um=float(np.quantile(abs(residual), .95)*1e3))
    stats.update(reverse_turns=float(np.maximum(-direction*delta, 0.).sum()),
                 yaw_work_mJ=float(-2*np.pi*np.sum(delta*r[:-1, 8])))
    # Load-weighted by *actual forward angular travel*. Pauses and regrasp
    # intervals cannot dominate the statistics merely by lasting longer.
    bands = []
    k = np.floor(progress[:-1]*2).astype(int)
    active = (r[:-1, 51] > .0001) & (r[:-1, 3] > .15) & (r[:-1, 4] < 150.)
    for half in range(24):
        mask = (k == half) & (forward > 0.)
        if not mask.any():
            continue
        weights = forward[mask]
        def travel_weighted(values):
            return float(np.average(values[mask], weights=weights))
        bands.append(dict(start_turn=half/2, travel_turns=float(weights.sum()),
                          drive_mNm=travel_weighted(moment[:-1]),
                          downward_N=travel_weighted(r[:-1, 9]),
                          thread_normal_N=travel_weighted(r[:-1, 33]),
                          engaged_fraction=travel_weighted(active)))
    stats["bands"] = bands
    return stats


def timeline(r, mode, block):
    """Visible ranges, in aligned 50 ms windows, retaining both signs of spikes."""
    direction = -1. if mode == "undo" else 1.
    start = np.arange(0, len(r), block)
    traces = [r[:, 0], r[:, 1], r[:, 2], r[:, 7], -direction*r[:, 8], r[:, 9], r[:, 33],
              r[:, 17], r[:, 51] + r[:, 52], np.max(r[:, 36:48], axis=1), r[:, 62],
              r[:, GRIP_COLUMNS].max(axis=1), r[:, 10], r[:, 11]]
    series = {}
    for name, values in zip(COLUMNS, traces, strict=True):
        if name == "time_s":
            series[name] = np.round(values[start], 6).tolist()
            continue
        lows, highs = np.minimum.reduceat(values, start), np.maximum.reduceat(values, start)
        avg = np.add.reduceat(values, start)/np.diff(np.r_[start, len(r)])
        series[name] = np.round(np.column_stack((lows, avg, highs)), 6).tolist()
    return series


def reduce_archive(folder, pictures=None):
    meta, trace = raw(folder)
    summary = motion(trace, meta["mode"])
    summary["grip"] = grip_record(trace, meta["solver_dt_s"])
    if (summary["grip"]["incidents"] == 0) != meta["decision"]["checks"]["jaw_penetration"]:
        raise ValueError("Gripper history does not match the recorded safety check")
    limit = trace[:, 62] > 1
    peak = int(trace[:, 62].argmax())
    summary.update(speed=dict(
        peak_ratio=float(trace[peak, 62]), peak_step=peak,
        duration_ms=float(limit.sum()*meta["solver_dt_s"]*1000),
        incidents=int(limit[0]) + int(np.count_nonzero(limit[1:] & ~limit[:-1])),
    ))
    result = dict(record=meta, physics=summary, windows=timeline(trace, meta["mode"], 50*meta["substeps"]))
    if pictures is not None:
        from tools.m3_exposures import validate
        result["exposures"] = validate(pictures, folder, meta, trace)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("archives", nargs="+", type=Path)
    p.add_argument("--pictures", nargs="+", type=Path, default=[],
                   help="Selected verified m3_exposures directories, one per illustrated run")
    p.add_argument("--friction", type=Path, help="Friction sweep from an original drive in this bundle")
    args = p.parse_args()
    folders = [path.resolve() for path in args.archives]
    pictures = {path.name: path.resolve() for path in args.pictures}
    if len(pictures) != len(args.pictures):
        p.error("Repeated picture archive")
    with milli_sim.session():
        items = []
        for folder in folders:
            meta = json.loads((folder/"process.json").read_bytes())
            name = run_name(meta)
            items.append(reduce_archive(folder, pictures.pop(name, None)))
    if pictures:
        p.error(f"Pictures without process recordings: {', '.join(pictures)}")
    if args.friction:
        from tools.m3_thread_report import attach
        index = json.loads(args.friction.read_text().splitlines()[0])["trial"]
        matches = [(item, folder) for item, folder in zip(items, folders, strict=True)
                   if run_name(item["record"]) == f"{index}-drive"]
        if len(matches) != 1:
            p.error("Need one matching original tightening run for the friction records")
        item, folder = matches[0]
        item["friction"] = attach(args.friction, item["record"], folder)
    if len({run_name(i["record"]) for i in items}) != len(items):
        p.error("Repeated trial, variant and mode")
    args.out.mkdir(exist_ok=False, parents=True)
    for item in items:
        if "exposures" in item:
            dataset = item["exposures"]
            source, = (path for path in args.pictures if path.name == dataset["archive"])
            dest = args.out/"frames"/source.name
            dest.mkdir(parents=True)
            copyfile(source/"frames.json", dest/"frames.json")
            for row in dataset["frames"]:
                for camera in row["cameras"].values():
                    copyfile(source/camera["file"], dest/camera["file"])
    data = dict(window_ms=50, fields=["min", "mean", "max"], runs=items)
    dump = json.dumps(data, separators=(",", ":"), allow_nan=False)
    (args.out/"loads.json").write_text(dump+"\n")
    template = Path(__file__).with_name("m3_loads.html").read_text(encoding="utf-8")
    (args.out/"index.html").write_text(template.replace("/*DATA*/", dump.replace("<", "\\u003c")), encoding="utf-8")
    summary = [{k: v for k, v in result.items() if k != "windows"} for result in items]
    (args.out/"summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    for r in items:
        print(r["record"]["trial"], r["record"]["mode"], r["record"]["decision"]["passed"],
              r["physics"]["pitch_mm"], r["physics"]["peak_abs_torque_mNm"])


if __name__ == "__main__":
    main()
