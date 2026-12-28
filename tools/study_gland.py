"""Measure O-ring insertion on an isolated, force-limited axial slide.

Uses the installed v2 curved material kernel and the stock sleeve program.
Run with bash milli python -m tools.study_gland DIR from the project root.
"""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree

import mujoco as mj
import numpy as np

import milli_sim


def fixture(seed, offset, precision, *, blank=False, leave_ms=332):
    from pistongland.curved import ArcMeter, ArcShop, Curved
    from pistongland.grade import profile
    from pistongland.model import Die, create, mm
    from pistongland.offset import errors
    from pistongland.sleeve import Program
    from pistongland.station import design

    class Slide(ArcShop):
        def __init__(self, c):
            # Reuse the v2 ring, piston and fingers without the robot or feeder.
            Die.__init__(self, c)

    c = Curved(**asdict(design(seed, "fixture", precision)))
    dx, dy, _ = -errors(offset, seed)
    p = Program(dx=dx, dy=dy, leave=leave_ms*.001)
    die = Slide(c)
    carriage = create(die.w, "body", name="carriage", pos=mm([dx, dy, p.start]))
    create(carriage, "inertial", mass=p.mass, pos=mm([0., 0., 27.2]),
           diaginertia=[7.41e-5, 7.41e-5, 4.32e-5])
    create(carriage, "joint", name="stroke", type="slide", axis="0 0 1",
           range=mm([-p.start-2., 2.]))
    die.fingers(carriage)
    die.piston(create(die.w, "body", name="piston"))
    if not blank:
        die.ring([0., 0., c.start+c.drop])
    create(create(die.root, "actuator"), "position", name="manual", joint="stroke",
           kp=p.kp, kv=p.kd, forcelimited="true", forcerange=[-p.capacity, p.capacity])
    xml = ElementTree.tostring(die.root, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    x = SimpleNamespace(c=c, m=m, d=mj.MjData(m))
    if blank:
        return x, p, sha256(xml.encode()).hexdigest()
    x.meter = ArcMeter(x)
    # The slide operates in the mandrel frame, not at the robot's world datum.
    x.meter.P[:] = 0.
    x.meter.prepare(x.d)
    plate = profile(x)
    if x.d.ncon or m.neq or m.nu != 1 or not plate:
        raise ValueError("Expected free initial state and intact two-sided gland")
    meta = dict(seed=seed, offset=offset, precision=precision, step_us=c.step, program=asdict(p),
                model=sha256(xml.encode()).hexdigest(), kernel=sha256(x.meter.dll.read_bytes()).hexdigest(),
                mujoco=mj.__version__, profile_mm=plate, mass_g=1000*c.mass, n=c.n,
                diameter_mm=c.diameter, id_mm=c.ID, angle_deg=c.slope, arc_error_um=c.bound*1000,
                installed_id_stretch_pct=100*(2*plate["bore"]/c.ID-1))
    return x, p, meta


def simulate(x, p):
    from pistongland.sleeve import Rig

    d, c = x.d, x.c
    count = round(.001/c.dt)
    samples = np.empty((count, x.meter.width))
    digest = sha256()
    history, phases, means, lows, highs = [], [], [], [], []
    fault = ""
    for phase, target in Rig.profile(x, p):
        d.ctrl[0] = .001*(target-p.start) + c.gravity*(p.mass+8*c.pusher_mass)/p.kp
        x.meter.advance(d, samples)
        if not np.isfinite(samples).all() or not np.isfinite(d.qpos).all():
            raise ArithmeticError("Non-finite integration")
        digest.update(samples.data)
        phases.append(phase)
        history.append([d.time, target, p.start+d.qpos[0]*1e3, d.actuator_force[0]])
        means.append(samples.mean(axis=0))
        low, high = samples.min(axis=0), samples.max(axis=0)
        lows.append(low)
        highs.append(high)
        # Match the commissioning bench aborts, independent of the grade checks.
        for reason, hit in (("depth", high[27] > .00046), ("stretch", high[7] > 1.48),
                            ("fold", low[6] < .755), ("incident", high[79] > .23),
                            ("speed", high[12] > 17.**2)):
            if hit:
                fault = reason
                break
        if fault:
            break
    arrays = dict(history=np.array(history), phases=np.array(phases), mean=np.array(means),
                  low=np.array(lows), high=np.array(highs))
    return arrays, dict(raw=digest.hexdigest(), fault=fault, ticks=count*len(phases))


def summarize(x, arrays):
    c = x.c
    h, avg, lo, hi = (arrays[k] for k in ("history", "mean", "low", "high"))
    i = np.argmax(-avg[:, 49])
    j = np.argmax(hi[:, 27])
    high, low = hi.max(axis=0), lo.min(axis=0)
    result = dict(duration_ms=len(h), peak_normal_N=high[48], peak_piston_N=high[76],
                  peak_overlap_um=high[27]*1e6, peak_overlap_ms=int(j),
                  peak_overlap_pair=[x.m.geom(int(index)).name for index in hi[j, 28:30]]
                  if hi[j, 27] and lo[j, 28] == hi[j, 28] and lo[j, 29] == hi[j, 29] else None,
                  peak_push_1ms_N=-avg[i, 49], peak_push_ms=int(i), face_at_peak_mm=h[i, 2],
                  peak_strain_pct=100*(high[7]-1.), min_section_mm=2000*low[14],
                  min_stretch=low[6], iterations=high[30], min_face_mm=h[:, 2].min(),
                  peak_contact_N=high[92], unexpected_N=high[79])
    if arrays["phases"][-1] == "inspection" and len(h) >= 150:
        tail = slice(-150, None)
        weight = c.gravity*c.mass
        result.update(end_sectors=lo[tail, 83].min(), end_root_N=avg[tail, 38].mean(),
                      end_overlap_um=hi[tail, 27].max()*1e6, weight_N=weight,
                      end_vertical_N=avg[tail][:, [37, 39, 41]].sum(axis=1).mean(),
                      end_margin_mm=c.z0-hi[tail, 23].max()*1000,
                      end_petal_N=hi[tail, 48].max(), end_piston_N=hi[tail, 76].max(),
                      end_speed_mm_s=1000*np.sqrt(hi[tail, 12].max()))
    return result


def inspect_trace(x, p, arrays, record):
    """Audit the saved millisecond envelopes and evaluate independent physical checks."""
    from pistongland.sleeve import Rig

    history, phases, avg, low, high = (arrays[k] for k in ("history", "phases", "mean", "low", "high"))
    n = len(history)
    dwell = round(.001/x.c.dt)
    seq = list(Rig.profile(x, p))
    if (not n or n > len(seq) or (not record["fault"] and n != len(seq))
            or record["ticks"] != n*dwell or history.shape != (n, 4)):
        raise ValueError("Truncated or inconsistent trial")
    np.testing.assert_array_equal(phases, [stage for stage, _ in seq[:n]])
    np.testing.assert_array_equal(history[:, 1], [u for _, u in seq[:n]])
    np.testing.assert_allclose(history[:, 0], .001*np.arange(1, n+1), rtol=0, atol=1e-9)
    if not np.isfinite(history).all() or np.abs(history[:, 3]).max() > p.capacity+1.e-9:
        raise ValueError("Invalid position or actuator force")
    for matrix in (avg, low, high):
        if matrix.shape != (n, 96) or not np.isfinite(matrix).all():
            raise ValueError("Invalid observer data")
    np.testing.assert_allclose(low[:, 0], np.arange(n)*.001, rtol=0, atol=1e-9)
    np.testing.assert_allclose(high[:, 0], history[:, 0]-x.c.dt, rtol=0, atol=1e-9)
    if np.any(low > high) or np.any(avg < low-1e-9) or np.any(avg > high+1e-9):
        raise ValueError("Inconsistent observer envelope")

    # The isolated rig has no robot trajectory. Never emit a task verdict.
    hi, lo = high.max(axis=0), low.min(axis=0)
    gates = dict(overlap=hi[27] < .00025,
                 material=hi[7] < 1.29 and lo[6] > .83 and lo[24] > .10 and hi[12] < 19.**2,
                 force=hi[92] < 23. and hi[48] < 18. and hi[76] < 52.,
                 collision=hi[79] < .034 and hi[78] < .011 and hi[32] < .025,
                 iterations=hi[30] < x.m.opt.iterations)
    if not record["fault"]:
        end = slice(-150, None)
        a, b = low[end].min(axis=0), high[end].max(axis=0)
        c = x.c
        gates.update(all_sectors=a[83] == c.n and a[38] > .15 and a[26] > .021 and b[34] < 1.e-5,
                     clearance=b[23]*1000 <= c.z0+.014, released=b[48] < 1e-6 and b[76] < 1e-5,
                     settled=b[12] < .005**2 and b[27] < .000028,
                     gravity=abs(record["end_vertical_N"]/record["weight_N"]-1.) < .11)
    first = np.flatnonzero(high[:, 48] > .035)
    return dict(failed_checks=[k for k, v in gates.items() if not v],
                first_petal_ms=int(first[0]) if len(first) else None,
                guide_load_N=float(avg[40:50, 35].mean()) if n >= 50 else None,
                actuator_limit_samples=int((np.abs(history[:, 3]) >= p.capacity-1.e-9).sum()),
                peak_piston_ms=int(high[:, 76].argmax()),
                partial_stats_ms=int((high[:, 94] > 0).sum()))


def verify_blank(out, record):
    from pistongland.station import SCALES

    ms = record["leave_ms"]
    precision = next(k for k, v in SCALES.items() if v == record["step_us"])
    x, _, model = fixture(0, "aligned", precision, blank=True)
    key = f"blank-{precision}-{ms}"
    with np.load(out/f"{key}.npz") as trace:
        a = trace["trace"]
        columns = trace["columns"].tolist()
    if columns != ["face_mm", "lead", "upper", "pilot", "channel", "skirt"]:
        raise ValueError(f"Unexpected contact categories {key}")
    if a.shape != (ms*round(.001/x.c.dt), len(columns)) or not np.isfinite(a).all():
        raise ValueError(f"Invalid blank trace {key}")
    if blank_summary(model, ms, x.c, a, columns[1:]) != record:
        raise ValueError(f"Invalid return summary {key}")
    print(key, "peak_N", record["peak_N"], "steps_at_or_above_52_N", record["over_steps"])
    return key


def verify(out):
    seen = set()
    for line in (out/"results.jsonl").read_text().splitlines():
        record = json.loads(line)
        if "leave_ms" in record:
            key = verify_blank(out, record)
            if key in seen:
                raise ValueError(f"Repeated trace {key}")
            seen.add(key)
            continue
        seed, offset, precision = (record[k] for k in ("seed", "offset", "precision"))
        x, p, meta = fixture(seed, offset, precision, leave_ms=round(record["program"]["leave"]*1000))
        key = f"{seed}-{precision}-{offset}"
        path = out/f"{key}.npz"
        if key in seen or sha256(path.read_bytes()).hexdigest() != record["trace"]:
            raise ValueError(f"Duplicate or mismatched trace {key}")
        seen.add(key)
        with np.load(path) as trace:
            arrays = dict(trace)
        checks = inspect_trace(x, p, arrays, record)
        expected = dict(**meta, **summarize(x, arrays))
        if any(record[k] != v for k, v in expected.items()):
            raise ValueError(f"Model or measurement mismatch {key}")
        print(key, json.dumps(checks, allow_nan=False))
    if not seen or {f.stem for f in out.glob("*.npz")} != seen:
        raise ValueError("Missing or unindexed trials")


def blank_return(precision, leave_ms):
    """Separate a sleeve/mandrel impact from contact with the elastomer."""
    from dataclasses import replace
    from pistongland.sleeve import Rig

    x, p, model = fixture(0, "aligned", precision, blank=True)
    p = replace(p, leave=leave_ms*.001)
    d, m, c = x.d, x.m, x.c
    # Start clear of the cylindrical land with open leaves. Allow them to
    # relax under their own springs for the entire stock hold interval.
    d.qpos[0] = .001*(p.distance-p.start)
    d.qpos[1:] = .001*(c.rod_r-c.x0+.010)
    mj.mj_forward(m, d)
    if d.ncon or m.nq != 9:
        raise ValueError("Invalid sleeve-only initial state")
    f = np.empty(6)
    names = {m.geom(k).id: k for k in ("lead", "upper", "pilot", "channel", "skirt")}
    nose = {m.geom(f"nose{i}").id for i in range(8)}
    rows = []
    for phase, u in Rig.profile(x, p):
        if phase not in ("hold", "back"):
            continue
        d.ctrl[0] = .001*(u-p.start) + c.gravity*(p.mass+8*c.pusher_mass)/p.kp
        for _ in range(round(.001/c.dt)):
            mj.mj_step(m, d)
            z = d.site("face").xpos[2]*1e3
            # Record every integration step during retraction, including zero load.
            if phase == "hold":
                continue
            load = dict.fromkeys(names.values(), 0.)
            for j, hit in enumerate(d.contact):
                a, b = hit.geom
                if a in nose:
                    a, b = b, a
                if b not in nose or a not in names:
                    raise ValueError("Unexpected contact in empty return")
                mj.mj_contactForce(m, d, j, f)
                load[names[a]] += f[0]
            rows.append((z, *load.values()))
    a = np.asarray(rows)
    if d.warning.number.any() or not np.isfinite(a).all() or len(a) != leave_ms*round(.001/c.dt):
        raise ArithmeticError("Invalid return")
    return blank_summary(model, leave_ms, c, a, names.values()), a


def blank_summary(model, leave_ms, c, a, columns):
    total = a[:, 1:].sum(1)
    peak = int(total.argmax())
    return dict(model=model, leave_ms=leave_ms, step_us=c.step, peak_N=total[peak],
                peak_ms=peak*c.dt*1000, face_mm=a[peak, 0], over_steps=int((total >= 52.).sum()),
                peak_components_N=dict(zip(columns, a[peak, 1:])),
                trace_sha256=sha256(a.data).hexdigest())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--seed", type=int, default=10537)
    parser.add_argument("--offsets", nargs="+", choices=["aligned", "r035", "r070", "r120", "r200"],
                        default=["aligned", "r070"])
    parser.add_argument("--precision", nargs="+", choices=["full", "fine", "convergence"], default=["full"])
    parser.add_argument("--verify", action="store_true", help="Recheck saved trials without integrating")
    parser.add_argument("--blank", action="store_true", help="Compare aligned return speeds without a seal")
    parser.add_argument("--leave-ms", type=int, choices=[332, 498, 664], default=332,
                        help="Return time in the complete insertion trial")
    args = parser.parse_args()
    out = args.out.resolve()
    if args.verify:
        with milli_sim.session():
            return verify(out)
    if len(set(args.precision)) != len(args.precision) or len(set(args.offsets)) != len(args.offsets):
        parser.error("Duplicate trials requested")
    out.mkdir(parents=True, exist_ok=False)
    with milli_sim.session(), (out/"results.jsonl").open("x") as stream:
        for precision in args.precision:
            if args.blank:
                for leave_ms in (332, 498, 664):
                    result, trace = blank_return(precision, leave_ms)
                    np.savez_compressed(out/f"blank-{precision}-{leave_ms}.npz", trace=trace,
                                        columns=["face_mm", *result["peak_components_N"]])
                    print(json.dumps(result, allow_nan=False), file=stream, flush=True)
                    print(result, flush=True)
                continue
            for offset in args.offsets:
                key = f"{args.seed}-{precision}-{offset}"
                x, p, meta = fixture(args.seed, offset, precision, leave_ms=args.leave_ms)
                arrays, state = simulate(x, p)
                path = out/f"{key}.npz"
                with path.open("xb") as file:
                    np.savez_compressed(file, **arrays)
                summary = summarize(x, arrays)
                record = dict(**meta, **state, **summary, trace=sha256(path.read_bytes()).hexdigest())
                print(json.dumps(record, allow_nan=False), file=stream, flush=True)
                print(key, state["fault"], summary, flush=True)


if __name__ == "__main__":
    main()
