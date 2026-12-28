"""Short, paired M3 contact experiments at real points in the recorded motion.

A phase is specified by elapsed command count, never by a scoring label. No
change to physics is made outside this private, disposable instrument.
"""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np

import milli_sim
from tools.m3_loads import fingerprint, raw


# "female_only" is a negative control: the male coefficient is larger.
# "identity" checks that explicitly selecting mixed contact properties produces
# the same substeps as the unmodified dynamic contact assignment.
CONDITIONS = {"native": None, "female_only": .22, "identity": .45,
              "lower": .30, "higher": .60}


def configure(model, tag, condition):
    """Change only the resolved thread friction; leave the guiding bore alone."""
    if condition == "native":
        return
    female = tag == 9
    if condition == "female_only":
        model.geom_friction[female, 0] = CONDITIONS[condition]
        return
    male = (tag == 7) | (tag == 8)
    a, b = np.flatnonzero(male)[0], np.flatnonzero(female)[0]
    if (model.npair or model.geom_priority[male | female].any()
            or not np.all(model.geom_solmix[male | female] == 1.)
            or not np.all(model.geom_condim[female] == 6)):
        raise ValueError("Unsupported contact settings")
    for prop in ("geom_solimp", "geom_solref", "geom_friction"):
        array = getattr(model, prop)
        if not (np.all(array[male] == array[a]) and np.all(array[female] == array[b])):
            raise ValueError(f"Non-uniform {prop}")
        if prop == "geom_friction":
            array[female] = np.maximum(array[a], array[b])
        else:
            array[female] = .5*(array[a]+array[b])
    model.geom_priority[female] = 1
    model.geom_friction[female, 0] = CONDITIONS[condition]


def contact_check(data, tag, coefficients):
    """Read effective solver coefficients in loaded contacts, not material names."""
    for contact in data.contact:
        a, b = sorted(tag[contact.geom])
        if contact.efc_address >= 0 and a in (7, 8) and b in (9, 10):
            coefficients["thread" if b == 9 else "guide"].add(tuple(contact.friction[:2]))


def replay(trial, start, commands, factor, condition):
    from fastener.sensing import Native, load, model, state

    m, d = model(trial)
    observer = Native(m)
    configure(m, observer.tag, condition)
    m.opt.timestep /= factor
    mj.mj_resetData(m, d)
    load(d, start)
    observer.reset(d)
    np.testing.assert_array_equal(state(d), start)
    coeff = {"thread": set(), "guide": set()}
    block = round(.001/m.opt.timestep)
    rows = np.empty((len(commands)*block, 64))
    for j, target in enumerate(commands):
        d.ctrl[:] = target
        observer.measure(d, rows[j*block:(j+1)*block])
        contact_check(d, observer.tag, coeff)
    if not np.isfinite(rows).all() or rows[:, 19].any():
        raise ValueError("Non-finite or unclassified contact")
    mu = CONDITIONS[condition] if condition not in ("native", "female_only") else .45
    if coeff["thread"] != {(mu, mu)} or not coeff["guide"] <= {(.45, .45)}:
        raise ValueError(f"Unexpected contact mix {coeff}")
    return rows, state(d), {k: sorted(v) for k, v in coeff.items()}


def compare(folder, trial, trace, start_ms, duration_ms, factors):
    end = start_ms+duration_ms
    with np.load(folder/"intervals.npz", allow_pickle=False) as recorded:
        at = {int(t): x for t, x in zip(recorded["sample_ms"], recorded["states"], strict=True)}
        start, reference = at[start_ms], at[end]
        commands = recorded["commands"][start_ms:end].copy()
    for factor in factors:
        base = None
        for condition in CONDITIONS:
            r, finish, coeff = replay(trial, start, commands, factor, condition)
            if condition == "native":
                base = (r, finish)
                if factor == 1:
                    # A resumed witness rezeros its angle and clock. Verify
                    # every other field before interpreting any perturbation.
                    original = trace[start_ms*8:end*8]
                    np.testing.assert_array_equal(original[:, 1], r[:, 1])
                    np.testing.assert_array_equal(original[:, 3:], r[:, 3:])
                    np.testing.assert_allclose(np.diff(original[:, 2]), np.diff(r[:, 2]), rtol=0, atol=1.e-12)
                    np.testing.assert_array_equal(finish, reference)
            if condition in ("female_only", "identity"):
                np.testing.assert_array_equal(base[0], r, err_msg=condition)
                np.testing.assert_array_equal(base[1], finish, err_msg=condition)
            # Axial movement is positive into the coupon. Torque is positive
            # in the clockwise tightening direction. Signed responses are kept.
            yield dict(trial=trial, start_ms=start_ms, duration_ms=duration_ms, step_us=125./factor,
                       substeps=len(r), condition=condition, effective_mu=coeff,
                       start_sha256=fingerprint(start), end_sha256=fingerprint(finish),
                       motor_sha256=fingerprint(commands), witness_sha256=fingerprint(r),
                       torque_mean_mNm=float(-r[:, 8].mean()), torque_abs_peak_mNm=float(abs(r[:, 8]).max()),
                       rotation_deg=float(360.*r[-1, 2]), advance_um=float(1000.*(r[-1, 1]-r[0, 1])),
                       thread_force_mean_N=float(r[:, 33].mean()), guide_force_mean_N=float(r[:, 34].mean()),
                       push_mean_N=float(r[:, 9].mean()), max_thread_overlap_um=float(r[:, 42].max()),
                       max_guide_overlap_um=float(r[:, 43].max()), solver_iterations=int(r[:, 18].max()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("archive", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--start-ms", nargs="+", type=int, default=[10400, 40000, 51200])
    p.add_argument("--duration-ms", type=int, default=240)
    p.add_argument("--factors", nargs="+", choices=(1, 2, 4), type=int, default=[1, 2])
    args = p.parse_args()
    if (any(n <= 0 or n % 20 for n in [*args.start_ms, args.duration_ms])
            or len(set(args.start_ms)) != len(args.start_ms)
            or len(set(args.factors)) != len(args.factors) or args.factors[0] != 1):
        p.error("Use positive, distinct intervals on the 20 ms archive grid; include the native rate first")
    folder, dest = args.archive.resolve(), args.out.resolve()
    with milli_sim.session():
        meta, trace = raw(folder)
        if meta["mode"] != "drive" or meta["substeps"] != 8 or max(args.start_ms)+args.duration_ms > meta["commands"]:
            raise ValueError("Choose a complete M3 drive trace with 125 µs steps")
        with dest.open("x") as stream:
            for t in args.start_ms:
                for item in compare(folder, meta["trial"], trace, t, args.duration_ms, args.factors):
                    print(json.dumps(item, allow_nan=False), file=stream, flush=True)
                    print(t, item["step_us"], item["condition"], item["torque_mean_mNm"], flush=True)


if __name__ == "__main__":
    main()
