"""Replay the four step-sensitive ICSP cases to locate pre-contact differences."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import milli_sim

from .check_icsp_gauge import digest
from .icsp_gauge_report import read


def shoulder(c, offsets, pose):
    """Project all 24 shank/bevel corners along the board normal at a fixed pose."""
    from throughhole.gauge import facets
    from throughhole.model import LAND, PADS, TIP, TAIL, square

    centre = (pose[:3]*1000-c.at) @ c.R
    R = c.R.T @ Rotation.from_quat(np.roll(pose[3:], -1)).as_matrix()
    corners = np.empty((6, 4, 3))
    corners[:, :, :2] = PADS[:, None, :] + square(c.width*.5)
    corners[:, :, 2] = -TAIL+TIP
    world = corners @ R.T + centre
    clearance = c.diameter*.5*np.cos(np.pi/c.sides) - (
        world[:, :, :2] - (PADS+offsets)[:, None, :]) @ facets(c).T
    return dict(centre_um=(centre*1000).tolist(),
                rotvec_deg=Rotation.from_matrix(R).as_rotvec(degrees=True).tolist(),
                projected_margin_um=float(1000*clearance.min()),
                lowest_shoulder_above_land_um=float(1000*(world[:, :, 2].min()-LAND)))


def replay(item, plan):
    from throughhole.audit import Meter
    from throughhole.gauge import Config, Coupon, DT

    case, r = item["case"], item["result"]
    c = Config(step=case["step"], diameter=case["diameter"])
    s = Coupon(c, r["offsets_mm"])
    if sha256(s.xml.encode()).hexdigest() != r["model_sha256"]:
        raise ValueError("Coupon no longer matches the trial")
    meter = Meter(s)
    history = np.zeros((r["steps"], 32))
    n = round(DT/s.m.opt.timestep)
    for i, control in enumerate(plan.commands[:r["issued"]]):
        s.d.ctrl[s.active] = control
        meter.interval(history[n*i:n*(i+1)])
    if sha256(memoryview(history)).hexdigest() != r["trace_sha256"]:
        raise ValueError("Changed trajectory, cannot compare onset")
    # All times refer to the state just before the respective dynamics solve.
    if np.max(abs(history[:, 0]*1.e6 - c.step*np.arange(len(history)))) > .001:
        raise ValueError("Unexpected timeline")
    force = history[:, 10:16].sum(axis=1)
    if abs(force.max()-r["barrel_normal_N"]) > 1.e-9:
        raise ValueError("Unexpected barrel reaction")
    first = int(np.flatnonzero(force > 0.)[0])
    peak = int(np.argmax(force))
    record = dict(step_us=c.step, mode=case["mode"], trace_sha256=r["trace_sha256"],
                  first_us=c.step*first, peak_us=c.step*peak, peak_N=float(force[peak]),
                  peak_by_pin_N=history[peak, 10:16].tolist())
    print(case, record["first_us"], record["peak_us"], flush=True)
    return record, c, s.offsets, history[:first, 1:8].copy()


def diagnose(root):
    from throughhole.gauge import Plan
    meta, items = read(root)
    with np.load(root / "plan.npz") as archive:
        plan = Plan(**archive)
    selected = [i for i in items if i["case"]["seed"] == 0 and i["case"]["diameter"] == .95]
    if len(selected) != 4:
        raise ValueError("Incomplete matched set")
    traces = [replay(i, plan) for i in selected]
    common_step = max(c.step for _, c, _, _ in traces)
    first = min(r["first_us"] for r, _, _, _ in traces)
    times = dict(align_us=1000.*int(np.flatnonzero(plan.phases == "enter")[0]),
                 pre_contact_us=common_step*(np.ceil(first/common_step)-1))
    pair = {}
    for record, c, offsets, poses in traces:
        for key, t in times.items():
            if t < 0 or t % c.step or t >= min(len(poses)*c.step, first):
                raise ValueError("Pre-contact anchor is outside the shared free-flight interval")
            record[key[:-3]] = shoulder(c, offsets, poses[int(t/c.step)])
        # During the selected prefix the patterned sectors must have no
        # influence on the robot-carried part at each fixed integration step.
        prefix = poses[:int(times["pre_contact_us"]/c.step)+1]
        if c.step in pair:
            np.testing.assert_array_equal(prefix, pair[c.step])
        pair[c.step] = prefix
    return dict(archive=meta["archive"], source=digest(__file__), diameter_mm=.95, seed=0,
                **times, cases=[r for r, *_ in traces])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    with milli_sim.session():
        result = diagnose(root)
    with output.open("x", encoding="utf-8") as f:
        print(json.dumps(result, allow_nan=False, indent=2), file=f)


if __name__ == "__main__":
    main()
