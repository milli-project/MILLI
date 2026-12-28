"""Non-policy ablation with ideal external metrology of the six machined holes."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import milli_sim

from .check_icsp_gauge import digest
from .icsp_gauge_report import read


def measured_centres(s):
    """Average the 64 upper inner edges on each compiled coupon. No target labels."""
    from throughhole.model import LAND, PADS
    m, d, c = s.m, s.d, s.c
    centres = []
    for j, centre in enumerate(PADS):
        samples = []
        for i in range(c.sides):
            name = f"barrel{j+1}_{i:03d}"
            k = m.geom(name).dataid.item()
            start = m.mesh_vertadr[k]
            v = m.mesh_vert[start:start+m.mesh_vertnum[k]]
            g = d.geom(name)
            p = ((v @ g.xmat.reshape(3, 3).T+g.xpos)*1000-c.at) @ c.R
            keep = (abs(p[:, 2]-LAND) < 1.e-6) & (np.linalg.norm(p[:, :2]-centre, axis=1) < .8)
            if keep.sum() != 2:
                raise ValueError("A complete upper bore edge is required")
            samples.extend(p[keep, :2])
        centres.append(np.mean(samples, axis=0))
    return np.asarray(centres)


def compensate(s, plan):
    from throughhole.gauge import Plan, PADS, _pose_control
    # This is direct mesh measurement before actuation, not a camera estimate.
    xy = np.mean(measured_centres(s)-PADS, axis=0)
    movement = np.r_[xy, 0.]
    commands = plan.commands.copy()
    _pose_control(s, commands, plan.phases, movement, (0., 0., 0.))
    first = np.flatnonzero(plan.phases == "align")[0]
    np.testing.assert_array_equal(commands[:first], plan.commands[:first])
    return Plan(commands, plan.phases, None, plan.drift+movement), xy


def ablation(root, output):
    from throughhole.gauge import Config, Coupon, Plan
    from throughhole.gauge_meter import inspect
    meta, items = read(root)
    # Use the same two coupons as the integration check. This is a case
    # study, not an estimate of performance with a realistic position sensor.
    anchors = [0, 4]
    selected = [i for i in items if i["case"]["diameter"] == .95
                and i["case"]["mode"] == "common"
                and i["case"]["seed"] in anchors]
    if [(i["case"]["seed"], i["case"]["step"]) for i in selected] != [
            (seed, step) for step in (25., 12.5) for seed in anchors]:
        raise ValueError("Incomplete nominal anchors")
    with np.load(root / "plan.npz") as archive:
        plan = Plan(**archive)
    with output.open("x", encoding="utf-8", newline="") as out:
        print(json.dumps(dict(plan=meta["archive"], source=digest(__file__))), file=out)
        for item in selected:
            before = item["result"]
            s = Coupon(Config(step=item["case"]["step"]), before["offsets_mm"])
            if sha256(s.xml.encode()).hexdigest() != before["model_sha256"]:
                raise ValueError("Different physical model")
            program, xy = compensate(s, plan)
            r, _ = inspect(s, program, "nominal")
            record = dict(seed=item["case"]["seed"], step=item["case"]["step"],
                          correction_mm=xy.tolist(),
                          baseline=before["trace_sha256"], result=r)
            print(json.dumps(record, allow_nan=False, separators=(",", ":")), file=out, flush=True)
            print(record["seed"], record["step"], before["observed_fit"], r["observed_fit"],
                  r["design_fails"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    root, output = args.root.resolve(), args.output.resolve()
    with milli_sim.session():
        ablation(root, output)


if __name__ == "__main__":
    main()
