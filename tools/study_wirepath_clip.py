"""K3 pull-out coupon for B03, using the station's unmodified clip builder.

The three collinear jacket sections are backed by a straight gauge. The
passive transverse slide permits centring. This is not a flexible cable grade.
"""
import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

import milli_sim


FIELDS = ("ms", "z_mm", "y_mm", "drive_N", "lip_down_N", "support_N", "left_rad",
          "right_rad", "max_overlap_um", "max_normal_N", "iterations")
VARIANTS = ("nominal", "slim", "heavy", "loose", "broken3", "weak", "firm")
RELEASE = 160
PULL = 220
END = 410
FINISH = 440


def build(seed, variant, step):
    from wirepath.cell import Kit, CORD, FIXTURE, LIVE, configure, create
    from wirepath.station import design

    class Gauge(Kit):
        def __init__(self, c):
            self.c = c
            self.root = ET.Element("mujoco", model="B03 clip gauge")
            create(self.root, "compiler", angle="radian")
            configure(c, self.root)
            self.assets = create(self.root, "asset")
            self.w = create(self.root, "worldbody")
            self.body = self.frame(self.w, "cell", [0., 0., 0.])
            self.clips()
            x, _, z = c.gates[2]
            jig = self.frame(self.w, "gauge", [x, c.row, z+7.])
            create(jig, "joint", type="slide", name="across", axis="0 1 0",
                   stiffness=150., damping=1.25)
            create(jig, "joint", type="slide", name="stroke", axis="0 0 1")
            mass = .003 + .003*c.h*c.kg_per_m
            create(jig, "inertial", pos="0 0 0", mass=mass, diaginertia=[2e-8, 2e-7, 2e-7])
            for j in range(3):
                self.round(jig, f"line{j}", c.r, [(j-1.5)*c.h, 0., 0.],
                           [(j-.5)*c.h, 0., 0.], CORD, FIXTURE | LIVE, c.jacket)

    c = replace(design(seed, "jitter", "full", variant), step=step)
    xml = ET.tostring(Gauge(c).root, encoding="unicode")
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    if d.ncon or m.neq or m.nv != 8:
        raise ValueError("Invalid gauge initial state")
    if c.broken == 2:
        gap = None
    else:
        gap = 1000.*(d.geom("ear20nib").xpos[1] - d.geom("ear21nib").xpos[1]
                     - m.geom("ear20nib").size[0] - m.geom("ear21nib").size[0])
        np.testing.assert_allclose(gap, c.throat, atol=1.e-8, rtol=0.)
    return m, d, c, dict(seed=seed, variant=variant, step_us=step, mujoco=mj.__version__,
                         model=sha256(xml.encode()).hexdigest(), offset_mm=c.shift[2],
                         wire_mm=2000*m.geom("line1").size[0], gap_mm=gap)


def drive(ms, position, velocity):
    # Position in m relative to the starting point. No axial force during dwell.
    if RELEASE <= ms < PULL:
        return 0.
    if ms < RELEASE:
        f = ms/RELEASE
    else:
        f = max(0., (END-ms)/(END-PULL))
    target = -.007*f**3*(10.+f*(-15.+6.*f))
    return 1800.*(target-position) - 4.8*velocity


def trial(seed, variant, step):
    from wirepath.cell import CORD, LIPS, SADDLE

    m, d, c, meta = build(seed, variant, step)
    stroke = m.joint("stroke").dofadr[0]
    body = m.body("gauge").id
    first = m.joint("ear20").qposadr[0]
    trace = np.empty((round(FINISH*1000/step), len(FIELDS)))
    wrench = np.empty(6)
    cats = m.geom_contype
    for i in range(len(trace)):
        ms = i*step*.001
        applied = drive(ms, d.qpos[stroke], d.qvel[stroke])
        d.qfrc_applied[stroke] = applied
        a, b = d.qpos[first:first+2]
        mj.mj_step(m, d)
        # xpos and constraint loads refer to the same pre-integration instant.
        lip = support = overlap = peak = 0.
        for j, contact in enumerate(d.contact):
            g, h = cats[contact.geom]
            if CORD not in (g, h):
                raise ValueError("Unexpected contact outside gauge")
            mj.mj_contactForce(m, d, j, wrench)
            fz = contact.frame[2::3] @ wrench[:3]
            other, axial = (h, -fz) if g == CORD else (g, fz)
            if other & LIPS:
                lip -= axial
            elif other == SADDLE:
                support += axial
            else:
                raise ValueError("Unexpected gauge contact")
            overlap = max(overlap, -1e6*contact.dist)
            peak = max(peak, wrench[0])
        trace[i] = (ms, d.xpos[body, 2]*1000-c.origin[2], d.xpos[body, 1]*1000-c.gates[2, 1],
                    applied, lip, support, a, b, overlap, peak, d.solver_niter.max())
    if d.warning.number.any() or not np.isfinite(trace).all() or not np.isfinite(d.qpos).all():
        raise ArithmeticError("Invalid dynamics")
    return meta, trace


def summary(meta, trace):
    t = dict(zip(FIELDS, trace.T))
    ms = t["ms"]
    free = (ms >= PULL-10.) & (ms < PULL)
    end = ms >= FINISH-10.
    press = ms < RELEASE
    pull = (ms >= PULL) & (ms < END)
    down = t["lip_down_N"]
    k = np.flatnonzero(pull)[np.argmax(down[pull])]
    angle = np.maximum(abs(t["left_rad"]), abs(t["right_rad"]))
    if np.any(t["drive_N"][(ms >= RELEASE) & (ms < PULL)]):
        raise ValueError("Axial force during recovery")
    return dict(**meta, ticks=len(ms), trace=sha256(trace.data).hexdigest(),
                press_lip_up_N=-down[press].min(), pull_lip_down_N=down[k],
                pull_peak_z_mm=t["z_mm"][k], pull_drive_N=t["drive_N"][k],
                seated_z_mm=t["z_mm"][free].mean(), seated_y_mm=t["y_mm"][free].mean(),
                seated_support_N=t["support_N"][free].mean(),
                press_angle_deg=np.degrees(angle[press].max()),
                recovery_angle_deg=np.degrees(angle[free].max()),
                end_angle_deg=np.degrees(angle[end].max()), end_height_mm=t["z_mm"][end].min(),
                peak_overlap_um=t["max_overlap_um"].max(), peak_contact_N=t["max_normal_N"].max(),
                iterations=t["iterations"].max())


def verify(out):
    seen = set()
    for line in (out/"results.jsonl").read_text().splitlines():
        record = json.loads(line)
        step, variant, seed = (record[k] for k in ("step_us", "variant", "seed"))
        _, _, _, meta = build(seed, variant, step)
        key = f"{seed}-{variant}-{step:g}"
        with np.load(out/f"{key}.npz") as z:
            trace = z["trace"]
            if key in seen or tuple(z["columns"]) != FIELDS:
                raise ValueError(key)
        seen.add(key)
        if trace.shape != (round(FINISH*1000/step), len(FIELDS)) or not np.isfinite(trace).all():
            raise ValueError("Incomplete gauge history")
        np.testing.assert_allclose(trace[:, 0], np.arange(len(trace))*step*.001, atol=1e-10, rtol=0.)
        if summary(meta, trace) != record:
            raise ValueError(f"Gauge result mismatch {key}")
    if not seen or seen != {p.stem for p in out.glob("*.npz")}:
        raise ValueError("Incomplete gauge archive")
    print("Verified", len(seen), "gauge traces")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--seeds", type=int, nargs="+", default=[11047])
    p.add_argument("--variants", choices=VARIANTS, nargs="+", default=list(VARIANTS))
    p.add_argument("--steps", type=float, choices=[50., 25., 12.5], nargs="+", default=[25., 12.5])
    p.add_argument("--verify", action="store_true")
    args = p.parse_args()
    out = args.out.resolve()
    with milli_sim.session():
        if args.verify:
            return verify(out)
        out.mkdir(parents=True, exist_ok=False)
        with (out/"results.jsonl").open("x") as stream:
            for seed in args.seeds:
                for variant in args.variants:
                    for step in args.steps:
                        key = f"{seed}-{variant}-{step:g}"
                        meta, data = trial(seed, variant, step)
                        result = summary(meta, data)
                        with (out/f"{key}.npz").open("xb") as f:
                            np.savez_compressed(f, trace=data, columns=FIELDS)
                        print(json.dumps(result, allow_nan=False), file=stream, flush=True)
                        print(key, result["pull_lip_down_N"], result["peak_overlap_um"], flush=True)


if __name__ == "__main__":
    main()
