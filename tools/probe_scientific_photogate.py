"""S28 pendulum inertia, free oscillation and optional recorded-command photogate probe."""

import argparse
import json
import math
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.integrate import solve_ivp

from engine.milli_scientific.workcells.cli import existing
from engine.milli_scientific.workcells.expanded import pendulum
from engine.milli_scientific.workcells.grading import Evidence, blocks, load
from engine.milli_scientific.workcells.verification import digest, verify_pack
from milli_sim import environment
from tools.check_scientific_campaign import protocol, read, require

# Independent nominal drawing. Lengths in mm, mass in g, angles in degrees.
R, HALF, BEVEL, SIDES = 12.5, 14.0, 0.32, 96
DT, GRAVITY, DRAG = 0.0005, 9.81, 0.000091
CASES = [(108, 325, a) for a in (5, 10, 15)] + [(36, 317, 10), (18, 325, 10), (14, 332, 10)]


def tensor(grams):
    """Integrate a uniform bevelled regular prism analytically by slices (kg m²)."""
    # Area is proportional to radius². A regular n-gon's mean x² is
    # r² (2 + cos(2 pi / n)) / 12. All integrands have degree <= 4 within
    # each zone, so a three-point Gauss rule integrates them exactly.
    x, w = np.polynomial.legendre.leggauss(3)
    core = HALF - BEVEL
    area = polar = axial = 0.0
    for start, width in [(0, core), (core, BEVEL)]:
        z = start + (x + 1) * width / 2
        r = R - np.maximum(z - core, 0)
        weight = width * w * r**2
        area += weight.sum()
        polar += weight @ (r**2)
        axial += weight @ (z**2)
    xx = polar / area * (2 + math.cos(2 * math.pi / SIDES)) / 12
    zz = axial / area
    return grams * 1e-9 * np.array([xx + zz, xx + zz, 2 * xx])


def period(times):
    """Average two full periods, keeping direction fixed within each pair."""
    t = np.asarray(times, float)
    require(len(t) >= 4 and np.all(np.diff(t[:4]) > 0), "need four successive crossings")
    return float((t[2] - t[0] + t[3] - t[1]) / 2)


def reference(grams, length, angle, speed=0.0):
    mass, arm = grams / 1000, length / 1000
    inertia = tensor(grams)[0] + mass * arm**2

    def rhs(t, state):
        a, v = state
        return v, -(DRAG * v + mass * GRAVITY * arm * math.sin(a)) / inertia

    solution = solve_ivp(
        rhs,
        (0, 2.5),
        np.deg2rad([angle, speed]),
        method="DOP853",
        rtol=1e-12,
        atol=1e-13,
        max_step=0.02,
        events=lambda t, y: y[0],
    )
    require(solution.success, "nonlinear reference integration")
    return period(solution.t_events[0])


def interpolated(angle):
    a = np.asarray(angle)
    i = np.flatnonzero(np.diff(np.signbit(a)))
    return period((i + a[i] / (a[i] - a[i + 1])) * DT)


def free_swing(grams, length, angle):
    """Compile just the actual oscillator. No robot, gate, contacts or external forces."""
    root = ET.Element("mujoco")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", integrator="implicitfast", timestep=str(DT))
    asset = ET.SubElement(root, "asset")
    for name in ("paper", "brass", "bright", "ivory"):
        ET.SubElement(asset, "material", name="lab-" + name)
    scene = pendulum.Instrument(grams=grams, length=length)
    pendulum.pendulum(ET.SubElement(root, "worldbody"), root, length, scene.m, scene.finish)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    b = m.body("oscillator")
    require(np.isclose(b.mass[0], grams / 1000, rtol=1e-10, atol=0), "bob mass")
    require(np.allclose(b.ipos, [0, 0, -length / 1000], rtol=0, atol=1e-10), "bob centre")
    require(m.nv == 1 and m.dof_damping[0] == DRAG and not m.dof_armature[0], "hinge")
    axes = np.empty(9)
    mj.mju_quat2Mat(axes, b.iquat)
    axes = axes.reshape(3, 3)
    inertia = (axes * b.inertia) @ axes.T
    expected = np.diag(tensor(grams))
    d = mj.MjData(m)
    d.qpos[0] = math.radians(angle)
    q = [d.qpos[0]]
    for _ in range(round(2.5 / DT)):
        mj.mj_step(m, d)
        q.append(d.qpos[0])
    exact = reference(grams, length, angle)
    simulated = interpolated(q)
    return {
        "mass_g": grams,
        "length_mm": length,
        "release_deg": angle,
        "reference_kg_m2": expected.diagonal().tolist(),
        "compiled_kg_m2": inertia.diagonal().tolist(),
        "max_relative_error": float(abs(inertia - expected).max() / expected.diagonal().min()),
        "reference_ms": 1000 * exact,
        "simulated_ms": 1000 * simulated,
        "error_us": (simulated - exact) * 1e6,
    }


def blocked(theta_deg, lens_mm):
    """Central x ray transformed into the bob frame, independent of mj_ray."""
    theta = np.deg2rad(theta_deg)
    arm = 416.0 - np.asarray(lens_mm)
    y, z = arm * np.sin(theta), 325.0 - arm * np.cos(theta)
    radius = R - np.maximum(abs(z) - (HALF - BEVEL), 0)
    # The y axis bisects a facet. The radial extent is the apothem.
    return (abs(z) <= HALF) & (abs(y) <= radius * math.cos(math.pi / SIDES))


def timing(trace, display):
    v = Evidence(trace, {**pendulum.Instrument.fields, "force/bob": "N"})
    contacts = np.flatnonzero(v["force/bob"][: v.N] > 1e-6)
    require(len(contacts), "missing grasp or release")
    release = int(contacts[-1])
    start = release + 1
    require(not v["spurious"][start:].any(), "foreign photogate occluder")
    # At sample k, the ray uses the pose at k*dt. The integrator has already
    # written theta[k] at (k+1)*dt. The final guard has no duration.
    theta = v["theta"][release : v.N]
    z = v["z"][start : v.N + 1]
    gate = v["beam"][start:] > 0.5
    require(len(display) * 40 == v.N, "display rate")
    ticks = np.arange(40, v.N + 1, 40)
    public = np.asarray(display)[ticks >= start]
    ticks = ticks[ticks >= start]
    edges = blocks(public)
    spans = blocks(gate)
    require(len(spans) >= 4 and 0 < spans[0][0] and spans[3][1] < len(gate), "incomplete passes")
    exact = reference(108, 325, theta[0], v["omega"][release])
    measured = interpolated(theta)
    return {
        "reference_ms": exact * 1000,
        "interpolated_ms": measured * 1000,
        "error_us": (measured - exact) * 1e6,
        "release_step": start,
        "beam_checks": len(gate),
        "shifted_beam_mismatches": int(np.count_nonzero(blocked(theta[1:], z[:-1]) != gate[:-1])),
        "max_offset_error_mm": float(
            np.max(abs(v["passage"][start:] - 325 * np.sin(np.deg2rad(theta))))
        ),
        "beam_mismatches": int(np.count_nonzero(blocked(theta, z) != gate)),
        "passes": [[a + start, b + start] for a, b in spans],
        "leading_edge_ms": period([a for a, b in spans]) * DT * 1000,
        "public_checks": len(public),
        "public_mismatches": int(np.count_nonzero(public != gate[ticks - start])),
        "public_passes_ticks": [
            [int(ticks[a] // 40), int(ticks[a] // 40 + b - a)] for a, b in edges
        ],
        "public_leading_edge_ms": period([a for a, b in edges]) * 20,
    }


def source(path, backend):
    ep = verify_pack(path)
    protocol(
        "S28",
        ep,
        read(path / "engineering.json"),
        backend=backend,
        seed=0,
        samples=12,
        profile="reference",
    )
    require(
        ep["identity"]["layout"]["assembly"] == {"length_mm": 325.0, "mass_g": 108.0, "gate": -7.5},
        "S28 setup",
    )
    return ep


def replay(native, cycles, keep):
    old = source(native, "mujoco")
    paired = source(cycles, "cycles")
    for name in ("action_hash", "state_hash", "identity"):
        require(old[name] == paired[name], f"source pair differs in {name}")
    with np.load(native / "episode.npz", allow_pickle=False) as data:
        actions = data["actions"]
    require(digest(actions) == old["action_hash"], "source commands")
    with (
        TemporaryDirectory() as tmp,
        environment(
            task_id="S28", command="joint", observation="proprio", hz=50, out=keep or tmp
        ) as (_, env),
        redirect_stdout(StringIO()),
    ):
        env.reset(seed=0)
        display = []
        for u in actions:
            env.step(u)
            display.append(env.instrument()["display"]["interrupted"])
        report = env.finish()
        audit = existing(env.path)
        require(
            audit["recording"]["status"] == "verified" and audit["evaluation"] == report["score"],
            "replay audit",
        )
        require(audit["action"] == old["action_hash"], "changed commands")
        same_model = audit["model"] == old["identity"]["compiled"]
        same_states = audit["positions"] == old["state_hash"]
        require(not same_model or same_states, "unexpected state change on original model")
        return {
            "source_model": old["identity"]["compiled"],
            "source_states": old["state_hash"],
            "model": audit["model"],
            "same_model": same_model,
            "same_states": same_states,
            "actions": audit["action"],
            "states": audit["positions"],
            "steps": report["ticks"],
            "strict": report["strict"],
            "score": report["score"],
            "timing": timing(load(env.path / "measure.npz"), display),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, help="Seed-0 native S28 episode")
    parser.add_argument("--cycles", type=Path, help="Matching 12 spp reference Cycles S28 episode")
    parser.add_argument("--keep", type=Path, help="New directory for the replay")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if bool(args.native) != bool(args.cycles) or (args.keep and not args.native):
        parser.error("use --native and --cycles together for replay")
    if args.out and args.out.exists():
        raise FileExistsError(args.out)
    results = {"free": [free_swing(*case) for case in CASES]}
    if args.native:
        if args.keep:
            args.keep.mkdir(parents=True)
        results["replay"] = replay(
            args.native.resolve(), args.cycles.resolve(), args.keep.resolve() if args.keep else None
        )
    report = json.dumps(results, indent=2, allow_nan=False)
    if args.out:
        with args.out.open("x") as file:
            print(report, file=file)
    else:
        print(report)


if __name__ == "__main__":
    main()
