"""Standalone FFC fit study. No registration, controller feedback or benchmark changes.

Geometry inputs are millimetres and degrees. Dynamic parameters use SI units.
The optional fork slide acts on the gripper only. The connector stays fixed.
"""
from hashlib import sha256
from math import cos, radians, sqrt, tan

import mujoco as mj
import numpy as np

from .audit import Observer, grade
from .fixture import BASE, CABLE, CAM, ENV, FINGER, NEAR, TIP, TOOL
from .fixture import Fixture, Spec, body, inertia, mm, node
from .stage import axis, sequence, stage


# Hypothetical passive fork. No servo or target alignment uses the connector pose.
STIFFNESS = 750.0       # N/m
MASS = .004             # kg, fork plus upper jaw
DAMPING = 2 * .70 * sqrt(STIFFNESS * MASS)
STROKE_MM = .25         # each side
BLEND_X_MM = .37


def free_margin_mm(c):
    """Top-view rigid sweep to the nominal stop, disregarding contact response.

    The two tightest sections are the leading corners and the station where the
    tapered guide becomes parallel. The full strip spans both, and the lead-in
    opens faster than the cable slope. Positive margin predicts a free path.
    """
    theta = radians(c.yaw)
    if abs(tan(theta)) >= .122 / BLEND_X_MM or cos(theta) <= 0:
        raise ValueError("Yaw outside the lead-in construction")
    half = c.width / 2
    length = c.travel - BLEND_X_MM
    if not half*abs(np.sin(theta)) < length < c.reinforced*cos(theta) - half*abs(np.sin(theta)):
        raise ValueError("Strip must span the straight guide")
    front = abs(c.bias) + half*cos(theta)
    flank = abs(c.bias - length*tan(theta)) + half/cos(theta)
    return c.throat/2 - max(front, flank)


def _floating_stage(c):
    """Same actuator sequence and hardware as stage.stage plus one passive slide.

    Keep this independent of stage compilation. Verify hardware equivalence
    against the actual fixed rig at build time, not just the nominal drawing.
    """
    a = Fixture(c)
    a.connector(a.w)
    a.ribbon(a.w)
    fork = body(a.w, "fork", [c.root-c.grip, c.bias, c.lower])
    inertia(fork, .003, [0, 0, -.2], 3.2, 5.8, .41)
    axis(a, fork, "feed", [1, 0, 0], 3000., MASS, 2.1, [-5., 14.])
    axis(a, fork, "rise", [0, 0, 1], 80000., MASS, 5., [-2., 2.])
    node(fork, "joint", name="float_y", type="slide", axis=(0, 1, 0),
         stiffness=STIFFNESS, damping=DAMPING, limited="true",
         range=mm([-STROKE_MM, STROKE_MM]), solreflimit=(.00025, 1.))
    a.box(fork, "anvil", [-1.52, -2.9, -.405], [1.52, 2.9, 0], FINGER, ENV|CABLE|NEAR|TOOL, .82)
    upper = body(fork, "pincer", [0, 0, c.open_gap])
    inertia(upper, .001, [0, 0, .2], 3.1, 5.8, .4)
    axis(a, upper, "squeeze", [0, 0, 1], 6500., .001, 1.8, [-.45, 2.])
    a.box(upper, "presser", [-1.51, -2.9, 0], [1.51, 2.9, .4], FINGER, ENV|CABLE|NEAR|TOOL, .82)
    rod = body(a.w, "spudger", [-1.74, 0, .482])
    inertia(rod, .00081, [0, 0, 0], .40, 5.55, .40)
    axis(a, rod, "px", [1, 0, 0], 8500., .00081, 3., [-4., 6.])
    axis(a, rod, "pz", [0, 0, 1], 8500., .00081, 3., [-.19, 6.])
    a.geom(rod, "edge", "capsule", TOOL, BASE|CAM|TIP|CABLE|NEAR|FINGER, .24,
           fromto=mm([0, -2.53, 0, 0, 2.53, 0]), size=mm([.194]))
    return a.compile()


def build(c, floating):
    fixed = stage(c)
    if not floating:
        return fixed
    m = _floating_stage(c)
    if (m.nv != fixed.nv + 1 or m.nu != fixed.nu or m.nu != 5 or m.neq
            or m.opt.timestep != fixed.opt.timestep):
        raise ValueError("Not a single passive fork slide")
    for field in ("body_mass", "body_inertia", "body_pos", "body_quat", "body_ipos",
                  "geom_size", "geom_type", "geom_pos", "geom_quat", "geom_bodyid",
                  "geom_friction", "geom_contype", "geom_conaffinity", "geom_solref",
                  "geom_solimp", "mesh_vert", "actuator_ctrlrange", "actuator_forcerange",
                  "actuator_gainprm", "actuator_biasprm"):
        if not np.array_equal(getattr(m, field), getattr(fixed, field)):
            raise ValueError(f"Unmatched fixtures: {field}")
    for i in range(m.nu):
        def driven(model):
            return model.joint(int(model.actuator_trnid[i, 0])).name
        if driven(m) != driven(fixed) or driven(m) == "float_y":
            raise ValueError("Actuator assignment differs")
    return m


def check_fit(c, m, d):
    """Verify as-compiled side clearance, strip location and guide taper."""
    if not np.isclose(m.geom("tab").size[1]*2000, c.width, atol=1e-9, rtol=0):
        raise ValueError("Compiled tip width differs")
    tip = d.body("ribbon")
    if not np.allclose(tip.xpos * 1000, [c.root, c.bias, c.z], rtol=0, atol=1e-8):
        raise ValueError("Initial tip offset differs")
    if not np.isclose(np.arctan2(tip.xmat[3], tip.xmat[0]), radians(c.yaw), atol=1e-9, rtol=0):
        raise ValueError("Initial yaw differs")
    for side in (0, 1):
        name = f"guide{side}"
        mesh = m.geom(name).dataid[0]
        ix = m.mesh_vertadr[mesh]
        v = m.mesh_vert[ix:ix+m.mesh_vertnum[mesh]]
        pose = d.geom(name)
        points = (v @ pose.xmat.reshape(3, 3).T + pose.xpos)*1000
        for x, half in ((0., c.throat/2+.122), (BLEND_X_MM, c.throat/2), (c.travel, c.throat/2)):
            mask = np.isclose(points[:, 0], x, rtol=0, atol=1.e-6)
            yz = points[mask, 1:] * np.array([2*side-1, 1])
            face = yz[np.isclose(yz[:, 0], half, rtol=0, atol=1.e-6)]
            if (len(face) != 2 or yz[:, 0].min() < half - 1.e-6
                    or not np.allclose(sorted(face[:, 1]), [.535, .852], rtol=0, atol=1.e-6)):
                raise ValueError("Compiled guide differs from rigid envelope")


def run(c: Spec, floating=False, **motion):
    """Simulate one stage trial. Keep the existing all-integrator-step decision."""
    m = build(c, floating)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    check_fit(c, m, d)
    observer = Observer(m, c)
    plan = list(sequence(c, **motion))
    u = np.array([command for _, command, _ in plan], dtype="<f8")
    if (not np.isfinite(u).all() or np.any(u < m.actuator_ctrlrange[:, 0])
            or np.any(u > m.actuator_ctrlrange[:, 1])):
        raise ValueError("Invalid stage controls")
    history = np.zeros((sum(n for _, _, n in plan), 52))
    guides = {m.geom(f"guide{i}").id for i in (0, 1)}
    force = np.zeros(6)
    guide_samples = []
    stroke = []
    j = 0
    for phase, command, n in plan:
        d.ctrl[:] = command
        observer.advance(d, history[j:j+n])
        j += n
        if floating:
            stroke.append(float(d.joint("float_y").qpos[0]*1e6))
        # The legacy observer groups several base surfaces into guide_N.
        # Isolate true side-rail contacts at control ticks for diagnosis.
        if phase not in ("insert", "rest"):
            continue
        normal = 0.
        for idx, contact in enumerate(d.contact):
            left, right = contact.geom
            if left in guides:
                other = right
            elif right in guides:
                other = left
            else:
                continue
            if contact.efc_address >= 0 and m.geom_contype[other] & CABLE:
                mj.mj_contactForce(m, d, idx, force)
                normal += force[0]
        guide_samples.append(normal)
    if d.warning.number.any() or not all(np.isfinite(a).all() for a in
            (history, stroke, guide_samples, d.qpos, d.qvel)):
        raise RuntimeError("Invalid integration or solver warning")

    g = grade(observer, history)
    terminal = history[-round(.1/m.opt.timestep):]
    # Largest of both leading-corner errors throughout the final 100 ms.
    w, x, y, z = terminal[:, 4:8].T
    err = abs(terminal[:, 1]*1000 - c.travel) + c.width*abs(x*y - w*z)
    return dict(
        command_sha256=sha256(u.tobytes()).hexdigest(),
        trace_sha256=sha256(memoryview(history)).hexdigest(),
        steps=j, strict=g["passed"], failed=g["failed"],
        free_margin_um=1000*free_margin_mm(c), corner_error_um=float(max(err)*1000),
        end_depth_mm=float(g["depth_mm"]), lateral_um=float(g["lateral_mm"]*1000),
        contacts=g["contacts"], loaded_ms=float(g["loaded_ms"]), peak_um=float(g["peak_um"]),
        crowns_um=float(g["crowns_um"]), iterations=int(g["iterations"]),
        stop_N=float(g["stop_N"]), backslide_um=float(g["backslide_mm"]*1000),
        angle_deg=float(g["angle_deg"]), pitch_deg=float(g["parallel_deg"]),
        wrong_N=float(g["wrong_N"]), substrate_N=float(g["substrate_N"]),
        closed_deg=float(g["closed_deg"]), cam_min_N=float(g["cam_min_N"]),
        guide_sample_peak_N=float(max(guide_samples)),
        fork_sample_peak_um=max(map(abs, stroke), default=0.),
    )
