"""B03 proof pull with paired upstream and last-clip stiffness changes.

The two stock runs are read-only inputs. Two new full AC-One integrations fill
the off-diagonal cells of the matched 2 x 2 experiment. No rendering or
modification of registered tasks.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

import milli_sim
from .study_wirepath import analyze, pull_events


# Zero-based clip indices in the simulator.
FIRM = {"nominal": (), "firm": (0, 1, 2), "k3": (2,), "k12": (0, 1)}


def digest(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def joints(scope):
    return {f"ear{j}{side}" for j in FIRM[scope] for side in (0, 1)}


def check_model(nominal, rig, scope, stiff):
    """Require all XML attributes except the selected joint springs to match."""
    changed = joints(scope)
    root = ET.fromstring(rig.xml)
    for name in changed:
        node = root.find(f".//joint[@name='{name}']")
        if node is None or float(node.get("stiffness")) != stiff:
            raise ValueError(f"Missing intervention at {name}")
        node.set("stiffness", str(nominal.c.hinge))
    if ET.tostring(root) != ET.tostring(ET.fromstring(nominal.xml)):
        raise ValueError("Non-spring model difference")
    delta = np.flatnonzero(rig.m.jnt_stiffness != nominal.m.jnt_stiffness)
    if {rig.m.joint(int(i)).name for i in delta} != changed:
        raise ValueError("Wrong compiled joints")
    np.testing.assert_array_equal(rig.m.jnt_stiffness[delta], np.full(len(delta), stiff))
    for field in ("qpos", "qvel", "ctrl"):
        np.testing.assert_array_equal(getattr(nominal.d, field), getattr(rig.d, field))


def model(seed, scope):
    from wirepath.cell import Arms, Kit, Rig
    from wirepath.station import design

    class Mixed(Rig):
        def __init__(self, kit):
            self.c, self.xml = kit.c, kit.xml
            Arms.__init__(self, kit.m)
            self.names = [self.m.geom(i).name for i in range(self.m.ngeom)]
            self.reset()

    c = design(seed, "jitter", "full", "nominal")
    firm = design(seed, "jitter", "full", "firm")
    nominal = Rig(c)
    if scope in ("nominal", "firm"):
        x = nominal if scope == "nominal" else Rig(firm)
    else:
        kit = Kit(c)
        for name in joints(scope):
            kit.root.find(f".//joint[@name='{name}']").set("stiffness", str(firm.hinge))
        x = Mixed(kit.compile())
    check_model(nominal, x, scope, firm.hinge)
    return x


def program(a, b):
    controls, phases = None, None
    for path, key in ((a, "nominal"), (b, "firm")):
        meta = json.loads((path/"result.json").read_text())
        source = path/"commands.npz"
        if (meta["variant"] != key or meta["precision"] != "full"
                or meta["commands_sha256"] != digest(source)):
            raise ValueError("Expected matching stock B03 archives")
        with np.load(source, allow_pickle=False) as data:
            u, p = data["controls"], data["phases"]
        if controls is None:
            controls, phases, seed = u, p, meta["seed"]
        if (not np.array_equal(controls, u) or not np.array_equal(phases, p)
                or meta["seed"] != seed or sha256(u.data).hexdigest() != meta["control_sha256"]):
            raise ValueError("Different controls, phases or layout")
    if (controls.shape != (len(phases), 16) or not np.isfinite(controls).all()
            or not np.array_equal(controls[:, [6, 14]], controls[:, [7, 15]])):
        raise ValueError("Invalid AC-One inputs")
    return seed, controls, phases


def longest(mask):
    """Number of consecutive samples, including a final open interval."""
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(np.int8)))
    return int(np.diff(edges.reshape(-1, 2), axis=1).max(initial=0))


def aperture(m, angles):
    """Centre heights and lateral opening from the compiled cylindrical nib surfaces."""
    bounds, heights = [], []
    for side in (0, 1):
        code = f"ear2{side}"
        g, j, body = m.geom(code+"nib"), m.joint(code), m.body(code)
        if (g.type.item() != mj.mjtGeom.mjGEOM_CAPSULE or j.axis[0] != 2*side-1
                or np.any(j.pos) or not np.array_equal(body.quat, [1, 0, 0, 0])):
            raise ValueError("Changed K3 obstacle or hinge frame")
        a = angles[:, side]*j.axis[0]
        y = body.pos[1] + g.pos[1]*np.cos(a) - g.pos[2]*np.sin(a)
        z = body.pos[2] + g.pos[1]*np.sin(a) + g.pos[2]*np.cos(a)
        bounds.append(y + (2*side-1)*g.size[0])
        heights.append(z)
    return (bounds[0]-bounds[1])*1000, np.column_stack(heights)*1000


def sustained(r, c):
    """Independent challenge and downward contact masks on the draw interval."""
    all_pads = np.minimum(r[:, 89], r[:, 90]) > .011
    free = np.maximum(r[:, 91], r[:, 92]) < 1.e-6
    lifted = (r[:, 9]*1000-c.origin[2] >= 12.) & (r[:, 95] < 1.e-6)
    pose = (r[:, 7]*1000 > c.gates[2, 0]+54.) & (r[:, 14] < .0025)
    # Reconstruct total K3 load from the two independently stored ear channels.
    load = -r[:, 124]-r[:, 125]
    np.testing.assert_allclose(load, -r[:, 70], atol=1.e-12, rtol=0.)
    return all_pads & free & lifted & pose, load


def profile(x, r, phases, grade):
    from wirepath.grade import passage
    c = x.c
    dwell = round(.001/c.dt)
    seat = int(np.flatnonzero(phases == "seat3")[0])*dwell
    # Exclude free hinge angles, which can depend on gravity even before
    # contact. The first 24 columns include wire strain, plug and tool poses.
    prefix = sha256(np.ascontiguousarray(r[:seat, :24]).data).hexdigest()
    engaged = np.flatnonzero(r[:, 67:69].sum(axis=1) > 0.)
    start = int(np.flatnonzero(phases == "draw")[0])*dwell
    end = int(np.flatnonzero(phases == "replace")[0])*dwell
    q = r[start:end]
    challenge, down = sustained(q, c)
    _, housed, caught, clearance, nib, *_ = passage(x.m, c, q, 2)
    inside = housed.copy()
    for j in (0, 1):
        inside &= passage(x.m, c, q, j)[1]
    measured, heights = aperture(x.m, q[:, 28:30])
    np.testing.assert_allclose(measured, clearance, atol=1.e-10, rtol=0.)
    np.testing.assert_allclose(heights, nib, atol=1.e-10, rtol=0.)
    threshold = c.diameter-.083
    width = round(.085/c.dt)
    duration = longest(challenge & inside & (down > .020))
    if (duration >= width) != grade["checks"]["loaded_clip"]:
        raise ValueError("Pull-local sustained contact disagrees with full proof")
    events = pull_events(x, r, phases)
    first = np.flatnonzero(~caught)
    loss = None
    if len(first) and events["pre_pull_caught"]:
        i = int(first[0])
        loss = dict(throat_mm=float(measured[i]), margin_mm=float(threshold-measured[i]),
                    centre_z_mm=float(q[i, 62]*1000), inside_k3=bool(housed[i]),
                    down_N=float(down[i]))

    def clock(mask, index=0):
        where = np.flatnonzero(mask)
        return round((start+int(where[index]))*c.dt, 8) if len(where) else None

    z = q[:, 62]*1000
    ear_contact = q[:, 67:69].sum(axis=1) > 0.
    timeline = dict(centre_ceiling_s=clock(z >= c.gates[2, 2]+.91),
                    throat_limit_s=clock(measured >= threshold),
                    throat_wire_diameter_s=clock(measured >= c.diameter),
                    centre_above_nibs_s=clock(z > heights.max(axis=1)),
                    last_ear_load_s=clock(ear_contact, -1),
                    unloaded_challenge_ms=longest(challenge & ~ear_contact)*c.dt*1000)
    proof = grade["probe"]
    if proof is None:
        raise ValueError("Missing 85 ms pull in this comparison")
    j = round(proof["start_s"]/c.dt)-start
    stop = j+width
    if j < 0 or stop > len(q) or not challenge[j:stop].all():
        raise ValueError("Invalid recorded challenge interval")
    np.testing.assert_allclose(down[j:stop].min(), proof["min_N"], rtol=0., atol=1.e-12)
    return dict(pre_seat3_steps=seat, pre_seat3_sha256=prefix,
                first_k3_load_s=round(int(engaged[0])*c.dt, 8) if len(engaged) else None,
                pull=events, onset=loss, timeline=timeline, longest_test_ms=longest(challenge)*c.dt*1000,
                longest_loaded_ms=duration*c.dt*1000, probe=proof,
                max_throat_mm=float(measured.max()), min_margin_mm=float(threshold-measured.max()),
                end_k3_z_mm=grade["clips"][2]["end_z_mm"],
                spring_Nm_rad=[float(x.m.jnt_stiffness[x.m.joint(f"ear{j}0").id]) for j in range(3)],
                peak_contact_N=grade["peak_contact_N"], peak_jaw_N=grade["peak_jaw_N"],
                min_radius_mm=grade["min_radius_mm"], peak_overlap_um=grade["max_overlap_um"],
                passed=grade["passed"], failed=grade["failed"])


def execute(x, u, phases, dest):
    from wirepath.meter import Monitor, save_observer, stop
    meter = Monitor(x)
    n = round(.001/x.c.dt)
    history = np.empty((n*len(u), meter.width))
    for i, cmd in enumerate(u):
        x.d.ctrl[:] = cmd
        block = history[n*i:n*(i+1)]
        meter.advance(x.d, block)
        fault = stop(block)
        if fault or x.d.warning.number.any():
            raise ArithmeticError(f"Stopped at command {i+1}: {fault}")
        if not (i+1) % 500:
            print(dest.name, i+1, phases[i], flush=True)
    if x.d.qfrc_applied.any() or x.d.xfrc_applied.any():
        raise ArithmeticError("Uncleared external loads")
    record = dict(model_sha256=sha256(x.xml.encode()).hexdigest(),
                  witness_sha256=sha256(history.data).hexdigest(),
                  control_sha256=sha256(u.data).hexdigest(), phases_sha256=sha256(phases.tobytes()).hexdigest(),
                  rate=meter.summary(), ticks=len(history), version=mj.__version__)
    with TemporaryDirectory(dir=dest.parent) as tmp:
        payload = Path(tmp)/"payload"
        payload.mkdir()
        save_observer(payload/"witness.npz", history)
        write(payload/"result.json", record)
        payload.rename(dest)


def inspect(x, root, phases, stock, stamp):
    from wirepath.meter import read_observer, stop
    meta = json.loads((root/"result.json").read_text())
    if meta["control_sha256"] != stamp["control_sha256"] or (
            not stock and meta["phases_sha256"] != stamp["phases_sha256"]):
        raise ValueError("Wrong program for saved history")
    if meta["version"] != mj.__version__ or sha256(x.xml.encode()).hexdigest() != meta["model_sha256"]:
        raise ValueError("Model or runtime mismatch")
    r = read_observer(root/"witness.npz")
    if (len(r) != meta["ticks"] or len(r) != len(phases)*round(.001/x.c.dt)
            or sha256(r.data).hexdigest() != meta["witness_sha256"] or stop(r)):
        raise ValueError("Invalid physical history")
    analysis = analyze(x, r, phases, meta["rate"])
    if stock and (meta["fault"] or meta["planned_ticks"] != len(r)
                  or json.loads(json.dumps(analysis, allow_nan=False)) != meta["analysis"]):
        raise ValueError("Original study grade or phase observations changed")
    return dict(model_sha256=meta["model_sha256"], witness_sha256=meta["witness_sha256"],
                ticks=len(r), **profile(x, r, phases, analysis["grade"]))


def write(path, record):
    with path.open("x", encoding="utf-8") as f:
        print(json.dumps(record, allow_nan=False, indent=2), file=f)


def study(a, b, out, mode):
    from runtime_paths import native_name
    seed, u, phases = program(a, b)
    sources = ["wirepath/"+s for s in ("cell.py", "layout.py", "grade.py", "strand.py", "station.py",
                                        "meter.py", "monitor.cpp", "elastic.hpp")]
    sources.extend(("metrology/acone.h", "experiments/wirepath/"+native_name("monitor")))
    stamp = dict(seed=seed, commands=len(u), control_sha256=sha256(u.data).hexdigest(),
                 phases_sha256=sha256(phases.tobytes()).hexdigest(), version=mj.__version__,
                 source=digest(__file__), reference_tool=digest(Path(__file__).with_name("study_wirepath.py")),
                 originals=[digest(root/"result.json") for root in (a, b)],
                 sources={s: digest(s) for s in sources})
    if mode == "run":
        out.mkdir(parents=True, exist_ok=False)
        write(out/"plan.json", stamp)
    elif json.loads((out/"plan.json").read_text()) != stamp:
        raise ValueError("Commands, records or software changed")
    cells = {}
    for key, path in (("nominal", a), ("firm", b), ("k3", out/"k3"), ("k12", out/"k12")):
        stock = key in ("nominal", "firm")
        x = model(seed, key)
        lo, hi = x.m.actuator_ctrlrange.T
        if np.any(u < lo) or np.any(u > hi):
            raise ValueError("Commands outside limits")
        if not stock and mode != "verify" and not path.exists():
            execute(x, u, phases, path)
        record = inspect(x, path, phases, stock, stamp)
        cells[key] = record
        print(key, record["passed"], record["longest_loaded_ms"], record["failed"], flush=True)
    result = dict(plan=stamp, cells=cells)
    path = out/"comparison.json"
    if mode == "verify" or path.exists():
        if result != json.loads(path.read_text()):
            raise ValueError("Changed factorial summary")
    else:
        write(path, result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--nominal", required=True, type=Path)
    parser.add_argument("--firm", required=True, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--verify", action="store_true", help="Recompute from saved histories without stepping")
    mode.add_argument("--resume", action="store_true", help="Reuse completed mixed runs")
    args = parser.parse_args()
    out, a, b = (p.resolve() for p in (args.out, args.nominal, args.firm))
    with milli_sim.session():
        study(a, b, out, "verify" if args.verify else "resume" if args.resume else "run")


if __name__ == "__main__":
    main()
