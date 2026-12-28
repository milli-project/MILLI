"""Keycap gauge checks. Isolated initial states and loads, never policy actions."""

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.domestic import assemble
from milli_living.keycap import BOARD, FOOT_DIAMETER, FOOT_HEIGHT, Keycap
from milli_living.roster import yaw


def setup(seed, *, feet=False, timestep=0.0005):
    scene = Keycap(seed, feet=feet)
    root = ET.fromstring(
        '<mujoco><option integrator="implicitfast" cone="elliptic" '
        'impratio="12" iterations="42" tolerance="1e-10"/><worldbody/></mujoco>'
    )
    root.find("option").set("timestep", str(timestep))
    assemble(scene, root)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    scene.bind(m, d, [])
    mj.mj_step(m, d, round(0.1 / timestep))
    mj.mj_forward(m, d)
    for key in ("keyboard", "keycap"):
        assert m.joint(key + "/free").type[0] == mj.mjtJoint.mjJNT_FREE
        plane = FOOT_HEIGHT * 0.001 if key == "keyboard" and feet else 0.0
        assert abs(d.body(key).xpos[2] - plane) < 0.00015
    assert m.neq == 0 and m.nu == 0 and not d.warning.number.any()
    assert not scene.measure(m, d, 0.1)["success"]
    return scene, m, d


def probe(offset_mm, *, feet=False):
    # Set up an isolated, already aligned metrology sample from above.
    # No hands in this test. A correct score must never award task success.
    scene, m, d = setup(13, feet=feet)
    i = int(m.joint("keycap/free").qposadr[0])
    stem = d.body("switch")
    d.qpos[i : i + 3] = stem.xpos + stem.xmat.reshape(3, 3) @ [offset_mm * 0.001, 0.0, 0.0039]
    d.qpos[i + 3 : i + 7] = stem.xquat
    d.qvel[:] = 0.0
    cap = m.body("keycap").id
    peak = 0.0
    seated = False
    for step in range(370):
        d.xfrc_applied[cap, 2] = -max(0.0, min(0.9, 0.009 * step, 0.009 * (238 - step)))
        mj.mj_step(m, d, 4)
        mj.mj_forward(m, d)
        out = scene.measure(m, d, 0.002)
        peak = max(peak, out["travel_mm"])
        seated |= out["seated"] and out["travel_mm"] > 2.0
        assert not out["success"] and not d.warning.number.any()
    print(("feet, " if feet else "") + f"offset {offset_mm} mm, travel {peak:.3f} mm, seated under load {seated}, final {out}")
    return seated, out


def _reactions(scene, m, d):
    loads = {}
    for i, contact in enumerate(d.contact):
        if scene.floor not in contact.geom or scene.board_id not in m.geom_bodyid[contact.geom]:
            continue
        name = m.geom(next(k for k in contact.geom if k != scene.floor)).name
        force = np.zeros(6)
        mj.mj_contactForce(m, d, i, force)
        loads[name] = loads.get(name, 0.0) + float(force[0])
    return loads


def support_probe(seed, feet, load_n, *, timestep=0.0005):
    """Push along the board X axis through its centre of mass for 100 ms."""
    scene, m, d = setup(seed, feet=feet, timestep=timestep)
    board = d.body("keyboard")
    p = board.xpos.copy()
    rotation = board.xmat.reshape((3, 3))
    axis = rotation[:, 0].copy()
    loads = _reactions(scene, m, d)
    pads = [d.geom(k) for k in loads if k.startswith("keyboard/pad/")]
    assert len(pads) == (4 if feet else 0)
    min_loaded = len(loads)
    max_tilt = max_lift = 0.0
    force = d.xfrc_applied[scene.board_id]
    force[:3] = axis * load_n
    release, end = round(0.1 / timestep), round(0.3 / timestep)
    unloaded = 0
    for step in range(end + 1):
        if step == release:
            force[:] = 0.0
        # mj_step evaluates contacts and poses at the start of each interval.
        # Include the final pose by forwarding once without another integration.
        if step == end:
            mj.mj_forward(m, d)
        else:
            mj.mj_step(m, d)
        total = _reactions(scene, m, d)
        loaded = sum(value > 1e-5 for value in total.values())
        min_loaded = min(min_loaded, loaded)
        unloaded += int(loaded == 0)
        x, y, z = rotation[2]
        tilt = np.hypot(x, y)
        max_tilt = max(max_tilt, np.degrees(np.arctan2(tilt, z)))
        # Highest point of the bottom face of any pad, or of the original sole.
        if pads:
            top = max(q.xpos[2] * 1000 for q in pads)
            lift = top - FOOT_HEIGHT / 2 * z + FOOT_DIAMETER / 2 * tilt
        else:
            lift = board.xpos[2] * 1000 + (abs(x) * BOARD[0] + abs(y) * BOARD[1]) / 2
        max_lift = max(max_lift, lift)
    assert not d.warning.number.any()
    delta = (board.xpos - p) * 1000
    return dict(seed=seed, feet=feet, load_n=load_n, initial_mm=p[2] * 1000,
                initial_reaction_n=loads, travel_mm=delta @ axis, rise_mm=delta[2],
                peak_tilt_deg=max_tilt, peak_lift_mm=max_lift, minimum_loaded=min_loaded,
                unloaded_samples=unloaded, steps=end, timestep_s=timestep)


def compare_supports(path):
    offsets = (0, -0.5, 0.5, -1, 1, -2, 2, 4)
    press = []
    for feet in (False, True):
        for offset in offsets:
            loaded, result = probe(offset, feet=feet)
            press.append(dict(seed=13, feet=feet, offset_mm=offset, seated_under_load=bool(loaded), **result))
    slide = [support_probe(seed, feet, force)
             for seed in (4, 13, 21) for feet in (False, True) for force in (0.0, 3.0, 5.5)]
    convergence = [support_probe(seed, feet, 5.5, timestep=dt)
                   for seed in (4, 13, 21) for feet in (False, True) for dt in (0.00025, 0.000125)]
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf8") as stream:
        json.dump(dict(press=press, slide=slide, convergence=convergence), stream,
                  default=lambda x: x.item(), indent=2, allow_nan=False)
        stream.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compare-supports", type=Path, metavar="REPORT.json",
                        help="Compare the benchmark sole to four feet on the isolated bench.")
    args = parser.parse_args()
    if args.compare_supports:
        compare_supports(args.compare_supports)
        return
    for seed in range(1024):
        scene = Keycap(seed)
        p = yaw(scene.angle).T @ np.subtract(scene.source, scene.board)
        gap = np.maximum(np.abs(p[:2]) - np.array(BOARD[:2]) / 2, 0.0)
        assert np.linalg.norm(gap) > 29.0
        assert scene.layout == Keycap(seed).layout
    for seed in range(8):
        setup(seed)
    good, end = probe(0.0)
    bad, _ = probe(4.0)
    assert good and end["seated"] and end["returned"] and not bad


if __name__ == "__main__":
    main()
