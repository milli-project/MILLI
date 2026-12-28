"""Battery metrology using isolated assemblies, independent of a policy score."""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine"))
from milli_living.remote import PROJECTION, REST, SEATED_X, Remote


def sample(seed, pose="loose"):
    if pose not in {"loose", "loaded", "reversed"}:
        raise ValueError(f"Unknown battery setup {pose!r}")
    scene = Remote(seed)
    if pose != "loose":
        scene.layout["xyz_mm"] = [
            [360.0, 0.0, REST + 0.015],
            [360.0 - SEATED_X, 7.25, REST + 7.38],
            [360.0 + SEATED_X, -7.25, REST + 7.38],
        ]
        scene.layout["yaw_rad"] = [0.0, np.pi, 0.0 if pose == "loaded" else np.pi]
    root = ET.fromstring(
        '<mujoco><option timestep=".0005" integrator="implicitfast" '
        'cone="elliptic" impratio="12" iterations="42" '
        'tolerance="1e-10"/><worldbody/></mujoco>'
    )
    scene.assemble(root)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    d = mj.MjData(m)
    scene.bind(m, d, [])
    if pose != "loose":
        # In a preloaded gauge, the contact faces start compressed.
        d.qpos[scene.springs] = (PROJECTION - (55.46 - 50.4) + 0.05) * 0.001
    assert m.neq == 0 and m.nu == 0 and (m.jnt_type == mj.mjtJoint.mjJNT_FREE).sum() == 3
    # The dwell gate needs a continuous trace. A single measurement at the
    # end of settling cannot establish the preceding 200 ms of contact.
    for _ in range(600):
        mj.mj_step(m, d)
        report = scene.measure(m, d, m.opt.timestep)
        assert not d.warning.number.any() and not report["lifted"]
        if pose != "loaded" or d.time < .2:
            assert not report["success"]
    assert report["on_desk"] and report["released"]
    assert report["success"] == (pose == "loaded")
    if pose == "loose":
        assert report["seated_cells"] == [None, None]
    else:
        print(pose, report, flush=True)
    return report


if __name__ == "__main__":
    for seed in range(12):
        sample(seed)
    good = sample(9, "loaded")
    bad = sample(9, "reversed")
    assert good["seated_cells"] == [1, 2]
    assert bad["seated_cells"][1] is None
