"""Install the simulated forward, centered PiPER wrist assembly, once per H5.

python -m tools.build_centered_piper [--source <baseline directory>]
Each baseline subdirectory is named after its registered model. No camera
motion at run time. The mount uses a calibrated virtual pinhole and an
unchanged 67 degree field of view, not a calibration of a physical serial no.
"""

import argparse
import hashlib
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import h5py
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from engine.milli_robots import resolve
from tools.check_robot_assets import read
from tools.piper_bracket import stretch

REV = "centered_tcp_z50_v1"


def vec(x):
    return " ".join(format(i, ".17g") for i in x)


def rebuild(robot, path, output):
    old, standby = read(path)
    with h5py.File(path) as src:
        root = ET.fromstring(src["source/model.xml"].asstr()[()])
        if "wrist_mount" in src.attrs:
            raise ValueError("Expected original PiPER wrist mount")
        visual = root.find("visual")
        if visual is None:
            visual = ET.SubElement(root, "visual")
        near = visual.find("map")
        if near is None:
            near = ET.SubElement(visual, "map")
        near.set("znear", ".003")
        changes = {}
        for cam in root.iter("camera"):
            key = cam.get("name", "")
            if not key.endswith("wrist"):
                continue
            side = "left" if key.startswith("left") else "right"
            tcp = root.find(f".//site[@name='{side}_tcp']")
            pos = np.array([-0.055, 0.0, 0.050])
            if not np.allclose(
                np.fromstring(cam.get("pos"), sep=" "),
                [-0.055, 0.032, 0.038],
                atol=1e-6,
            ):
                raise ValueError("Unexpected starting camera")
            forward = np.fromstring(tcp.get("pos"), sep=" ") - pos
            forward /= np.linalg.norm(forward)
            right = [0.0, -1.0, 0.0]
            C = np.column_stack((right, np.cross(-forward, right), -forward))
            quat = np.roll(Rotation.from_matrix(C).as_quat(), 1)
            cam.attrib.update(pos=vec(pos), quat=vec(quat))
            changes[key] = pos, quat
            for name in ("housing0_visual", "housing1_visual", "housing_collision"):
                geom = root.find(f".//geom[@name='{side}_{name}']")
                geom.set(
                    "pos",
                    vec(np.fromstring(geom.get("pos"), sep=" ") + [0.0, 0.0, 0.012]),
                )
        assert len(changes) == (1 if robot == "piper" else 2)
        ET.indent(root)
        xml = ET.tostring(root, encoding="unicode")
        files = {k: v[:].tobytes() for k, v in src["source/assets"].items()}
        files["bracket0.stl"] = stretch(files["bracket0.stl"])
        model = mj.MjModel.from_xml_string(xml, assets=files)
        for field in (
            "body_mass",
            "body_inertia",
            "jnt_range",
            "geom_contype",
            "geom_conaffinity",
        ):
            np.testing.assert_allclose(
                getattr(old, field), getattr(model, field), atol=1e-11
            )
        d = mj.MjData(model)
        d.qpos[:] = standby.qpos
        d.ctrl[:] = standby.ctrl
        mj.mj_forward(model, d)
        if d.ncon or d.warning.number.any():
            raise ValueError(f"{robot}: invalid standby")
        mask = int(src.attrs["mask"])
        state = np.empty((1, mj.mj_stateSize(model, mask)))
        mj.mj_getState(model, d, state[0], mask)
        buf = np.empty(mj.mj_sizeModel(model), dtype=np.uint8)
        mj.mj_saveModel(model, None, buf)
        with h5py.File(output, "w") as dst:
            dst.attrs.update(src.attrs)
            dst.attrs["prior_model_sha256"] = src.attrs["model_sha256"]
            dst.attrs["model_sha256"] = hashlib.sha256(buf).hexdigest()
            dst.attrs["wrist_mount"] = REV
            for key in ("arms", "cameras", "provenance", "source"):
                src.copy(key, dst)
            dst["source/model.xml"][()] = xml
            del dst["source/assets/bracket0.stl"]
            dst.create_dataset(
                "source/assets/bracket0.stl",
                data=np.frombuffer(files["bracket0.stl"], dtype=np.uint8),
                compression="gzip",
            )
            for key, (pos, quat) in changes.items():
                g = dst["cameras"][key]
                g["pos"][:] = pos
                g["quat_wxyz"][:] = quat
                g.attrs["calibration"] = (
                    "MILLI simulation, virtual centered TCP pinhole, +12 mm platform, 67 deg vertical"
                )
            dst.create_dataset(
                "model", data=buf, compression="gzip", compression_opts=1
            )
            dst.create_dataset("state", data=state)
    read(output)
    print(robot, changes, model.stat.extent, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(dir=resolve("piper").folder.parent) as tmp:
        ready = []
        for robot in ("piper", "dual_piper"):
            path = resolve(robot).folder / "robot.h5"
            source = args.source / robot / path.name if args.source else path
            with h5py.File(source) as h:
                if h.attrs.get("wrist_mount") == REV and source == path:
                    continue
            candidate = Path(tmp) / (robot + ".h5")
            rebuild(robot, source, candidate)
            ready.append((candidate, path))
        for candidate, path in ready:
            os.replace(candidate, path)


if __name__ == "__main__":
    main()
