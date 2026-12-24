"""Build AC-One image-centred wrist mounts from the original registered H5.

Run python -m tools.build_centered_ac --source ORIGINAL.h5 --output CANDIDATE.h5.
The registered intrinsics, arm kinematics and dynamics remain unchanged.
"""

import argparse
import hashlib
from pathlib import Path
from xml.etree import ElementTree as ET

import h5py
import mujoco as mj
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from tools.check_robot_assets import read

REV = "centered_ac_frame_v1"
SIDES = ("left", "right")
CALIBRATION = "MILLI simulated AC-One centre-ray mount / original dual.json intrinsics"


def unit(v):
    return v / np.linalg.norm(v)


def vec(values):
    return " ".join(format(x, ".17g") for x in values)


def quat(matrix):
    q = np.roll(Rotation.from_matrix(matrix).as_quat(), 1)
    return q if q[0] >= 0 else -q


def optical_pose(side, tcp, K):
    """Match the centre ray and horizontal jaw tangent with fixed off-axis K."""
    o = np.array([0.068 if side == "left" else 0.077, tcp[1], 0.064])
    fx, fy, cx, cy = K
    # Camera +X right, +Y up, -Z forward. Pixel centres start at zero.
    ray = unit(np.array([(319.5 - cx) / fx, (cy - 239.5) / fy, -1.0]))
    tangent = unit(np.array([1.0, 0.0, 0.0]) - ray * ray[0])
    F = unit(tcp - o)
    A = np.array([0.0, -1.0, 0.0])
    basis = np.column_stack((A, np.cross(A, F), -F))
    local = np.column_stack((tangent, np.cross(tangent, ray), -ray))
    return o, basis @ local.T


def wedge(p, C, o, D):
    """Join two planar seats on the unchanged bracket and the moved D405."""
    # Each 32 by 34 mm face lies inside the corresponding mounting rectangle.
    flat = np.array(
        [[0.009 + i * 0.016, j * 0.017, 0.0192] for i in (-1, 1) for j in (-1, 1)]
    )
    foot = flat @ C.T + p
    top = flat @ D.T + o
    assert ((top - p) @ C)[:, 2].max() < 0.0182
    assert ((foot - o) @ D)[:, 2].min() > 0.0202
    mesh = trimesh.convex.convex_hull(np.vstack([foot, top]))
    assert mesh.is_volume and len(mesh.vertices) == 8 and len(mesh.faces) == 12
    return mesh.export(file_type="stl")


def replace_mount(root, src, side, files):
    key = side + "_wrist"
    old = src["cameras"][key]
    p = old["pos"][()]
    C = Rotation.from_quat(np.roll(old["quat_wxyz"][()], -1)).as_matrix()
    body = root.find(".//body[@name='%s']" % old.attrs["parent"])
    tcp = np.fromstring(body.find(f"site[@name='{side}_tcp']").get("pos"), sep=" ")
    o, D = optical_pose(side, tcp, old["K640"][()])
    camera = body.find(f"camera[@name='{key}']")
    camera.attrib.pop("xyaxes")
    camera.attrib.update(pos=vec(o), quat=vec(quat(D)))
    # The existing STL files are expressed in the wrist frame. Move each
    # complete visual by one rigid transform, preserving the lens baseline.
    rot = D @ C.T
    for label in ("housing0", "window0", "lens00", "lens10"):
        geom = body.find(f"geom[@name='{side}_{label}_visual']")
        assert geom.get("pos") is None and geom.get("quat") is None
        geom.attrib.update(pos=vec(o - rot @ p), quat=vec(quat(rot)))
    housing = body.find(f"geom[@name='{side}_housing_collision']")
    housing.attrib.update(
        pos=vec(o + D @ np.array([0.009, 0, 0.0075])), quat=vec(quat(D))
    )
    name = side + "_wedge"
    files[name + ".stl"] = wedge(p, C, o, D)
    ET.SubElement(root.find("asset"), "mesh", name=name, file=name + ".stl")
    attrs = body.find(f"geom[@name='{side}_bracket0_visual']").attrib.copy()
    attrs.update(name=name + "_visual", mesh=name, rgba=".28 .35 .38 1")
    ET.SubElement(body, "geom", attrs)
    collision = {
        k: v for k, v in housing.attrib.items() if k not in ("size", "pos", "quat")
    }
    collision.update(name=name + "_collision", type="mesh", mesh=name)
    ET.SubElement(body, "geom", collision)
    return o, quat(D)


def rebuild(source, output):
    if output.exists():
        raise FileExistsError(output)
    old, standby = read(source)
    with h5py.File(source) as src:
        if src.attrs["robot"] != "ac" or "wrist_mount" in src.attrs:
            raise ValueError("Expected original AC-One assembly")
        root = ET.fromstring(src["source/model.xml"].asstr()[()])
        files = {k: v[:].tobytes() for k, v in src["source/assets"].items()}
        changes = {s: replace_mount(root, src, s, files) for s in SIDES}
        ET.indent(root)
        xml = ET.tostring(root, encoding="unicode")
        model = mj.MjModel.from_xml_string(xml, assets=files)
        for field in (
            "body_mass",
            "body_inertia",
            "jnt_range",
            "cam_fovy",
            "actuator_ctrlrange",
        ):
            np.testing.assert_allclose(
                getattr(model, field), getattr(old, field), atol=1e-12
            )
        assert model.ngeom == old.ngeom + 4
        d = mj.MjData(model)
        d.qpos[:] = standby.qpos
        d.ctrl[:] = standby.ctrl
        mj.mj_forward(model, d)
        if d.ncon or d.warning.number.any():
            raise RuntimeError("invalid AC standby")
        state = np.empty((1, mj.mj_stateSize(model, int(src.attrs["mask"]))))
        mj.mj_getState(model, d, state[0], int(src.attrs["mask"]))
        buf = np.empty(mj.mj_sizeModel(model), dtype=np.uint8)
        mj.mj_saveModel(model, None, buf)
        with h5py.File(output, "x") as dst:
            dst.attrs.update(src.attrs)
            dst.attrs.update(
                prior_model_sha256=src.attrs["model_sha256"],
                wrist_mount=REV,
                model_sha256=hashlib.sha256(buf).hexdigest(),
                notes="Simulation mount with centre ray through TCP. Fixed intrinsics. Original arm inertias. No hardware or payload validation.",
            )
            for key in ("arms", "cameras", "provenance", "source"):
                src.copy(key, dst)
            dst["source/model.xml"][()] = xml
            dst["provenance"].create_dataset(
                "centered_mount",
                data="Original provenance/camera describes the source assembly. In the new simulation, a convex wedge on each original bracket carries the D405. The left imager sits on the jaw midplane. The frame centre ray intersects the TCP. The optical axis retains the original principal point offset. The added proxies are massless. No hardware calibration.",
            )
            for side, (p, q) in changes.items():
                name = side + "_wedge"
                dst.create_dataset(
                    "source/assets/" + name + ".stl",
                    data=np.frombuffer(files[name + ".stl"], dtype=np.uint8),
                    compression="gzip",
                )
                c = dst["cameras"][side + "_wrist"]
                c["pos"][:] = p
                c["quat_wxyz"][:] = q
                c.attrs["calibration"] = CALIBRATION
                for kind in ("visual", "collision"):
                    field = kind + "_geoms"
                    data = list(c[field][:]) + [(name + "_" + kind).encode()]
                    del c[field]
                    c.create_dataset(field, data=np.asarray(data, dtype="S"))
            dst.create_dataset(
                "model", data=buf, compression="gzip", compression_opts=1
            )
            dst.create_dataset("state", data=state)
    read(output)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    args = ap.parse_args()
    rebuild(args.source, args.output)
