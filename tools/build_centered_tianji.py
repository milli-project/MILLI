"""Build Tianji's fixed, forward wrist optical modules in both H5 assembly trees.

Run python -m tools.build_centered_tianji --source <original robot.h5>
The CAD wrist shell is retained. These are simulated optics, not factory calibration.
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
import trimesh

from engine.milli_robots import resolve
from tools.check_robot_assets import read

REV = "tianji_centered_tcp_v4"


def unit(v):
    return v / np.linalg.norm(v)


def vector(v):
    return " ".join(format(x, ".17g") for x in v)


def ring(origin, normal, radius):
    theta = np.arange(48) * (2 * np.pi / 48)
    x = unit(np.cross([0, 1, 0], normal))
    y = np.cross(normal, x)
    return origin + radius * (np.cos(theta[:, None]) * x + np.sin(theta[:, None]) * y)


def optics(m, d, side):
    """Construct the wedge on the inclined face of Link8 in its own frame."""
    i = m.camera(side + "_wrist").id
    h = m.cam_bodyid[i]
    link = m.body_parentid[h]
    L = d.xmat[link].reshape(3, 3)
    H = d.xmat[h].reshape(3, 3)
    # The cover has z = 61.11512 + 0.21244137 * (x - 60) mm over the mounting footprint.
    # Keep clear of the measured tessellation tolerance (under 0.1 micrometre).
    foot = np.array([0.060, 0.0, 0.0611153])
    normal = unit(np.array([-0.21244137, 0.0, 1.0]))
    lens = np.array([0.060, 0.0, 0.071822])
    tcp = L.T @ (d.site_xpos[m.site(side + "_tcp").id] - d.xpos[link])
    forward = unit(tcp - lens)
    finger = m.joint("Arm_" + side[0].upper() + "10_Joint").id
    across = L.T @ d.xaxis[finger]
    old_right = d.cam_xmat[i].reshape(3, 3)[:, 0]
    across *= np.sign((L @ across) @ old_right)
    up = unit(np.cross(-forward, across))
    right = np.cross(up, -forward)
    camera = H.T @ L @ np.column_stack((right, up, -forward))
    offset = H.T @ (d.xpos[link] - d.xpos[h])
    pos = offset + H.T @ L @ lens
    quat = np.roll(Rotation.from_matrix(camera).as_quat(), 1)
    base = ring(foot, normal, 0.007)
    face = ring(lens - 0.001 * forward, forward, 0.0055)
    window = ring(lens - 0.001 * forward, forward, 0.004)
    glass = window + 0.00035 * forward

    def mesh(*rings):
        points = np.vstack(rings) @ L.T @ H + offset
        solid = trimesh.convex.convex_hull(points)
        if not solid.is_volume:
            raise ValueError("Invalid Tianji optics solid")
        return solid.export(file_type="stl")

    return (
        pos,
        quat,
        {
            "bracket0_visual": mesh(base, face),
            "lens0_visual": mesh(window, glass),
            "bracket_collision": mesh(base, face, glass),
        },
    )


def rebuild(source, output):
    old, standby = read(source)
    with h5py.File(source) as h:
        if h.attrs["robot"] != "tianji" or "wrist_mount" in h.attrs:
            raise ValueError("Expected original Tianji assembly")
        root = ET.fromstring(h["source/model.xml"].asstr()[()])
        visual = root.find("visual")
        if visual is None:
            visual = ET.SubElement(root, "visual")
        ET.SubElement(visual, "map", znear=".002")
        files = {k: v[:].tobytes() for k, v in h["source/assets"].items()}
        extra = {}
        changes = {}
        for side in ("left", "right"):
            name = side + "_wrist"
            pos, quat, meshes = optics(old, standby, side)
            body = root.find(f".//body[@name='{h['cameras'][name].attrs['parent']}']")
            camera = body.find(f"camera[@name='{name}']")
            camera.attrib.pop("xyaxes")
            camera.attrib.update(pos=vector(pos), quat=vector(quat))
            changes[name] = pos, quat, side
            for part, data in meshes.items():
                key = side + "_" + part
                mesh = "tcp_" + key
                path = mesh + ".stl"
                extra[path] = data
                ET.SubElement(
                    root.find("asset"), "mesh", name=mesh, file=path, inertia="shell"
                )
                suffix = "_collision" if part.endswith("collision") else "0_visual"
                old_geom = body.find(f"geom[@name='{side}_housing{suffix}']")
                geom = ET.SubElement(body, "geom", dict(old_geom.attrib))
                geom.attrib.update(name=key, mesh=mesh)
                if part == "lens0_visual":
                    geom.set("rgba", ".04 .24 .32 1")
        ET.indent(root)
        xml = ET.tostring(root, encoding="unicode")
        model = mj.MjModel.from_xml_string(xml, assets={**files, **extra})
        for key in ("body_mass", "body_inertia", "jnt_range", "site_pos", "cam_fovy"):
            np.testing.assert_allclose(
                getattr(model, key), getattr(old, key), atol=1e-11
            )
        d = mj.MjData(model)
        d.qpos[:] = standby.qpos
        d.ctrl[:] = standby.ctrl
        mj.mj_forward(model, d)
        if d.ncon or d.warning.number.any():
            raise ValueError("Invalid standby")
        mask = int(h.attrs["mask"])
        state = np.empty((1, mj.mj_stateSize(model, mask)))
        mj.mj_getState(model, d, state[0], mask)
        buf = np.empty(mj.mj_sizeModel(model), dtype=np.uint8)
        mj.mj_saveModel(model, None, buf)
        with h5py.File(output, "w") as dst:
            dst.attrs.update(h.attrs)
            dst.attrs["prior_model_sha256"] = h.attrs["model_sha256"]
            dst.attrs["model_sha256"] = hashlib.sha256(buf).hexdigest()
            dst.attrs["wrist_mount"] = REV
            dst.attrs["notes"] = (
                "MILLI virtual wrist optics and convex contact meshes. No extra payload inertia or cabling."
            )
            for group in ("arms", "cameras", "source", "provenance"):
                h.copy(group, dst)
            dst["source/model.xml"][()] = xml
            for path, data in extra.items():
                dst["source/assets"].create_dataset(
                    path, data=np.frombuffer(data, np.uint8), compression="gzip"
                )
            for name, (pos, quat, side) in changes.items():
                g = dst["cameras"][name]
                g["pos"][:] = pos
                g["quat_wxyz"][:] = quat
                g.attrs["calibration"] = (
                    "MILLI simulated 12 mm forward wedge, TCP centered, 77 deg vertical"
                )
                for key, parts in (
                    ("visual_geoms", ["bracket0_visual", "lens0_visual"]),
                    ("collision_geoms", ["bracket_collision"]),
                ):
                    names = list(g[key].asstr()[:]) + [
                        side + "_" + part for part in parts
                    ]
                    del g[key]
                    g.create_dataset(key, data=names, dtype=h5py.string_dtype())
            dst.create_dataset(
                "model", data=buf, compression="gzip", compression_opts=1
            )
            dst.create_dataset("state", data=state)
    read(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    current = resolve("tianji").folder / "robot.h5"
    src, target = args.source or current, args.output or current
    with h5py.File(src) as h:
        if src == target and h.attrs.get("wrist_mount") == REV:
            return
    with tempfile.TemporaryDirectory(dir=target.parent, prefix=".center-") as tmp:
        path = Path(tmp) / "robot.h5"
        rebuild(src, path)
        os.replace(path, target)


if __name__ == "__main__":
    main()
