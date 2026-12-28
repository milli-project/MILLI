"""Inspect a Blender replay packet. The default mode checks meshes without rendering.

Use one process per packet (Blender libraries are process-global). The packet
is mounted read-only by convention. Only frames.json in a temporary copy
gets a different visual profile, permitting comparisons on identical poses.
"""

import json
from argparse import ArgumentParser
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np


def detail_s13(packet, out):
    """Engineering inspection only. Never install this as a policy camera."""
    from studio.observer import Optics

    out.mkdir(exist_ok=False, parents=True)
    camera = Optics(packet, out, samples=16)
    tick = camera.rig.apply("standby-0")
    # Identical oblique view of the handle and bridge at seed zero.
    eye = np.array([0.180, 0.141, 0.095])
    back = eye - np.array([0.328, 0.071, 0.052])
    back /= np.linalg.norm(back)
    right = np.cross([0.0, 0.0, 1.0], back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    lens = {
        "name": "inspection-S13",
        "K": [1490.0, 1490.0, 319.5, 239.5],
        "R": np.column_stack([right, up, back]).tolist(),
        "xyz": eye.tolist(),
    }
    return camera.expose(lens, "grip", tick)


def check(path, profile, detail=None):
    from studio.component_specs import PARTS
    from studio.observer import Rig, dress

    with TemporaryDirectory() as work:
        target = Path(work)
        ep = json.loads((path / "frames.json").read_bytes())
        ep["visual_profile"] = profile
        (target / "frames.json").write_text(json.dumps(ep))
        for item in path.iterdir():
            if item.name != "frames.json":
                (target / item.name).symlink_to(
                    item.resolve(), target_is_directory=item.is_dir()
                )
        if detail:
            if ep["key"] != "S13":
                raise ValueError("The inspection camera only fits S13")
            return detail_s13(target, detail)
        rig = Rig(target)
        before = {n: np.asarray(o.matrix_world).copy() for n, o in rig.byname.items()}
        dress(rig)
        rig.apply("standby-0")
        count = machined = 0
        for part in PARTS[rig.key]:
            for name in part.names.split():
                o = rig.byname[name]
                if o.hide_render or o["milli_surface"] != part.finish:
                    raise ValueError(f"Missing finish on {name}")
                np.testing.assert_allclose(
                    before[name], np.asarray(o.matrix_world), atol=1.0e-6, rtol=0
                )
                count += 1
                if not part.operation or profile == "science-reference-v1":
                    if "milli_operation" in o:
                        raise ValueError(f"Unexpected operation on {name}")
                    continue
                info = rig.catalog[str(rig.ids[rig.nodes[name][0]])]
                if o["milli_operation"] != part.operation or o.data.validate():
                    raise ValueError(f"Invalid finished mesh on {name}")
                if {p.material_index for p in o.data.polygons} != {0, 1}:
                    raise ValueError(f"Missing material slot on {name}")
                points = np.empty(3 * len(o.data.vertices), dtype=np.float32)
                o.data.vertices.foreach_get("co", points)
                xyz = points.astype(float).reshape(-1, 3) * 10
                size = np.asarray(info["size"])
                if info["type"] == 5:
                    size = size[[0, 0, 1]]
                    if np.linalg.norm(xyz[:, :2], axis=1).max() > size[0] + 0.00005:
                        raise ValueError(f"Outside original radius on {name}")
                np.testing.assert_allclose(xyz.max(axis=0), size, atol=0.00005, rtol=0)
                np.testing.assert_allclose(xyz.min(axis=0), -size, atol=0.00005, rtol=0)
                machined += 1
        return {
            "key": rig.key,
            "profile": profile,
            "surfaces": count,
            "machined": machined,
        }


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("packet", type=Path)
    parser.add_argument(
        "--profile",
        choices=("science-reference-v1", "science-reference-v2"),
        default="science-reference-v2",
    )
    parser.add_argument(
        "--detail-s13",
        type=Path,
        help="render a separate S13 inspection view instead of a dry check",
    )
    args = parser.parse_args()
    print(json.dumps(check(args.packet, args.profile, args.detail_s13)), flush=True)
