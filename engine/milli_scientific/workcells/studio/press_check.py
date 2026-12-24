"""Integrity checks for the two converted ES30 solids and auxiliary drive.

No CAD reader or file access required when reopening the self-contained blend.
Checksums are little-endian f32 centimetres and signed int32 indices, derived
from the immutable tessellation, in original order after registration.
"""

from hashlib import sha256
import numpy as np

source = "e30012f0d626ef7cc8ec1546ded26f82a64977d68221c0be960fc2780e3d5428"
transfer = "2cd3246f443a4c6168c0a6d58db465b43635a257e31ac1bf1a9f393ac893d964"
hashes = [
    (
        "fc48145e0cfe40d1db0e3398ef0287eb46ad75f6c82c77b41960b2e13c54f83a",
        "b04d99d5aa0425515fab7c51083808e32e7610dbe6b2a3e79b202676aabb74f3",
        "144277c8edb42d073643043ed351aacd11494078d9264dbcf326d129df9884f4",
    ),
    (
        "fec966c4a10a881ef118fa3d66399c051f21c748498e72c0d46fa6d3d8e58534",
        "b09fc55e3416797b1bd926798dff6472e4817d9eeca75c02d0894b9dd88003d5",
        "bd581cb83fc0c4b6b8aa2e97e6dc95c398f27a52c235a0cd5c8f6ed1d3965c9a",
    ),
]


def plan(s, geo, ids):
    assets = [o for o in s.objects if "milli_asset_index" in o]
    assets.sort(key=lambda o: o["milli_asset_index"])
    assert len(assets) == 2
    for j, o in enumerate(assets):
        assert (
            o["milli_asset_index"] == j
            and o["source_sha256"] == source
            and o["milli_surface_sha256"] == transfer
        )
        assert o.parent and geo[str(o.parent["milli_geom"])]["name"] == ("ES30/base", "neck")[j]
        assert not o.hide_render and not o.hide_viewport and not len(o.modifiers)
        m = o.data
        for seq, f, size, dtype, proof in zip(
            (m.vertices, m.loops, m.polygons),
            ("co", "vertex_index", "material_index"),
            (3, 1, 1),
            ("<f4", "<i4", "<i4"),
            hashes[j],
        ):
            a = np.empty(len(seq) * size, dtype=dtype)
            seq.foreach_get(f, a)
            digest = sha256(a.tobytes()).hexdigest()
            assert digest == proof, ("ES30 transfer", j, f, digest, proof)
    (thread,) = [o for o in s.objects if "spindle_zero" in o]
    assert abs(thread["spindle_revolution_mm"] - 1.27) < 1.0e-7
    assert not thread.hide_render and geo[str(thread.parent["milli_geom"])]["name"] == "worm"
    col = next(i for i, g in enumerate(ids) if geo[str(g)]["name"] == "neck")
    return (
        assets,
        thread,
        col,
        dict(
            source=source,
            transfer=transfer,
            triangles=[137248, 48754],
            max_error_mm=0.0,
            max_spindle_degrees=0.0,
            max_drive_error_mm=0.0,
        ),
    )


def check(plan, poses, tick, data, basis):
    from mathutils import Quaternion

    assets, thread, col, stats = plan
    for j, o in enumerate(assets):
        M = np.asarray(o.matrix_world)
        target = np.array([0.0, 0.0, poses[tick, col, 2] - 198.05 if j else 0.0])
        err = float(np.linalg.norm(M[:3, 3] * 10 - target))
        assert np.max(abs(M[:3, :3] - basis)) < 3.0e-5 and err < 0.003, (
            "ES30 axes",
            tick,
            j,
            M,
            target,
        )
        stats["max_error_mm"] = max(stats["max_error_mm"], err)
    dr = (Quaternion(thread["spindle_zero"]).inverted() @ thread.rotation_quaternion).to_matrix()
    phase = np.arctan2(dr[1][0], dr[0][0]) - np.deg2rad(data["rotation"])
    err = abs(float(np.angle(np.exp(1j * phase))))
    stats["max_spindle_degrees"] = max(stats["max_spindle_degrees"], float(np.rad2deg(err)))
    assert err < 3e-5, ("lead screw", tick, err)
    # Log compliance in the motion coupling separately from registration.
    diff = abs(data["rotation"] * thread["spindle_revolution_mm"] / 360.0 - data["feed"])
    stats["max_drive_error_mm"] = max(stats["max_drive_error_mm"], diff)
