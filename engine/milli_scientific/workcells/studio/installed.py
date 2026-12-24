"""Export evaluated decorative surfaces in the as-installed, recorded standby pose."""

import numpy as np
import bpy as b
import json
from .equipment import WORLD


def decor(rig, out):
    """Collect extra mechanical details for post-dress interference checks.
    Stamped text/ink, light effects, architecture and remote furniture are not solids.
    The rigid owner of each stroke or fitting, when present, is a named physics geom.
    """
    if rig.tick != 0:
        raise RuntimeError("export during standby only")
    b.context.view_layer.update()
    graph = b.context.evaluated_depsgraph_get()
    owners = {obj: int(rig.ids[k]) for k, obj in rig.items.items()}
    vlist = []
    flist = []
    labels = []
    alo = []
    ahi = []
    for obj in b.context.scene.objects:
        if obj in owners or obj.type not in ("MESH", "CURVE"):
            continue
        if "assembly" not in obj:
            continue
        assembly = obj["assembly"]
        if assembly not in ("mount", "machine", "register", "case", "station"):
            continue
        if obj.data.materials and obj.data.materials[0] and "633 nm" in obj.data.materials[0].name:
            continue
        owner = obj.parent
        while owner is not None and owner not in owners:
            owner = owner.parent
        e = obj.evaluated_get(graph)
        me = e.to_mesh()
        try:
            me.calc_loop_triangles()
            if not len(me.loop_triangles):
                continue
            v = np.empty((len(me.vertices), 3), dtype=np.float32)
            f = np.empty((len(me.loop_triangles), 3), dtype=np.int32)
            me.vertices.foreach_get("co", v.reshape(-1))
            me.loop_triangles.foreach_get("vertices", f.reshape(-1))
            T = np.asarray(e.matrix_world, dtype=np.float64)
            v = v @ T[:3, :3].T + T[:3, 3]
            low, high = v.min(0), v.max(0)
            if (
                high[2] < 0.005
                or low[2] > 95
                or low[1] > 94
                or high[1] < -33
                or low[0] > 62.5
                or high[0] < -62.5
            ):
                continue
            owner_id = owners.get(owner, -1)
            labels.append([assembly, obj.name, owner_id])
            alo.append(low.tolist())
            ahi.append(high.tolist())
            vlist.append((v @ np.asarray(WORLD)) * 10.0)
            flist.append(f.copy())
        finally:
            e.to_mesh_clear()
    meta = dict(state=rig.ep["state"], labels=labels, extent_min=alo, extent_max=ahi)
    (out / "installed.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1))
    np.savez_compressed(
        out / "installed.npz",
        vertex=np.vstack(vlist),
        face=np.vstack(flist),
        v0=np.cumsum([0] + list(map(len, vlist))),
        f0=np.cumsum([0] + list(map(len, flist))),
    )
    print("photographic fittings", len(labels), sum(len(f) for f in flist), flush=True)
