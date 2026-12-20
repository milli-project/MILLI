"""Transfer only visible fixture geometry to the isolated Cycles worker.

Local coordinates are millimetres. Compiled meshes carry MuJoCo's principal
axis correction in geom_quat/geom_pos. Frame updates use the owning body pose.
No layout, answer key, trace, contact, or collision-only proxy is exported.
"""
import mujoco as mj
import numpy as np


def fixture_geometry(model, task):
    parts = []
    for i in np.flatnonzero(model.geom_group == 1):
        g = model.geom(int(i))
        shape = mj.mjtGeom(model.geom_type[i]).name.removeprefix('mjGEOM_').lower()
        part = dict(name=g.name, body=model.body(model.geom_bodyid[i]).name or 'world',
                    kind=shape, xyz=(1000*g.pos).tolist(), quat=g.quat.tolist(),
                    rgb=g.rgba[:3].tolist(), half=(1000*g.size).tolist())
        if shape == 'mesh':
            j = model.geom_dataid[i]
            v, f = model.mesh_vertadr[j], model.mesh_faceadr[j]
            part['vertices'] = (1000.*model.mesh_vert[v:v+model.mesh_vertnum[j]].astype(float)).tolist()
            part['faces'] = model.mesh_face[f:f+model.mesh_facenum[j]].tolist()
        elif shape not in ('box', 'cylinder', 'sphere', 'capsule'):
            raise ValueError(f'Unsupported workcell geometry {shape} on {g.name}')
        parts.append(part)
    if not parts:
        raise ValueError('No visible fixture geometries')
    for prefix in ("eye/", "ferrule/", "sleeve/flange", "sleeve/barrel"):
        cells = [g for g in parts if g["name"].startswith(prefix) and g["kind"] == "mesh"]
        if cells:
            parts = [g for g in parts if not g["name"].startswith(prefix)]
            parts.append(_skin(cells))
    return dict(task=task, parts=parts)


def _skin(sectors):
    """Join a closed cycle of convex cells, retaining both lip and bore.

    Two adjacent cells share a plane, but the MuJoCo hull compiler can split
    each side into different triangles. Drop faces whose vertices all belong
    to the same neighbouring cell, regardless of the triangulation.
    """
    from scipy.spatial import cKDTree
    from scipy.spatial.transform import Rotation

    points, faces, owners = [], [], []
    for i, part in enumerate(sectors):
        rot = Rotation.from_quat(np.roll(part["quat"], -1))
        vertices = rot.apply(part["vertices"]) + part["xyz"]
        faces.extend(np.array(part["faces"]) + len(points))
        points.extend(vertices)
        owners.extend([i]*len(vertices))
    # Compiled vertices are float32. Match within 0.02 micrometres.
    same = cKDTree(points).query_ball_point(points, 2.e-5)
    shared = [set(owners[j] for j in group) for group in same]
    exterior = [(a, b, c) for a, b, c in faces if len(shared[a] & shared[b] & shared[c]) == 1]
    unique, indices = np.unique([min(group) for group in same], return_inverse=True)
    return dict(sectors[0], xyz=[0., 0., 0.], quat=[1., 0., 0., 0.],
                vertices=np.array(points)[unique].tolist(), faces=indices[exterior].tolist())
