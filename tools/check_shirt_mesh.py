"""Blender worker for check_shirt_closure. Reads poses, never policy results."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np


def coordinates(collection, size=3):
    array = np.empty((len(collection), size), np.float32)
    collection.foreach_get("co", array.ravel())
    return array[:, :3].astype(float)


def rigid(pose):
    from mathutils import Quaternion

    xyz, q = pose
    return np.array(xyz), np.array(Quaternion(q).to_matrix())


def check_shell(button):
    """A connected closed disc with four through holes has Euler number -6."""
    import bmesh

    (shell,) = (
        o
        for o in button.children_recursive
        if o.active_material and o.active_material.name == "Pearlescent button"
    )
    mesh = bmesh.new()
    try:
        mesh.from_mesh(shell.data)
        if not all(edge.is_manifold and edge.is_contiguous for edge in mesh.edges):
            raise ValueError("Open or inconsistently wound button mesh")
        if len(mesh.verts) - len(mesh.edges) + len(mesh.faces) != -6:
            raise ValueError("The button lost a through hole")
    finally:
        mesh.free()


def surface(obj, graph):
    """Sample the evaluated mesh after Solidify, bevel and curve conversion."""
    evaluated = obj.evaluated_get(graph)
    mesh = evaluated.to_mesh()
    try:
        placement = np.asarray(evaluated.matrix_world)
        points = coordinates(mesh.vertices) @ placement[:3, :3].T + placement[:3, 3]
        mesh.calc_loop_triangles()
        indices = np.empty((len(mesh.loop_triangles), 3), np.int32)
        mesh.loop_triangles.foreach_get("vertices", indices.ravel())
        return points, indices
    finally:
        evaluated.to_mesh_clear()


def triangles(objects):
    import bpy
    from mathutils.bvhtree import BVHTree

    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    vertices, triangles, threads, thread_faces = [], [], [], []
    offset = 0
    for obj in objects:
        if obj.type not in ("MESH", "CURVE"):
            continue
        points, indices = surface(obj, graph)
        vertices.append(points)
        triangles.append(indices + offset)
        offset += len(points)
        if obj.active_material.name == "Cotton button thread":
            thread_faces.append(indices + sum(map(len, threads)))
            threads.append(points)
    tree = BVHTree.FromPolygons(
        np.concatenate(vertices).tolist(), np.concatenate(triangles).tolist(), all_triangles=True
    )
    sewing = (np.concatenate(threads), np.concatenate(thread_faces)) if threads else None
    return tree, sewing


def folds(frame, sewing=None):
    """Independent overlap check for each half, excluding adjacent faces."""
    import bpy
    from artkit import ROOTS
    from mathutils.bvhtree import BVHTree
    from shirt_art import PANELS

    bpy.context.view_layer.update()
    graph = bpy.context.evaluated_depsgraph_get()
    facing, basis = rigid(frame["poses"]["facing"])
    base, rot = rigid(frame["poses"]["button"])
    shell = next(
        o
        for o in ROOTS["button"].children_recursive
        if o.active_material and o.active_material.name == "Pearlescent button"
    )
    surface_points, faces = surface(shell, graph)
    disc = (surface_points @ rot.T + base - facing) @ basis
    button = BVHTree.FromPolygons(disc.tolist(), faces.tolist(), all_triangles=True)
    if sewing is not None:
        stitches = (sewing[0] @ rot.T + base - facing) @ basis
        thread = BVHTree.FromPolygons(stitches.tolist(), sewing[1].tolist(), all_triangles=True)
    thread_pairs = 0
    overlap = 0
    through = 0
    depth = 0.0
    for panel, _ in PANELS.values():
        points, ids = surface(panel, graph)
        local = 1000 * ((points @ basis.T + facing - base) @ rot)
        radial = 5.5 - np.linalg.norm(local[:, :2], axis=1)
        axial = 1.0 - np.abs(local[:, 2] - 3.2)
        depth = max(depth, np.minimum(radial, axial).max())
        ids = ids[(np.abs(points[ids, 1]) < 0.010).all(axis=1)]
        tree = BVHTree.FromPolygons(points.tolist(), ids.tolist(), all_triangles=True)
        through += len(tree.overlap(button))
        if sewing is not None:
            thread_pairs += len(tree.overlap(thread))
        pairs = [(a, b) for a, b in tree.overlap(tree) if a < b]
        if pairs:
            a, b = np.array(pairs).T
            common = (ids[a, :, None] == ids[b, None, :]).any(axis=(1, 2))
            overlap += int((~common).sum())
    result = {"nonadjacent_pairs": overlap, "disc_pairs": through, "fabric_in_disc_mm": float(depth)}
    if sewing is not None:
        result["thread_pairs"] = thread_pairs
    return result


def visibility(rays, trees, origins):
    """Local upper button plus facing only. The robot and other folds are absent."""
    silhouette = visible = 0
    for start, direction in rays:
        hits = []
        for (p, rot), tree in zip(origins, trees):
            hits.append(tree.ray_cast((start - p) @ rot, direction @ rot)[3])
        if hits[0] is not None:
            silhouette += 1
            visible += int(hits[1] is None or hits[0] < hits[1])
    return {"silhouette_px": silhouette, "visible_px": visible}


def core_error(rest, current, center, orientation, origin):
    core = (np.abs(rest[:, 1]) <= 5.875) & (np.abs(rest[:, 0]) <= 7.5)
    expected = (rest[core] - center) @ orientation + 1000 * origin
    return core, 1000 * current[core] - expected


def loaded_error(points, side, rest, current, orientation, origin, center):
    """Interpolate the visible midsurface at each loaded material point.

    The lip tapers at the slot ends in the render but is rectangular in
    MuJoCo. Compare the inner edge to the inner edge, including that error.
    """
    x, y, _, force = np.asarray(points).T
    x = np.clip(side * x, 0.65, 7.5)
    y = np.clip(y, -7.5, 7.5)
    columns = np.flatnonzero(np.diff(rest[:, 1]))[0] + 1
    cloth = current.reshape(-1, columns, 3)
    rows = rest[::columns, 1]
    u = (x - 0.65) / (16.0 - 0.65) * (columns - 1)
    i = np.floor(u).astype(int)
    j = np.searchsorted(rows, y) - 1
    a = (u - i)[:, None]
    b = ((y - rows[j]) / (rows[j + 1] - rows[j]))[:, None]
    lower = (1 - a) * cloth[j, i] + a * cloth[j, i + 1]
    upper = (1 - a) * cloth[j + 1, i] + a * cloth[j + 1, i + 1]
    physical = np.column_stack((side * x, y, np.zeros_like(x))) - center
    delta = 1000 * ((1 - b) * lower + b * upper - origin) - physical @ orientation
    return np.column_stack((force, np.linalg.norm(delta, axis=1), delta @ orientation[2]))


def registration(frame, points, loaded, layers):
    """Compare the same material points with the moving MuJoCo boxes."""
    from shirt_art import CORDS, PANELS

    facing, basis = rigid(frame["poses"]["facing"])
    base, rot = rigid(frame["poses"]["button"])
    stitches = points @ rot.T + base
    cloth = cord = tangential = tip = seam = depth = normal = tack = 0.0
    for side in (-1, 1):
        center, matrix, half = frame["lips"][f"lip{side}"]
        local = (stitches - center) @ matrix
        depth = max(depth, np.min(half - np.abs(local), axis=1).max())
        # Rest centre of the 6.85 x 15 mm strip in facing coordinates.
        rest_center = (side * (7.5 - 1000 * half[0]), 0.0, 0.0)
        origin = (center - facing) @ basis
        orientation = np.array(matrix).T @ basis

        panel, rest = PANELS[side]
        actual = coordinates(panel.data.vertices)
        if np.ptp(rest[:, 2]) > 1:
            # The final profile carries front and back explicitly.
            front, back = actual.reshape(2, -1, 3)
            area = (np.abs(rest[:, 0]) <= 7.5) & (np.abs(rest[:, 1]) <= 5.875)
            thickness = 1000 * (front - back)[area[: len(front)]] @ orientation[2]
            slide = np.abs(1000 * actual[:, 1] - rest[:, 1])
            delta = actual - (base - facing) @ basis
            axis = rot[:, 2] @ basis
            axial = delta @ axis
            radial = np.sqrt(np.maximum(0, np.einsum("ij,ij->i", delta, delta) - axial**2))
            overlap = np.minimum(5.5 - 1000 * radial, 1 - np.abs(1000 * axial - 3.2))
            layers.append((thickness.min(), slide.max(), max(0, overlap.max())))
            rest = rest.reshape(2, -1, 3).mean(axis=0)
            actual = actual.reshape(2, -1, 3).mean(axis=0)
        samples = frame.get("loads", {}).get(f"lip{side}")
        if samples:
            loaded.append(loaded_error(samples, side, rest, actual, orientation, origin, rest_center))
        core, delta = core_error(rest, actual, rest_center, orientation, origin)
        errors = np.linalg.norm(delta, axis=1)
        cloth = max(cloth, errors.max())
        normal = max(normal, np.abs(delta @ orientation[2]).max())
        tip = max(tip, errors[np.abs(rest[core, 0]) < 0.651].max())
        fixed = (np.abs(rest[:, 0]) >= 14.54) | (np.abs(rest[:, 1]) >= 10.5)
        seam = max(seam, np.linalg.norm(1000 * actual[fixed] - rest[fixed], axis=1).max())
        # The rectangular collision patch overlaps its neighbours at the bar
        # tacks. Report deviation there separately from the central lip.
        taper = (np.abs(rest[:, 1]) < 7.5) & (~core) & (np.abs(rest[:, 0]) <= 7.5)
        expected = (rest[taper] - rest_center) @ orientation + 1000 * origin
        tack = max(tack, np.linalg.norm(1000 * actual[taper] - expected, axis=1).max())
        for line, path in CORDS[side]:
            actual = coordinates(line.data.splines[0].points, 4)
            _, delta = core_error(path, actual, rest_center, orientation, origin)
            if len(delta):
                cord = max(cord, np.linalg.norm(delta, axis=1).max())
                tangential = max(tangential, np.linalg.norm(delta @ orientation[:2].T, axis=1).max())
    return cloth, cord, tip, seam, normal, tack, tangential, depth * 1000


def check_frames(frames):
    """Reset, largest point load, most spread lip, steepest fold and end."""

    def force(frame):
        return max((p[-1] for side in frame.get("loads", {}).values() for p in side), default=0)

    def spread(frame):
        pose = frame["poses"]
        return max(np.linalg.norm(np.subtract(pose[f"lip{s}"][0], pose["facing"][0])) for s in (-1, 1))

    def tilt(frame):
        _, rotation = rigid(frame["poses"]["facing"])
        return max(
            1 - rotation[:, 2] @ np.asarray(matrix)[:, 2] for _, matrix, _ in frame["lips"].values()
        )

    checks = {0, len(frames) - 1}
    for metric in (force, spread, tilt):
        checks.add(int(np.argmax(list(map(metric, frames)))))
    return checks


def audit(frames, button_tree, facing, sewing, scan=False):
    from shirt_art import update

    if not frames:
        return {}
    values, loaded, layers = [], [], []
    row = {"mesh_checks": {}}
    if scan:
        row["mesh_scan"] = {
            "frames": len(frames),
            "nonadjacent_frames": 0,
            "disc_frames": 0,
            "thread_checks": 0,
            "thread_hit_steps": [],
        }
    checks = check_frames(frames)
    for i, frame in enumerate(frames):
        update(frame["poses"])
        values.append(registration(frame, sewing[0], loaded, layers))
        if scan or i in checks:
            # Compare converted thread triangles to cloth where vertices
            # enter a lip box. Local cloth compression can separate them.
            suspect = scan and values[-1][-1] > 1e-6
            result = folds(frame, sewing if suspect else None)
            if suspect:
                row["mesh_scan"]["thread_checks"] += 1
                if result.pop("thread_pairs"):
                    row["mesh_scan"]["thread_hit_steps"].append(i)
            if i in checks:
                row["mesh_checks"][i] = result
            if scan:
                for name in ("nonadjacent", "disc"):
                    if result[name + "_pairs"]:
                        row["mesh_scan"][name + "_frames"] += 1
                        row["mesh_scan"].setdefault("first_" + name + "_step", i)
        if "rays" in frame:
            trees = [button_tree, triangles(facing.children)[0]]
            origins = [rigid(frame["poses"][name]) for name in ("button", "facing")]
            row["local_head"] = {
                width: visibility(rays, trees, origins) for width, rays in frame["rays"].items()
            }
    measurements = np.asarray(values)
    for i, key in enumerate(("cloth", "cord", "tip", "seam", "normal", "tack", "cord_tangent")):
        row[key + "_error_mm"] = float(measurements[:, i].max())
    row["thread_depth_mm"] = measurements[:, -1].tolist()
    if layers:
        thickness, slide, depth = np.asarray(layers).T
        row["min_lip_thickness_mm"] = float(thickness.min())
        row["max_tack_give_mm"] = float(slide.max())
        row["peak_fabric_in_disc_mm"] = float(depth.max())
        row["peak_fabric_step"] = int(depth.argmax() // 2)
    if loaded:
        force, error, normal = np.concatenate(loaded).T
        row["loaded_max_mm"] = float(error.max())
        row["loaded_rms_mm"] = float(np.sqrt(np.average(error**2, weights=force)))
        row["loaded_normal_rms_mm"] = float(np.sqrt(np.average(normal**2, weights=force)))
    return row


def main(source, target, scan):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine/milli_living"))
    import bpy

    bpy.ops.wm.read_factory_settings(use_empty=True)
    from artkit import frame
    from shirt_art import button, buttonhole, materials

    materials()
    button(frame("button"), 0.0, 3.2)
    facing = frame("facing")
    buttonhole(facing)
    check_shell(frame("button"))
    tree, sewing = triangles(frame("button").children_recursive)
    if sewing is None:
        raise ValueError("Missing button thread")
    rows = []
    sequences = json.loads(source.read_text())
    for i, frames in enumerate(sequences, 1):
        rows.append(audit(frames, tree, facing, sewing, scan))
        if scan and len(frames) > 1:
            print(f"Blender mesh scan {i}/{len(sequences)} ({len(frames)} frames)", flush=True)
    target.write_text(json.dumps(rows, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("target", type=Path)
    parser.add_argument("--scan", action="store_true")
    args = parser.parse_args()
    main(args.source, args.target, args.scan)
