"""Sectioned inspection views of *copied* mesh data at a registered control tick.

These plates are explanatory cutaways. They are not fed to a controller or scorer.
Stations use the same centimetre coordinates as the full laboratory renders.
"""

import argparse
import json
from pathlib import Path
from hashlib import sha256
from .photo import Rig, os
from .atelier import Vector, area, b, bm, box, mat, now, point, s, steel


def bisect(o, plane, normal, matl):
    if o.type != "MESH":
        raise TypeError(o.name)
    geo = bm.new()
    geo.from_mesh(o.data)
    geo.transform(o.matrix_world)
    values = [(v.co - Vector(plane)).dot(Vector(normal)) for v in geo.verts]
    if min(values) > 1.0e-5:
        o.hide_render = True
        geo.free()
        return 0
    if max(values) < -1.0e-5:
        geo.free()
        return 0
    result = bm.ops.bisect_plane(
        geo,
        geom=geo.verts[:] + geo.edges[:] + geo.faces[:],
        dist=0.000002,
        plane_co=plane,
        plane_no=normal,
        clear_outer=True,
    )
    edges = [
        x
        for x in result["geom_cut"]
        if isinstance(x, bm.types.BMEdge) and x.is_valid and len(x.link_faces) == 1
    ]
    idx = len(o.data.materials)
    o.data.materials.append(matl)
    count = 0
    if len(edges) > 2:
        cap = bm.ops.triangle_fill(
            geo, edges=edges, use_beauty=True, use_dissolve=False, normal=normal
        )
        for face in cap["geom"]:
            if isinstance(face, bm.types.BMFace):
                face.material_index = idx
                face.smooth = False
                count += 1
    geo.transform(o.matrix_world.inverted())
    geo.to_mesh(o.data)
    geo.free()
    o.data.update()
    return count


def reveal(rig, view):
    exposed = mat("Cut steel", "90ABB0", 0.68, 0.345, 33)
    gold = mat("Rotor section", "E2AD58", 0.63, 0.32, 44)
    hard = mat("Hard anodise section", "3B5360", 0.49, 0.34, 41)
    stone = mat("Machined surface", "B0B7BD", 0.49, 0.46, 97)
    k = rig.key
    parts = []
    for col, o in rig.items.items():
        n = rig.names[col]
        show = False
        if k == "S01":
            show = n in (
                "s01_visual0",
                "s01_visual1",
                "s01_visual2",
                "s01_visual4",
                "s01_visual5",
                "s01_visual11",
                "s01_cap",
            )
        if k == "S05":
            show = n.startswith("A/") and n not in ("A/foot", "A/mounting_plate")
            if view == "points" and n.startswith(("A/stand", "A/fixed_", "A/plate")):
                show = False
        if k == "S26":
            show = n.startswith(
                (
                    "bed/visual",
                    "bolt/",
                    "weight/",
                    "guide/",
                    "Base/visual",
                    "Top/visual",
                    "display/",
                    "tare/",
                )
            )
        if k == "S11":
            show = (
                n.startswith(
                    (
                        "s11_ruby_ball",
                        "s11_grip",
                        "s11_cone",
                        "s11_granite",
                        "s11_spindle",
                        "s11_socket",
                        "s11_block_view",
                        "s11_stem",
                        "s11_feeler",
                        "s11_tip",
                        "s11_probe",
                        "s11_contact",
                        "s11_measuring",
                        "s11_nose",
                        "s11_bottom",
                    )
                )
                and n != "s11_granite_hit"
            )
        o.hide_render = not show
        if show:
            parts.append(n)
    print("included", parts, flush=True)
    cuts = {}
    if k == "S01":
        # Physical ball centre line through the plunger sleeve. No invented spring mesh.
        plane = tuple(rig.byname["s01_cap"].matrix_world.translation)
        for n in parts:
            o = rig.byname[n]
            if n == "s01_cap":
                o.data.materials[0] = steel
                o.data.polygons.foreach_set("use_smooth", [True] * len(o.data.polygons))
                continue
            m = gold if n == "s01_visual11" else (hard if n == "s01_visual0" else exposed)
            cuts[n] = bisect(o, plane, (0, -1, 0), m)
        target = (-2.8, 39.28, 12.38)
        eye = (-3.07, 31.0, 12.5)
        width = 1.869
        if view == "axis":
            eye = (-6.0, 25.0, 15.08)
            target = (-2.8, 39.21, 12.854)
            width = 6.38
    elif k == "S26":
        from .transducer import beam

        beam()
        for n in parts:
            if n in ("Base/visual", "Top/visual"):
                cuts[n] = bisect(
                    rig.byname[n],
                    (-3.73, 35.0, 2.0),
                    (-1, 0, 0),
                    hard if n.startswith("Base") else stone,
                )
            if view == "beam" and n.startswith(
                ("Base", "Top", "tare", "display", "guide", "weight")
            ):
                rig.byname[n].hide_render = True
        target = (-2.8, 35.83, 2.29)
        eye = (-51.0, 29.5, 5.21)
        width = 15.51 if view == "beam" else 19.52
        if view != "beam":
            target = (-2.8, 35.0, 3.65)
    elif k == "S05":
        target = (10.48, 37.57, 15.08)
        eye = (7.0, 25.57, 17.45) if view == "points" else (15.1, 24.32, 20.0)
        width = 8.85 if view == "points" else 9.31
    else:
        target = (-2.6, 35.0, 2.89)
        eye = (-1.76, 18.0, 3.54)
        width = 1.98
    return dict(target=target, eye=eye, width=width, included=parts, section_triangles=cuts)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("width", type=int)
    parser.add_argument("samples", type=int)
    parser.add_argument("views", nargs="+")
    a = parser.parse_args()
    s.render.resolution_x = a.width
    s.render.resolution_y = round(a.width * 9 / 16)
    s.render.resolution_percentage = 100
    s.render.image_settings.file_format = "PNG"
    s.render.image_settings.color_mode = "RGB"
    s.cycles.samples = a.samples
    from .device import configure

    backend = configure(b, s)
    s.cycles.seed = 903
    s.render.threads = int(os.environ.get("THREADS", "4"))
    a.out.mkdir(exist_ok=True, parents=True)
    rig = Rig(a.root)
    cam = b.data.objects.new("Inspection orthographic", b.data.cameras.new("Section"))
    s.collection.objects.link(cam)
    s.camera = cam
    cam.data.type = "ORTHO"
    cam.data.clip_start = 0.007
    s.view_settings.exposure = -0.29
    saved = {o: o.data for o in rig.items.values()}
    for view in a.views:
        key, event = view.split("=")
        for o in rig.items.values():
            o.data = saved[o].copy()
            o.hide_render = False
        tick = rig.apply(event)
        start = now()
        q = reveal(rig, key)
        target = Vector(q["target"])
        eye = Vector(q["eye"])
        w = q["width"]
        cam.location = eye
        point(cam, target)
        cam.data.ortho_scale = w
        Q = cam.rotation_euler.to_matrix()
        back = mat("Graphite velvet", "213136", 0.12, 0.85, 31)
        box(
            target + Q @ Vector((0, 0, -w * 2.1)),
            (6 * w, 6 * w, 0.15),
            back,
            0.039,
            cam.rotation_euler,
        )
        for pos, dim, power, color in [
            ((-1.28, 0.74, 1.391), (0.891, 0.067), 49.0, "FFF3DE"),
            ((1.3, 0.745, 1.56), (0.09, 1.1), 45.0, "B0DAF0"),
            ((0, 0.944, -0.29), (0.944, 0.154), 33.0, "D8E3ED"),
            ((0.05, -0.81, 1.56), (1.1, 0.712), 14.0, "CCDEEF"),
            ((-0.263, 0.78, 1.66), (0.416, 1.3), 13.0, "F8E7D2"),
        ]:
            area(
                target + Q @ (Vector(pos) * w),
                target,
                tuple(x * w for x in dim),
                power * w * w,
                color,
            )
        path = (a.out / (view + ".png")).resolve()
        s.render.filepath = str(path)
        b.ops.render.render(write_still=True)
        data = dict(
            **q,
            key=rig.key,
            view=view,
            tick=tick,
            state=rig.ep["state"],
            physics=rig.ep["physics"],
            action=rig.ep["action"],
            render="Cycles " + b.app.version_string,
            samples=a.samples,
            backend=backend,
            pixel_width=a.width,
            pixel_height=s.render.resolution_y,
            measurements=rig.measure,
            time=tick / 50,
            event=event,
            file_sha256=sha256(path.read_bytes()).hexdigest(),
        )
        path.with_suffix(".json").write_text(json.dumps(data, indent=2) + "\n")
        for o in list(s.collection.objects):
            if o.name not in start:
                b.data.objects.remove(o, do_unlink=True)
        for o in saved:
            me = o.data
            o.data = saved[o]
            b.data.meshes.remove(me)
        print("saved", view, flush=True)


if __name__ == "__main__":
    main()
