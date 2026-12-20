"""Open packed benchmark scenes from a fresh Blender process. No construction imports."""

from pathlib import Path
from hashlib import sha256
import argparse
import json
from .runtime import os
import bpy as b
import numpy as np
from .lcd import segments
from .spot import spot_state

BASIS = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def same(condition, explanation):
    if not condition:
        raise ValueError(explanation)


def read(root, folder):
    info = json.loads((root / "frames.json").read_text())
    package = json.loads((folder / "package.json").read_text())
    key = info["key"]
    archive = folder / (key + ".blend")
    same(sha256(archive.read_bytes()).hexdigest() == package["sha256"], "changed archive")
    b.ops.wm.open_mainfile(filepath=str(archive.resolve()), load_ui=False, use_scripts=False)
    scene = b.context.scene
    same(scene["study"] == key and scene.frame_start == 1, "incorrect scene")
    same(scene.frame_end == info["events"]["final"] + 1 and scene.render.fps == 50, "timeline")
    for field in ("state", "physics", "action"):
        same(info[field] == scene["sha256_" + field] == package[field], field)
    for f in b.data.fonts:
        if f.filepath and f.filepath != "<builtin>" and f.name != "Bfont":
            same(f.packed_file is not None, "external font " + f.filepath)
    for f in b.data.images:
        if f.source == "FILE":
            same(f.packed_file is not None, "external image " + f.filepath)
    return scene, info, package


def validate(root, folder, stride=1):
    s, info, package = read(root, folder)
    with np.load(root / "poses.npz") as f:
        poses = f["world"]
        ids = f["geom"]
        ticks = f["tick"]
    geo = json.loads((root / "geometry.json").read_text())
    same(np.array_equal(ticks, np.arange(s.frame_end)), "pose order")
    objects = {int(o["milli_geom"]): o for o in s.objects if "milli_geom" in o}
    cameras = {o["name"]: o for o in s.objects if o.type == "CAMERA" and o.get("type") == "rgb"}
    spots = [o for o in s.objects if "aperture_spot" in o]
    lcd = {
        geo[str(i)]["name"]: o for i, o in objects.items() if geo[str(i)]["name"].startswith("LCD/")
    }
    if info["key"] == "S26":
        same(len(lcd) == 36, "LCD inventory")
    if info["key"] == "S05":
        same(len(spots) == 2, "missing spot")
    panel = {
        geo[str(i)]["name"]: o
        for i, o in objects.items()
        if geo[str(i)]["name"].startswith("segment/")
    }
    if info["key"] in ("S04", "S16", "S25"):
        same(len(panel) == {"S04": 49, "S16": 28, "S25": 21}[info["key"]], "segment count")
    ports = {}
    for mat in b.data.materials:
        nt = mat.node_tree
        if not nt or "milli_port" not in nt:
            continue
        n = nt["milli_port"]
        source = json.loads((root / "ports" / (n + ".json")).read_text())
        same(info["state"] == source["state"], "optic simulation state")
        nx, ny = source["atlas"]
        images = [q.image for q in nt.nodes if q.type == "TEX_IMAGE"]
        same(len(images) == 1 and images[0].packed_file is not None, n + " unpacked")
        same(sha256(images[0].packed_file.data).hexdigest() == source["image"], "instrument file")
        ports[n] = (nt.nodes["Measurement phase"].inputs[1], source)
    indices = [int(np.flatnonzero(ids == i)[0]) for i in objects]
    same(len(indices) == len(objects) and len(indices) > 90, "archive composition")
    from . import heightface

    index_rings = heightface.check_plan(s, info)
    from .flex import validate_plan

    cords = validate_plan(s, info["key"], ids, geo, poses)
    levelling = None
    if info["key"] == "S30":
        from . import levelling_check

        levelling = levelling_check.plan(s, geo, ports)
    rotor = None
    if info["key"] == "S29":
        from . import inertia_check

        rotor = inertia_check.plan(s, geo)
    ir_gate = None
    if info["key"] == "S28":
        from . import photogate_check

        ir_gate = photogate_check.plan(s, ids, geo)
    mass_scale = None
    if info["key"] == "S27":
        from . import balance_check

        mass_scale = balance_check.plan(s)
    press_audit = None
    winding = []
    if info["key"] == "S25":
        from . import press_check, springpath

        press_audit = press_check.plan(s, geo, ids)
        winding = [springpath.plan(s, ids, geo, poses)]
    peak_winding = 0.0
    paths = [o for o in s.objects if "kelvin_path" in o]
    lamps = [o for o in s.objects if "contact_lamp" in o]
    if info["key"] == "S18":
        names = {side + "/" + leg for side in ("low", "high") for leg in ("sense", "source")}
        same(
            len(paths) == 8 and len(lamps) == 4 and {o["contact_lamp"] for o in lamps} == names,
            "Kelvin LEDs",
        )
        same(
            {(o["kelvin_path"], o["closed"]) for o in paths}
            == {(n, state) for n in names for state in (0, 1)},
            "four current and voltage paths",
        )
    inclinometers = [o for o in s.objects if "inclinometer_index" in o]
    if info["key"] == "S24":
        same({o["inclinometer_index"] for o in inclinometers} == set(range(6)), "angle fields")
        (slip_dial,) = [o for o in s.objects if "inclination_pointer" in o]
    ect = [o for o in s.objects if "ect_index" in o]
    if info["key"] == "S23":
        same({o["ect_key"] for o in ect} == {"left", "right", "y"}, "shoe channels")
        (cursor,) = [o for o in s.objects if "ect_origin" in o]
    contacts = [o for o in s.objects if "bridge_closed" in o]
    if info["key"] == "S19":
        same(sorted(o["bridge_closed"] for o in contacts) == [0, 1], "bridge contact flags")
    buttons = [o for o in s.objects if "tip_switch" in o]
    if info["key"] == "S14":
        same(len(buttons) == 2, "two seating legends")
    totals = [o for o in s.objects if "turn_counter" in o]
    if info["key"] == "S13":
        same(len(totals) == 1, "one turn counter")
    peak_flex = peak_total = 0.0
    peak_pos = peak_q = peak_lens = peak_spot = 0.0
    samples = sorted(set(range(0, len(ticks), stride)) | set(info["events"].values()))
    for tick in samples:
        s.frame_set(1 + tick)
        obs = info["observations"][str(tick)]
        data = obs["data"]
        if levelling:
            levelling_check.check(levelling, tick, data, BASIS)
        if rotor:
            inertia_check.check(rotor, tick, data, BASIS)
        if ir_gate:
            photogate_check.check(ir_gate, tick, data, poses, BASIS)
        if mass_scale:
            balance_check.check(mass_scale, tick, data)
        if press_audit:
            press_check.check(press_audit, poses, tick, data, BASIS)
            for pts, route in winding:
                p = np.array([pt.co[:3] for pt in pts])
                peak_winding = max(
                    peak_winding, float(np.linalg.norm(10 * p @ BASIS - route[tick], axis=1).max())
                )
                same(peak_winding < 0.001, ("winding registration", tick, peak_winding))
        if index_rings:
            heightface.check(index_rings, tick)
        if inclinometers:
            word = format(round(data["q"], 3) + 0.0, "06.3f")
            same(
                all(o.hide_render == o.hide_viewport for o in inclinometers),
                ("angle viewport", tick),
            )
            actual = sorted(
                (o["inclinometer_index"], o.data.body) for o in inclinometers if not o.hide_render
            )
            same(list(enumerate(word)) == actual, ("tilt", tick, actual, word))
            M = np.asarray(slip_dial.matrix_world)
            a = np.rad2deg(np.arctan2(M[2, 0], M[1, 0]))
            same(abs(a - data["q"]) < 0.00015, ("index needle", tick, a, data["q"]))
        if ect:
            same(all(o.hide_render == o.hide_viewport for o in ect), ("scan viewport", tick))
            for k, fmt in (("left", ".2f"), ("right", ".2f"), ("y", "+06.1f")):
                actual = sorted(
                    (o["ect_index"], o.data.body)
                    for o in ect
                    if o["ect_key"] == k and not o.hide_render
                )
                same(
                    actual == list(enumerate(format(data[k], fmt))),
                    ("shoe reading", tick, k, actual),
                )
            same(
                cursor.hide_render == cursor.hide_viewport == (abs(data["y"]) > 102),
                ("scan range", tick),
            )
            delta = np.asarray(cursor.location) - np.array(cursor["ect_origin"])
            same(
                np.max(np.abs(delta - np.array([-0.06 * data["y"], 0.0, 0.0]))) < 3e-5,
                ("scan encoder", tick),
            )
        for o in paths:
            live = data[o["kelvin_path"]] > 0.025
            same(
                o.hide_viewport == o.hide_render == (int(live) != o["closed"]),
                ("contact flag", tick, o.name),
            )
        for o in lamps:
            same(
                o.hide_render == o.hide_viewport == (data[o["contact_lamp"]] <= 0.025),
                ("contact light", tick, o.name),
            )
        for o in contacts:
            same(
                o.hide_viewport
                == o.hide_render
                == (int(data["touch"] > 0.015) != o["bridge_closed"]),
                ("bridge contact", tick),
            )
        if buttons:
            same(
                [o["tip_switch"] for o in buttons if not o.hide_render]
                == [int(data["tip"] > 0.17)],
                ("seat switch", tick),
            )
        for points, path in cords:
            p = np.array([pt.co[:3] for pt in points])
            peak_flex = max(
                peak_flex, float(np.linalg.norm(10 * p @ BASIS - path[tick], axis=1).max())
            )
            same(peak_flex < 0.001, ("cable registration", tick, peak_flex))
        for total in totals:
            from mathutils import Quaternion

            rel = (
                Quaternion(total["index_zero"]).inverted() @ total.rotation_quaternion
            ).to_matrix()
            got = np.arctan2(rel[1][0], rel[0][0])
            err = got + np.pi * 0.2 * data[total["turn_counter"]]
            peak_total = max(peak_total, abs(float(np.angle(np.exp(1j * err)))) * 5 / np.pi)
            same(peak_total < 0.0001, ("totalizer", tick, peak_total))
        xyz = poses[tick, indices, :3] @ BASIS.T
        angles = BASIS @ poses[tick, indices, 3:].reshape(-1, 3, 3)
        # Blender elides the world-matrix evaluation of disabled objects. For an
        # unlit, unparented LCD segment its local matrix is the world matrix.
        # Display visibility is compared separately to the measured load below.
        matrices = np.array(
            [
                np.asarray(
                    (
                        obj.matrix_basis
                        if obj.parent is None
                        else obj.parent.matrix_world @ obj.matrix_parent_inverse @ obj.matrix_basis
                    )
                    if obj.hide_viewport
                    else obj.matrix_world
                )
                for obj in objects.values()
            ]
        )
        delta = np.linalg.norm(matrices[:, :3, 3] * 10.0 - xyz, axis=1)
        rotation = np.max(np.abs(matrices[:, :3, :3] - angles), axis=(1, 2))
        peak_pos = max(peak_pos, float(delta.max()))
        peak_q = max(peak_q, float(rotation.max()))
        if delta.max() > 0.003 or rotation.max() > 3.0e-5:
            i = delta.argmax() if delta.max() > 0.003 else rotation.argmax()
            raise ValueError(
                (tick, list(objects.values())[i].name, "registered mismatch", delta[i], rotation[i])
            )
        for k in obs["cameras"]:
            cam = cameras[k["name"]]
            M = np.asarray(cam.matrix_world)
            peak_lens = max(
                peak_lens, float(np.linalg.norm(M[:3, 3] * 10.0 - 1000.0 * BASIS @ k["xyz"]))
            )
            same(
                np.max(abs(M[:3, :3] - BASIS @ k["R"])) < 0.00003,
                ("camera rotation", tick, k["name"], M[:3, :3], BASIS @ k["R"]),
            )
            same(abs(cam.data.lens * 640 / 36 - k["K"][0]) < 0.001, "camera lens")
        for port, (skt, src) in ports.items():
            i = src["frame"][tick]
            nx, ny = src["atlas"]
            seek = np.array(((i % nx) / nx, 1 - (i // nx + 1) / ny, 0.0))
            same(np.max(abs(np.asarray(skt.default_value) - seek)) < 2e-6, ("stream", port, tick))
        if panel:
            if info["key"] == "S04":
                value = "%07d" % round(1.0e6 * data["power"])
            elif info["key"] == "S16":
                value = "0004" if data["correct0"] > 0.06 and data["correct1"] > 0.06 else " OL "
            else:
                value = "%03d" % min(999, round(100 * round(max(0.0, data["signal"]), 2)))
            bars = (
                "abcdef",
                "bc",
                "abdeg",
                "abcdg",
                "bcfg",
                "acdfg",
                "acdefg",
                "abc",
                "abcdefg",
                "abcdfg",
            )
            want = {
                str(i) + q
                for i, c in enumerate(value)
                if c != " "
                for q in (bars[int(c)] if c.isdigit() else {"O": "abcdef", "L": "def"}[c])
            }
            if info["key"] == "S16":
                decimal = next(
                    o for j, o in objects.items() if geo[str(j)]["name"] == "meter/decimal"
                )
                same(
                    decimal.hide_viewport == decimal.hide_render == ("L" in value),
                    ("DMM decimal mismatch", tick),
                )
            same(all(o.hide_viewport == o.hide_render for o in panel.values()), "visibility")
            same(
                want == {n.split("/")[-1] for n, o in panel.items() if not o.hide_render},
                ("segment mismatch", tick),
            )
        if lcd:
            letters = segments(data["weigh"])
            same(all(o.hide_viewport == o.hide_render for o in lcd.values()), "ambiguous display")
            same(
                {name for name, o in lcd.items() if not o.hide_render} == letters,
                f"LCD differs at {tick}",
            )
        if spots:
            p, hidden = spot_state(data)
            for o in spots:
                peak_spot = max(peak_spot, float(np.linalg.norm((np.asarray(o.location) - p) * 10)))
                same(bool(o.hide_render) == bool(hidden), f"beam at {tick}")
    same(peak_lens < 0.003 and peak_spot < 0.003, "sensor or beam")
    result = dict(
        valid=True,
        key=info["key"],
        state=info["state"],
        sha256=package["sha256"],
        frames=len(samples),
        registered_shapes=len(indices),
        cameras=list(cameras),
        max_center_error_mm=peak_pos,
        max_rotation_element_error=peak_q,
        max_camera_error_mm=peak_lens,
        max_spot_error_mm=peak_spot,
        verified_display_ticks=len(samples)
        if lcd
        or spots
        or panel
        or ports
        or totals
        or buttons
        or lamps
        or contacts
        or index_rings
        or ect
        or inclinometers
        or rotor
        else 0,
        streams=sorted(ports),
        reset_ring=bool(index_rings),
        probe_switch=bool(buttons),
        contact_lights=len(lamps),
        scanner_fields=3 if ect else 0,
        paired_angles=bool(inclinometers),
        segments=len(panel),
        flexible_leads=len(cords),
        max_lead_mm=peak_flex,
        turn_counters=len(totals),
        max_counter_mm=peak_total,
        level_mechanism=levelling[-1] if levelling else None,
        mass_rotor=rotor[-1] if rotor else None,
        ir_gate=ir_gate[-1] if ir_gate else None,
        balance_marks=mass_scale[1] if mass_scale else None,
        cad_drive=press_audit[-1] if press_audit else None,
        continuous_helix=bool(winding),
        max_helix_registration_mm=peak_winding,
    )
    print("archive verification", result, flush=True)
    (folder / f"checked-{stride}.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


def survey_camera(scene, name, design):
    """Optional still/film camera on the verified archive. No changes to its objects."""
    from mathutils import Vector

    item = b.data.objects.get("Survey / " + name)
    if item is not None:
        return item
    source = b.data.objects["View / hero"]
    event, p, t, lens, n = design
    item = source.copy()
    item.data = source.data.copy()
    item.name = "Survey / " + name
    item.location = p
    item.rotation_euler = (Vector(t) - item.location).to_track_quat("-Z", "Y").to_euler()
    item.data.lens = lens
    item.data.dof.aperture_fstop = n
    item.data.dof.focus_distance = (Vector(t) - item.location).length
    item["event"] = event
    scene.collection.objects.link(item)
    return item


def render(root, folder, dest, views, width, samples, adaptive, skip):
    s, ep, package = read(root, folder)
    from .device import configure

    backend = configure(b, s)
    dest.mkdir(parents=True, exist_ok=True)
    s.render.threads_mode = "FIXED"
    s.render.threads = int(os.environ.get("THREADS", "5"))
    s.render.use_persistent_data = True
    denoiser = os.getenv("MILLI_CYCLES_DENOISER", "")
    if denoiser:
        s.cycles.denoiser = denoiser
    s.cycles.samples = samples
    s.cycles.use_adaptive_sampling = adaptive
    s.cycles.adaptive_threshold = 0.025
    s.cycles.seed = 519
    s.render.image_settings.file_format = "PNG"
    s.render.image_settings.color_mode = "RGB"
    s.render.image_settings.color_depth = "8"
    s.render.resolution_percentage = 100
    s.render.resolution_x = width
    s.render.resolution_y = round(width * 9.0 / 16.0)
    survey = json.loads(Path(__file__).with_name("survey.json").read_text()).get(ep["key"], {})
    for view in views:
        name, _, event = view.partition("=")
        if name.startswith("rgb-"):
            name = name[4:]
            s.camera = b.data.objects["RGB / " + name]
            s.render.resolution_x = 640
            s.render.resolution_y = 480
        else:
            s.camera = (
                survey_camera(s, name, survey[name])
                if name in survey
                else b.data.objects["View / " + name]
            )
            s.render.resolution_x = width
            s.render.resolution_y = round(width * 9.0 / 16.0)
        if not event:
            event = s.camera["event"]
            if not event.isdigit() and event not in ep["events"]:
                event = "final"
        tick = int(event) if event.isdigit() else ep["events"][event]
        if not 0 <= tick < s.frame_end:
            raise ValueError(view)
        s.frame_set(tick + 1)
        file = (dest / (view + ".png")).resolve()
        meta = file.with_suffix(".json")
        if skip and file.is_file() and meta.is_file():
            r = json.loads(meta.read_text())
            if (
                r.get("denoiser", "") == denoiser
                and r.get("survey") == survey.get(name)
                and (
                    r["state"],
                    r["archive"],
                    r["tick"],
                    r["width"],
                    r["samples"],
                    r["adaptive"],
                    r["file_sha256"],
                )
                == (
                    ep["state"],
                    package["sha256"],
                    tick,
                    s.render.resolution_x,
                    samples,
                    adaptive,
                    sha256(file.read_bytes()).hexdigest(),
                )
            ):
                continue
        s.render.filepath = str(file)
        b.ops.render.render(write_still=True)
        proof = dict(
            key=ep["key"],
            denoiser=denoiser,
            survey=survey.get(name),
            view=view,
            event=event,
            tick=tick,
            time=tick / 50.0,
            state=ep["state"],
            action=ep["action"],
            physics=ep["physics"],
            archive=package["sha256"],
            samples=samples,
            width=s.render.resolution_x,
            height=s.render.resolution_y,
            adaptive=adaptive,
            camera=s.camera.name,
            render="Cycles " + b.app.version_string,
            backend=backend,
            measurements=ep["observations"][str(tick)]["data"],
            file_sha256=sha256(file.read_bytes()).hexdigest(),
        )
        meta.write_text(json.dumps(proof, indent=2) + "\n")
        print("saved", view, tick, flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("root", type=Path)
    p.add_argument("folder", type=Path)
    p.add_argument("--check", type=int, help="verify each Nth frame, including every event")
    p.add_argument("--render", type=Path)
    p.add_argument("--views", nargs="+")
    p.add_argument("--width", type=int, default=2400)
    p.add_argument("--samples", type=int, default=48)
    p.add_argument("--fixed", action="store_true")
    p.add_argument("--skip", action="store_true")
    a = p.parse_args()
    if a.check:
        validate(a.root, a.folder, a.check)
    if a.render:
        render(
            a.root, a.folder, a.render, a.views or ["hero"], a.width, a.samples, not a.fixed, a.skip
        )
    if not a.check and not a.render:
        p.error("use --check or --render")


if __name__ == "__main__":
    main()
