"""Measured replay bindings for MILLI Scientific, 26 additional experiments."""

import numpy as np
from .cards import lab
from .atelier import b
from .service import thermostat, wallchart, bench_tag
from .mounts import camera_support, bench_drives
from .laboratory import install
from .architecture import room
from .records import paperwork
from .finishing import finish_scene


def segment_set(key, d):
    if key == "S04":
        value = f"{round(1e6 * d['power']):07d}"
    elif key == "S16":
        if min(d["correct0"], d["correct1"]) <= 0.06:
            return {f"1{c}" for c in "abcdef"} | {f"2{c}" for c in "def"}
        value = "0004"
    elif key == "S25":
        value = f"{min(999, round(round(max(0.0, d['signal']), 2) * 100)):03d}"
    else:
        return set()
    digit = (
        "abcdef",
        "bc",
        "abged",
        "abgcd",
        "fgbc",
        "afgcd",
        "afgecd",
        "abc",
        "abcdefg",
        "abcdfg",
    )
    return {str(i) + a for i, x in enumerate(value) if x.isdigit() for a in digit[int(x)]}


def prepare(rig):
    rig.channels = []
    rig.readings = [rig.ep["observations"][str(t)]["data"] for t in rig.ticks]
    if rig.key in ("S04", "S16", "S25"):
        lit = [segment_set(rig.key, d) for d in rig.readings]
        for n, obj in rig.byname.items():
            if n.startswith("segment/"):
                show(rig, obj, [n.rsplit("/", 1)[1] in row for row in lit])


def variable(rig, obj, prop, values, hold=False):
    assert len(values) == len(rig.ticks)
    rig.channels.append((obj, prop, values, hold))


def show(rig, obj, visible):
    hidden = [not v for v in visible]
    for prop in ("hide_render", "hide_viewport"):
        variable(rig, obj, prop, hidden, True)


def sync(rig):
    if getattr(rig, "cords", []):
        i = int(np.searchsorted(rig.ticks, rig.tick))
        for pt, rows in rig.cords:
            pt.co = rows[i]
    if hasattr(rig, "sockets"):
        i = int(np.searchsorted(rig.ticks, rig.tick))
        for socket, rows in rig.sockets:
            socket.default_value = rows[i]
    if rig.channels:
        i = int(np.searchsorted(rig.ticks, rig.tick))
        for o, k, v, _ in rig.channels:
            setattr(o, k, v[i])


def bake(rig, channel):
    for pt, rows in getattr(rig, "cords", []):
        channel(pt.id_data, pt.path_from_id("co"), rows)
    for socket, rows in getattr(rig, "sockets", []):
        channel(socket.id_data, socket.path_from_id("default_value"), rows, True)
    for obj, k, v, h in rig.channels:
        channel(obj, k, v, h)


def placards(key, replace_room=False):
    if not replace_room:
        thermostat(55.8 if lab(key) != 1 else 48.7)
        wallchart((-32.0, -21.0, -6.0, -10.0, -24.0, -12.0)[lab(key)], key)
    bench_tag(key)


def parts(rig):
    if rig.key == "S30":
        from .levelling import levelling

        return levelling(rig)
    if rig.key == "S29":
        from .inertia import inertia

        return inertia(rig)
    if rig.key == "S28":
        from .photogate import pendulum

        return pendulum(rig)
    if rig.key == "S27":
        from .balance import balance

        return balance(rig)
    if rig.key == "S25":
        from .press import stand

        return stand(rig)
    if rig.key == "S24":
        from .slip import slip

        return slip(rig)
    if rig.key == "S23":
        from .eddy import eddy

        return eddy(rig)
    if rig.key == "S22":
        from .tension import tensile

        return tensile(rig)
    if rig.key == "S21":
        from .structure import bending

        return bending(rig)
    if lab(rig.key) == 3:
        from .electronics import tester

        if rig.key == "S16":
            return tester(rig)
        if rig.key == "S17":
            from .oscilloscope import wire_coupon

            return wire_coupon(rig)
        if rig.key == "S18":
            from .contacts import clips

            return clips(rig)
        if rig.key == "S19":
            from .metre import metre

            return metre(rig)
        if rig.key == "S20":
            from .oscilloscope import compensate

            return compensate(rig)
    if lab(rig.key) == 2:
        from .dimensions import metrology

        return metrology(rig)
    if lab(rig.key) == 1:
        from .microscopic import microscope

        return microscope(rig)
    if rig.key in ("S04", "S06"):
        from .lightlab import analyzer, focus

        return {"S04": analyzer, "S06": focus}[rig.key](rig)
    if rig.key in ("S02", "S03"):
        from .spectral import compartment, pillar

        return {"S02": compartment, "S03": pillar}[rig.key](rig)


def full(rig, *, replace_room=False):
    prepare(rig)
    install("machine", parts, rig)
    from .flex import project

    project(rig)
    if rig.key == "S25":
        from .springpath import project as winding
        from .press import spring

        winding(rig, spring)
    install("register", paperwork, rig.key)
    install("mount", camera_support, rig)
    install("mount", bench_drives, rig)
    install("station", placards, rig.key, replace_room)
    from .readers import controller

    install("station", controller, rig)
    from .accessories import accessories

    install("case", accessories, rig)
    room(rig.key, replace_room=replace_room)
    finish_scene()
    rig.aux.append(sync)
    sync(rig)
    b.context.view_layer.update()
