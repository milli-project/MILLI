"""Check actual Blender room mesh extents without rendering or loading policy data.

Run with engine/optics/cpu/bin/python tools/check_living_support.py.
"""
from pathlib import Path
import sys

import bpy
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "engine/milli_living"))

import artkit
from interior import palette, interior
from rooms_art import build
from workpiece_context import worktop, structure
from workpiece_detail import _panes


def bounds(obj):
    z = [(obj.matrix_world @ Vector(pt)).z * 1000. for pt in obj.bound_box]
    return min(z), max(z)


def close(value, expected):
    if abs(value - expected) > .002:
        raise ValueError(f"{value} versus {expected}")


def check(category, mast):
    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    artkit.MATS.clear()
    artkit.RGB.clear()
    artkit.ROOTS.clear()
    artkit.MAST_CUTOUT = mast
    palette()
    residential = category not in ("desk", "photo")
    cfg = dict(category=category, layout={}, seed=4)
    if residential:
        cfg["product"] = category
        build(cfg)
        _panes()
    else:
        interior(cfg)
    worktop(category)
    structure(cfg)
    bpy.context.view_layer.update()
    objects = list(artkit.SCENE.objects)
    if residential:
        panes = [o for o in objects if o.name.startswith("Daylight pane")]
        close(len(panes), 4)
        close(sum(o.data.energy for o in panes), 21.1)
        for pane in panes:
            x, y, z = pane.location * 1000.
            close(abs(y), 873.)
            close(min(abs(x-332.5), abs(x-683.5)), 0.)
            close(min(abs(z-271.), abs(z-877.5)), 0.)
            if pane.data.size*1000. > 319. or pane.data.size_y*1000. > 607.:
                raise ValueError("Window bars obstruct the emitters")
    lounge = category == "remote"
    material = artkit.MATS["oak" if residential else "ash"]
    legs = [o for o in objects if o.active_material == material and 640 < o.dimensions.z*1000 < 730]
    close(len(legs), 4)
    floor = -732.5
    support = floor
    if lounge:
        rug, = (o for o in objects if o.active_material == artkit.MATS["rug"])
        low, support = bounds(rug)
        close(low, floor)
        feet = [o for o in objects if o.active_material == material and 75 < o.dimensions.z*1000 < 77]
        close(len(feet), 4)
        for foot in feet:
            low, high = bounds(foot)
            close(low, support)
            close(high, -639.5)
    top = -2.8 if category == "photo" else 0.
    bottom = top - (34. if category in ("remote", "bottle") else 32.)
    boards = [o for o in objects if o.type == "MESH" and abs(bounds(o)[1] - top) < .002
              and abs(bounds(o)[0] - bottom) < .002]
    close(len(boards), 4 if mast and category != "photo" else 1)
    for leg in legs:
        low, high = bounds(leg)
        close(low, support)
        close(high, bottom)
    print(category, "split" if mast else "whole", "OK")


if __name__ == "__main__":
    for name in ("desk", "photo", "cabinet", "remote", "shirt", "bottle"):
        for split in (False, True):
            check(name, split)
