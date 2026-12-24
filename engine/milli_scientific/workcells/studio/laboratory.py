"""Laboratory dressing and as-installed evidence groups."""

from .architecture import room
from .mounts import bench_drives, camera_support
from .service import stations
from .cases import case, tray
from .instruments import fittings
from .records import paperwork
import bpy as b


def install(group, fn, *args):
    start = set(b.data.objects)
    fn(*args)
    for o in set(b.data.objects) - start:
        if "assembly" not in o:
            o["assembly"] = group


def dress(rig):
    if rig.key not in ("S01", "S05", "S11", "S26"):
        from .edition import full

        return full(rig)
    install("machine", fittings, rig)
    if rig.key in ("S11", "S26"):
        install("case", case, rig.key)
    if rig.key == "S05":
        install("case", tray)
    install("register", paperwork, rig.key)
    install("mount", camera_support, rig)
    install("mount", bench_drives, rig)
    install("station", stations, rig.key)
    room(rig.key)
    from .finishing import finish_scene

    finish_scene()
