"""S14, S16, S18, S23. The endpoints are MuJoCo tendon sites in bench mm.
Only the straight-line elastic extension is simulated. The suspended slack
below the chord and the amount gathered at the guide are a display convention.
These paths are checked against the arms independently of the tendon model.
"""

from typing import NamedTuple
import numpy as np


class Route(NamedTuple):
    geom: str
    ax: float
    end: tuple
    rest: float
    radius: float
    floor: float
    color: str
    site: str
    stay: str


ROUTES = {
    "S14": [Route("probe/strain", 3, (504, -76, 110), 182, 1, 32, "black", "strain", "support")],
    "S16": [
        Route(
            n + "/relief", 3.5, (501, 188 * s, 124), 160, 0.9, 89, color, n + "/out", n + "/support"
        )
        for n, s, color in (("positive", 1, "red"), ("common", -1, "black"))
    ],
    "S18": [
        Route(n + "/pin", 11, (484, 166 * s, 75), 155, 0.9, 57, color, n + "/out", n + "/support")
        for n, s, color in (("high", -1, "red"), ("low", 1, "black"))
    ],
    "S23": [Route("boot", 7, (491, -177, 93), 197, 0.9, 55, "navy", "probe/out", "probe/support")],
}
SEGMENTS = 28
T = np.linspace(0.0, 1.0, SEGMENTS + 1)
ARC = 4 * T * (1 - T)


def start(route, world):
    return world[:, :3] + world[:, [5, 8, 11]] * route.ax


def harness(a, r):
    # Solve the quadratic sag length by monotonic bisection on a sampled cable.
    # A balancer at the stay collects unused slack when the clearance limit
    # is active. No load is inferred from the visible slack.
    p = np.asarray(a, dtype=float).reshape(-1, 3)
    delta = np.asarray(r.end) - p
    nodes = p[:, None, :] + delta[:, None, :] * T[None, :, None]
    horizontal2 = ((delta[:, :2] / SEGMENTS) ** 2).sum(axis=1)
    target = np.maximum(np.linalg.norm(delta, axis=1), r.rest)
    low = np.zeros(len(p))
    high = np.maximum(0.0, ((p[:, 2] + r.end[2]) * 0.5 - r.floor) * 0.78)
    dz = delta[:, 2] / SEGMENTS
    for _ in range(15):
        mid = 0.5 * (low + high)
        length = np.sqrt(
            horizontal2[:, None] + (dz[:, None] - mid[:, None] * np.diff(ARC)) ** 2
        ).sum(axis=1)
        mask = length < target
        low = np.where(mask, mid, low)
        high = np.where(mask, high, mid)
    nodes[:, :, 2] -= low[:, None] * ARC
    return nodes


def project(rig):
    import bpy as b
    from .atelier import s, cable
    from .equipment import WORLD
    from .surfaces import wine, indigo

    if getattr(rig, "geometry_audit", False):
        return
    color = {"red": wine, "black": cable, "navy": indigo}
    rig.cords = []
    for r in ROUTES.get(rig.key, ()):
        q = rig.poses[:, rig.nodes[r.geom][0]]
        xyz = harness(start(r, q), r) @ np.asarray(WORLD).T * 0.1
        cu = b.data.curves.new("Lead / " + r.geom, "CURVE")
        cu.dimensions = "3D"
        cu.bevel_depth = 0.1 * r.radius
        cu.bevel_resolution = 4
        cu.use_fill_caps = True
        line = cu.splines.new("POLY")
        line.points.add(SEGMENTS)
        col = np.ones((len(q), SEGMENTS + 1, 4))
        col[:, :, :3] = xyz
        for i, pt in enumerate(line.points):
            pt.co = col[0, i]
            rig.cords.append((pt, col[:, i]))
        cu.materials.append(color[r.color])
        ob = b.data.objects.new("Flexible lead / " + r.geom, cu)
        ob["assembly"] = "tendon"
        ob["from_geom"] = r.geom
        ob["to_stay"] = r.stay
        ob["site"] = r.site
        s.collection.objects.link(ob)


def validate_plan(scene, key, ids, geometry, poses):
    checks = []
    for r in ROUTES.get(key, ()):
        ob = scene.objects.get("Flexible lead / " + r.geom)
        assert ob and ob["from_geom"] == r.geom and ob["to_stay"] == r.stay
        c = next(i for i, g in enumerate(ids) if geometry[str(g)]["name"] == r.geom)
        route = harness(start(r, poses[:, c]), r)
        assert abs(float(ob.data.bevel_depth) * 10 - r.radius) < 0.00001
        points = ob.data.splines[0].points
        assert len(points) == route.shape[1]
        checks.append((points, route))
    return checks
