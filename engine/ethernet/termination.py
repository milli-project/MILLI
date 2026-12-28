"""Closed-end, single-row 8P8C termination. Coordinates in plug-local mm.

The eight contacts follow the collision model. Pair lay and the fan-out inside
the moulding are design choices, not a reconstruction of a specific cable lot.
"""
import numpy as np


# Index in the plug's blade array, centre (Y, Z), model lay length (mm).
PAIRS = (
    ((0, 1), (0., -1.63), 15.6),
    ((2, 5), (-1.63, 0.), 14.7),
    ((3, 4), (1.63, 0.), 12.6),
    ((6, 7), (0., 1.63), 17.1),
)
RADIUS = .48        # match the insulation at the free end of the lead
CORE = .206
PAIR_RADIUS = .51
PAD_PITCH = 1.02
EXIT = -15.2
TIP = -1.13


def ease(x, start, end):
    a = np.clip((x-start)/(end-start), 0., 1.)
    return a*a*(3.-2.*a)


def paths(samples=177):
    """Leave room for the green pair to pass under the blue pair before rising."""
    x = np.linspace(-22.9, TIP, samples)
    # A 1.8 mm transition gradually removes twist before the leads fan out.
    back = np.maximum(EXIT-x, 0.)
    arc = np.where(back < 1.8, back**2/3.6, back-.9)
    routes = np.empty((8, samples, 3))
    for pair, (y0, z0), lay in PAIRS:
        phase = 2*np.pi*arc/lay
        for j, sign in zip(pair, (-1., 1.)):
            start = z0 + sign*PAIR_RADIUS
            # Outer conductors start spreading first so transverse separation
            # is maintained normal to the bend, not only in the X sections.
            if z0:
                delay = 0. if sign*z0 > 0 else .48
                spread = ease(x, EXIT+delay, -10.5+delay)
            else:
                spread = ease(x, -14.4, -9.0)
            radial = (j-3.5)*PAD_PITCH - start
            z = z0 + sign*PAIR_RADIUS*np.cos(phase) + radial*spread
            rise = ease(x, -14.5 if y0 < 0 else EXIT, -6.65)
            y = y0 + sign*PAIR_RADIUS*np.sin(phase) + (2.16-y0)*rise
            routes[j] = np.column_stack((x, y, z))
    return routes


def jacket(path, sides=24):
    """Closed jacket with an inset copper disk. Material slots share vertices."""
    forward = np.gradient(path, axis=0)
    forward /= np.linalg.norm(forward, axis=1)[:, None]
    side = np.cross([0., 0., 1.], forward)
    side /= np.linalg.norm(side, axis=1)[:, None]
    up = np.cross(forward, side)
    theta = np.arange(sides)*2*np.pi/sides
    normal = side[:, None, :]*np.cos(theta)[:, None] + up[:, None, :]*np.sin(theta)[:, None]
    circles = path[:, None, :] + RADIUS*normal
    core = path[-1] + CORE*normal[-1]
    vertices = np.vstack((circles.reshape(-1, 3), core))
    a = np.arange(len(path)*sides)
    b = np.roll(a.reshape(-1, sides), -1, axis=1).ravel()
    faces = np.column_stack((a, b, b+sides, a+sides)).tolist()
    faces += [list(range(sides-1, -1, -1)), list(range(len(vertices)-sides, len(vertices)))]
    return vertices, faces


def dress(g, hw, palette, copper):
    """Bind all rigid internal wires to the mobile plug in the Cycles worker."""
    plain, link, mesh, block, transform = (g[k] for k in ("plain", "link", "mesh", "block", "transform"))
    white = plain("IDC white insulation", (.76, .755, .69), .48, .005)
    bands = {0: 1, 2: 5, 4: 3, 6: 7}
    sides = 24
    for j, path in enumerate(paths()):
        dye = plain(f"Cable dye {j+1}", palette[bands.get(j, j)], .48, .005)
        vertices, faces = jacket(path, sides)
        obj = mesh(f"Insulated wire {j+1}", vertices.tolist(), faces, white if j in bands else dye)
        obj.data.materials.append(dye if j in bands else white)
        obj.data.materials.append(copper)
        count = (len(path)-1)*sides
        materials = np.zeros(len(faces), dtype=np.int32)
        if j in bands:
            materials[:count] = (np.arange(count) % (sides//2)) < 3
        materials[-1] = 2
        obj.data.polygons.foreach_set("material_index", materials)
        obj.data.polygons.foreach_set("use_smooth", np.arange(len(faces)) < count)
        link(obj, "plug", hw.I)
        # The terminal teeth enter the jacket from the blade side.
        for offset in (-.31, .31):
            link(block("IDC tooth", (.11, .40, .15), copper, .026), "plug",
                 transform((-4.1+offset, 2.43, path[-1, 2])))
