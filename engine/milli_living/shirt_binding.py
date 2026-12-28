"""Close-up construction of the sewn placket, in mm and in its moving frames.

Only the final reference render uses this module. It accepts poses and the
undeformed yarn coordinates. There is no solver, score or camera dependency.
"""

from math import pi

import numpy as np


def cap(y, length=0.65):
    """A semicircular end on the unloaded 1.30 x 15 mm slit."""
    t = np.clip(1 - (7.5 - np.abs(y)) / length, 0.0, 1.0)
    return np.where(np.abs(y) < 7.49999, np.sqrt(1.0 - t * t), 0.0)


def allowance(center, axis):
    """Leave the gathered edge in contact up to the projected tilted rim.

    The disc's support distance along the slit includes its half-thickness.
    Beyond the actual facing, a separated button has no effect on the cloth.
    """
    extent = 5.5 * np.hypot(axis[0], axis[2]) + abs(axis[1])
    clearance = 7.5 - extent - center[1] * np.array([-1, 1])
    distance = np.linalg.norm(np.maximum(np.abs(center) - (7.5, 7.5, 0.525), 0.0))
    near = np.clip(np.hypot(5.5, 1.0) + 1.0 - distance, 0.0, 1.0)
    # Keep a finite return at the cut. If the rim itself bears against
    # an end, the local fabric and its reinforcing stitch give together
    # by at most one thread radius. Never move a separated button or lip.
    turn = 1 / 32
    ends = 1.62 - near * (1.62 - np.clip(clearance, turn, 1.62))
    reach = 5.5 * np.hypot(axis[0], axis[1]) + abs(axis[2])
    engaged = ease((reach + 0.525 - abs(center[2])) / 0.125)
    # The displacement tapers towards the two topstitches. Allow for
    # that taper at the loaded rim, including the tilted half-thickness.
    offset = min(7.5, abs(center[0]) + abs(axis[0]))
    demand = (turn + 0.005 - clearance) / (1 - offset / 14.54)
    give = near * engaged * np.clip(demand, 0.0, 0.1)
    return ends, give


def ease(value):
    t = np.clip(value, 0.0, 1.0)
    return t * t * (3 - 2 * t)


def rows():
    """Equal angular increments through the rounded end of the cut."""
    tip = 6.85 + 0.65 * np.sin(np.linspace(0, pi / 2, 15))
    end = np.r_[tip, np.linspace(7.5, 11.0, 29)[1:], np.linspace(11.0, 37.0, 21)[1:]]
    return np.r_[-end[::-1], np.linspace(-6.85, 6.85, 111)[1:-1], end]


def shell(parent, fabric, points, faces, nx, ny, thickness, reverse):
    """Bind two fabric faces and their cut edge before bending the placket.

    Offsetting normals *after* the sharp fold would put the inside surface
    through itself. The lip frame instead carries its full sewn thickness.
    """
    from artkit import mesh

    n = len(points)
    v = np.tile(points, (2, 1))
    v[:n, 2], v[n:, 2] = thickness / 2, -thickness / 2
    quads = [*faces, *(tuple(i + n for i in reversed(f)) for f in faces)]
    grid = np.arange(n).reshape(ny + 1, nx + 1)
    rim = np.r_[grid[0, :-1], grid[:-1, -1], grid[-1, :0:-1], grid[:0:-1, 0]]
    if reverse:
        rim = rim[::-1]
    quads.extend((b, a, a + n, b + n) for a, b in zip(rim, np.roll(rim, -1)))
    panel = mesh(parent, fabric, v, quads, smooth=True)
    for f in panel.data.polygons[2 * len(faces) :]:
        f.use_smooth = False
    return panel


def compression(mid, half, center, axis):
    """Compress the thickness symmetrically at soft contacts with the disc.

    Use the cylinder envelope rather than sinking the cloth into the four
    thread holes. Retain at least 75% thickness, including in damaged folds.
    """
    relative = mid - center
    scale = np.ones(len(mid))

    def inside(v):
        axial = v @ axis
        radial2 = np.einsum("ij,ij->i", v, v) - axial**2
        return (np.abs(axial) < 1.005) & (radial2 < 5.505**2)

    for sign in (-1, 1):
        mask = inside(relative + sign * half)
        if not mask.any():
            continue
        base, vector = relative[mask], sign * half[mask]
        low, high = np.full(len(base), 0.75), np.ones(len(base))
        for _ in range(9):
            trial = (low + high) * 0.5
            overlaps = inside(base + trial[:, None] * vector)
            high = np.where(overlaps, trial, high)
            low = np.where(overlaps, low, trial)
        scale[mask] = np.minimum(scale[mask], low)
    return scale


def deform(rest, side, outer, rotation, disc=None):
    """Carry the working edge (including thread height) on its solved lip.

    The proxy lip can slide over its surrounding patch. The visible garment
    instead gathers between that hinge and the fixed line of topstitching.
    At both bar tacks the two edges must meet again.
    """
    x, y, z = rest.T
    ends, give = allowance(*disc) if disc is not None else ((1.62, 1.62), (0.0, 0.0))
    length = np.where(y < 0, ends[0], ends[1])
    weight = ease((7.5 - np.abs(y)) / length)
    travel = side * outer[0] - 7.5
    # Soften the fold towards the outer hinge across the last 1.62 mm.
    hinge = 0.5 * (weight + ease((7.5 - np.abs(y)) / 1.62))
    # A lifted lip can fill out the rounded cut where the rim reaches
    # an end. Preserve the unstressed slit and the spacing of the tacks.
    edge = 0.65 * cap(y)
    motion = np.hypot(travel + 6.85 * (1 - rotation[0, 0]), 6.85 * rotation[2, 0])
    extension = (0.65 * cap(y, np.minimum(0.65, length)) - edge) * min(1.0, motion / 0.65)
    x = x + side * extension * np.maximum(0.0, (7.5 - side * x) / (7.5 - edge))
    edge += extension
    fraction = (side * x - edge) / (7.5 - edge)
    shift = weight + fraction * (hinge - weight)
    outside = side * x > 7.5
    u = np.clip((side * x[outside] - 7.5) / 7.04, 0.0, 1.0)
    shift[outside] = (1.0 - u) * hinge[outside]
    bend = side * np.minimum(side * x - 7.5, 0.0) * weight
    mid = np.column_stack(
        (x + bend * (rotation[0, 0] - 1) + shift * side * travel, y, bend * rotation[2, 0])
    )
    normal = np.column_stack(
        (shift * rotation[0, 2], np.zeros_like(z), 1 + shift * (rotation[2, 2] - 1))
    )
    # The two seam needles at +/-14.54 mm do not slide with the gathering.
    ridge = np.sin(9.0 * u + 0.32 * y[outside]) * np.sin(np.pi * u) ** 2
    margin = 7.04 - travel - 0.525 * abs(rotation[0, 2])
    height = max(0, min(0.067 * travel, 0.045 * margin))
    mid[outside, 2] += height * ridge * hinge[outside]
    if disc is not None:
        relief = ease((np.abs(y) - 6.85) / 0.60) * ease((10.5 - np.abs(y)) / 2.0)
        # Apply shear in the folded frame. Tapering in rest coordinates
        # can turn triangles inside out when the outer patch gathers.
        span = np.maximum(0, 1 - np.abs(mid[:, 0]) / 14.54)
        mid[:, 1] += relief * span * np.where(y < 0, -give[0], give[1])
        z = z * compression(mid, 0.525 * normal, *disc)
    return mid + z[:, None] * normal


def edges(side):
    """Satin stitch and fine cord. Keep their inner extent at the cut edge."""

    def edge(y):
        return 0.65 * cap(y)

    # A continuous thread rolls from the right side to the reverse and back.
    t = np.linspace(0, 44 * 2 * pi, 44 * 16 + 1)
    y = np.linspace(-7.3, 7.3, len(t))
    x = edge(y) + 0.59 + 0.49 * np.cos(t)
    stitch = np.column_stack((side * x, y, 0.487 * np.sin(t)))
    y = np.linspace(-7.39, 7.39, 105)
    cord = np.column_stack((side * (edge(y) + 0.175), y, np.full_like(y, 0.488)))
    yield stitch, 0.1
    yield cord, 0.085
    x = np.linspace(-1.42, 1.42, 13)
    for j in range(4):
        y = side * (7.64 + j * 0.196)
        yield np.column_stack((x, np.full_like(x, y), 0.64 - 0.142 * (x / 1.42) ** 2)), 0.121


def sewing():
    """Crossed passes through the four holes, with a wrapped thread shank.

    Button-local z=0 is the middle of the disc. Keep the underside strands
    together until they are just below the button, above the retained cloth.
    """
    for axis in range(2):
        for offset in (-0.184, 0.0, 0.184):
            top = 0.67 + 0.205 * axis

            def leg(sign, offset=offset, top=top):
                return [
                    (sign * 0.25, offset, -3.24),
                    (sign * 0.25, offset, -1.09),
                    (sign * 0.29, offset, -0.965),
                    (sign * 0.42, offset, -0.87),
                    (sign * 1.28, offset, -0.84),
                    (sign * 1.56, offset, -0.786),
                    (sign * 1.62, offset, -0.635),
                    (sign * 1.62, offset, 0.31),
                    (sign * 1.52, offset, top - 0.12),
                    (sign * 1.16, offset, top),
                ]

            strand = np.array(leg(-1) + leg(1)[::-1])
            yield strand[:, [1, 0, 2]] if axis else strand, 0.099
    theta = np.linspace(0, 11 * 2 * pi, 11 * 32 + 1)
    yield (
        np.column_stack(
            (0.453 * np.cos(theta), 0.453 * np.sin(theta), np.linspace(-3.12, -1.19, len(theta)))
        ),
        0.094,
    )


def pearl(parent, material, holes):
    """Rolled rim, recessed centre and four through holes in a single shell."""
    from artkit import ellipse, mesh
    from mathutils import Vector
    from mathutils.geometry import tessellate_polygon

    # The hole diameters, outside radius and front/back limits match the
    # original profile. The thread rests in the shallow central dish.
    n = 96
    paths = [ellipse(0, 0, 3.48, 3.48, n), *(h[::-1] for h in holes)]
    contours = [[Vector((x, y, 0)) for x, y in path] for path in paths]
    triangles = tessellate_polygon(contours)
    if not isinstance(triangles[0][0], int):
        lookup = {tuple(v): i for i, v in enumerate(v for path in contours for v in path)}
        triangles = [tuple(lookup[tuple(v)] for v in triangle) for triangle in triangles]
    base = [xy for path in paths for xy in path]
    count = len(base)
    vertices = [(x, y, z) for z in (-0.72, 0.565) for x, y in base]
    faces = [tuple(reversed(t)) for t in triangles]
    faces += [tuple(i + count for i in t) for t in triangles]

    def bridge(a, b, length):
        for j in range(length):
            k = (j + 1) % length
            faces.append((a + j, a + k, b + k, b + j))

    start = n
    for path in paths[1:]:
        bridge(start, start + count, len(path))
        start += len(path)
    lower = 0
    for radius, height in (
        (3.62, -0.73),
        (3.8, -0.79),
        (4.04, -0.91),
        (4.24, -0.98),
        (4.48, -1.0),
        (5.13, -1.0),
        (5.29, -0.97),
        (5.42, -0.89),
        (5.49, -0.77),
        (5.5, -0.62),
        (5.5, 0.59),
        (5.47, 0.76),
        (5.39, 0.89),
        (5.26, 0.97),
        (5.13, 1.0),
        (4.48, 1.0),
        (4.24, 0.96),
        (4.04, 0.84),
        (3.8, 0.65),
        (3.62, 0.58),
    ):
        upper = len(vertices)
        vertices.extend((x, y, height) for x, y in ellipse(0, 0, radius, radius, n))
        bridge(lower, upper, n)
        lower = upper
    bridge(lower, count, n)
    mesh(parent, material, vertices, faces, edge=0.094, smooth=31.0)


def oxford(net, bs, coordinates):
    """Paired warp ends over a single pick, pinned to the rest coordinates."""
    new, link = net.nodes.new, net.links.new

    def op(operation, a, b=None):
        node = new("ShaderNodeMath")
        node.operation = operation
        link(a, node.inputs[0])
        if isinstance(b, float):
            node.inputs[1].default_value = b
        elif b is not None:
            link(b, node.inputs[1])
        return node.outputs[0]

    noise = new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 1400.0
    noise.inputs["Detail"].default_value = 2.0
    link(coordinates, noise.inputs["Vector"])
    irregularity = new("ShaderNodeVectorMath")
    irregularity.operation = "MULTIPLY_ADD"
    irregularity.inputs[1].default_value = (0.00016, 0.00016, 0.0)
    link(noise.outputs["Color"], irregularity.inputs[0])
    link(coordinates, irregularity.inputs[2])
    xyz = new("ShaderNodeSeparateXYZ")
    link(irregularity.outputs[0], xyz.inputs[0])
    x = op("MULTIPLY", xyz.outputs["X"], pi / 0.00038)
    y = op("MULTIPLY", xyz.outputs["Y"], pi / 0.000325)
    pick = op("SINE", y)
    crossing = op("MULTIPLY", op("SINE", x), pick)
    ends = op("ABSOLUTE", op("SINE", op("MULTIPLY", x, 2.0)))
    weft = op("ABSOLUTE", pick)
    over = op("MULTIPLY", op("ADD", op("TANH", op("MULTIPLY", crossing, 3.8)), 1.0), 0.5)
    crown = new("ShaderNodeMixRGB")
    link(over, crown.inputs[0])
    link(weft, crown.inputs[1])
    link(ends, crown.inputs[2])
    relief = new("ShaderNodeBump")
    relief.inputs["Distance"].default_value = 0.000038
    relief.inputs["Strength"].default_value = 0.72
    normal = bs.inputs["Normal"]
    link(normal.links[0].from_socket, relief.inputs["Normal"])
    link(crown.outputs[0], relief.inputs["Height"])
    link(relief.outputs[0], normal)
    # Lighter filling yarn is visible between the dyed warp pairs.
    albedo = bs.inputs["Base Color"]
    mix = new("ShaderNodeMixRGB")
    mix.blend_type = "MULTIPLY"
    mix.inputs[0].default_value = 1.0
    link(albedo.links[0].from_socket, mix.inputs[1])
    link(op("ADD", op("MULTIPLY", crossing, -0.31), 1.0), mix.inputs[2])
    link(mix.outputs[0], albedo)
