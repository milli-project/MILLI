"""Visible M3 seating surfaces in mm, including the open ends of the guide.

The upper counterseat and both polygonal bores are read from MuJoCo. The
peripheral blind sockets are optical details outside the assembly contact patch.
"""
import itertools
from math import cos, pi, sin

import numpy as np
from scipy.spatial import Delaunay


class Surface:
    def __init__(self):
        self.vertices, self.faces, self.materials = [], [], []

    def ring(self, points, z):
        start = len(self.vertices)
        self.vertices.extend((x, y, z) for x, y in points)
        return list(range(start, len(self.vertices)))

    def face(self, ids, material=0):
        self.faces.append(ids)
        self.materials.append(material)

    def skin(self, left, right, material=0):
        if len(left) != len(right):
            raise ValueError("Incompatible section sizes")
        for i in range(len(left)):
            self.face((left[i-1], left[i], right[i], right[i-1]), material)

    def plane(self, outer, holes, *, bottom=False):
        """Triangulate between separated convex rings, preserving their edges."""
        if not holes:
            self.face(outer[::-1] if bottom else outer)
            return
        rings = [outer, *holes]
        index = np.concatenate(rings)
        owner = np.repeat(np.arange(len(rings)), list(map(len, rings)))
        points = np.asarray(self.vertices)[index, :2]
        triangles = Delaunay(points).simplices
        label = owner[triangles]
        # A ring is an isolated convex opening. All three vertices inside
        # one such ring are the triangulator's temporary cap.
        keep = (label[:, 0] == 0) | (label.min(axis=1) != label.max(axis=1))
        triangles = triangles[keep]
        if len(triangles) != len(index) + 2*len(holes) - 2:
            raise ValueError("Invalid seating surface triangulation")
        for face in index[triangles].tolist():
            self.face(face[::-1] if bottom else face)

    def plug(self, x, y, radius, angle):
        """Recessed rim, circular shoulder and blind broach. Face at z <= 0."""
        def section(scale, depth, hexagon=False):
            points = []
            for k in range(36):
                theta = angle + k*pi/18.
                r = radius*scale
                if hexagon:
                    r /= cos((k % 6 - 3)*pi/18.)
                points.append((x + r*cos(theta), y + r*sin(theta)))
            return self.ring(points, -depth)

        lip = previous = section(1., 0.)
        for scale, depth, material, broached in (
                (.93, .16, 1, False), (.90, .35, 3, False),
                (.86, .35, 3, False), (.81, .09, 1, False),
                (.48, .09, 2, True), (.42, .24, 1, True),
                (.42, .55*radius, 2, True)):
            current = section(scale, depth, broached)
            self.skin(previous, current, material)
            previous = current
        self.face(previous, 2)
        return lip

    def slab(self, half_x, half_y, depth, plugs, profile=()):
        corners = [(-half_x, -half_y), (half_x, -half_y), (half_x, half_y), (-half_x, half_y)]
        base = self.ring(corners, -depth)
        top = self.ring(corners, 0.)
        self.skin(base, top)
        holes = [self.plug(*item) for item in plugs]
        lower = []
        if profile:
            sections = [self.ring(points, z) for points, z in profile]
            holes.append(sections[0])
            lower.append(sections[-1])
            for a, b in itertools.pairwise(sections):
                self.skin(a, b)
        self.plane(top, holes)
        self.plane(base, lower, bottom=True)
        return self.vertices, self.faces, self.materials


def coupon(model, clearance):
    from .capture import geom_mesh

    def section(name):
        axes = []
        radii = []
        for i in range(64):
            v, _ = geom_mesh(model, model.geom(f"{name}{i}").id)
            axis = v[:, :2].mean(axis=0)
            axis /= np.linalg.norm(axis)
            axes.append(axis)
            radii.append((v[:, :2] @ axis).min())
        a = np.asarray(axes)
        # Intersections of successive inner half-planes. Mesh vertices on
        # convex decomposition seams must never be mistaken for the opening.
        corners = [np.linalg.solve(a[[i-1, i]], np.asarray(radii)[[i-1, i]]) for i in range(64)]
        return np.asarray(corners), round(float(v[:, 2].max()), 6), round(float(v[:, 2].min()), 6)

    wall, upper, split = section("wall")
    liner, lower, floor = section("liner")
    land = model.geom("land1_0")
    flat, edge = 1000*(land.pos[0]-land.size[0]), 1000*(land.pos[0]+land.size[0])
    if abs(split-lower) > 2e-6 or abs(wall[0, 0]-1.5-clearance) > 2e-6:
        raise ValueError("Inconsistent guide or liner")
    # Register square corners to the diagonal rays on the first shoulder.
    # One section spans each straight segment of the physical opening.
    angles = np.arange(64) * pi/32
    unit = np.column_stack((np.cos(angles), np.sin(angles)))
    seat = flat*unit/np.abs(unit).max(axis=1)[:, None]
    plugs = [(15.3*i, 15.3*j, 2.7, .532*i*j) for i in (-1, 1) for j in (-1, 1)]
    return Surface().slab(edge, edge, -floor, plugs, [
        (seat, 0.), (seat, upper), (wall, upper),
        (wall, split), (liner, split), (liner, floor)])


def table(boxes, origin, feed):
    from .appearance import plate_depth, plate_inserts

    plugs = [(25*i, 25*j, r, 1.7*i*j if corner else .319*i-.429*j)
             for i, j, corner, r in plate_inserts(boxes, origin, feed, True)]
    return Surface().slab(164., plate_depth(True)/2., 8., plugs)


def cut_runout(internal, radius):
    """Clip only the horizontal tooth ends buried in the guide/liner joint.

    MuJoCo's helical solids extend into the liner for continuous support.
    At z=-6 that overlap has two coincident top surfaces. Keep only the
    part of each horizontal triangle inside both 64-sided openings.
    """
    vertices, faces = internal
    result = list(vertices)
    visible = []
    theta = np.arange(64)*(pi/32)
    normals = np.column_stack((np.cos(theta), np.sin(theta)))
    points = np.asarray(vertices)

    def cap(triangle):
        # The joined mesh is rounded in mm. The projection of a nearly
        # collinear end-cut triangle can change sign at this precision.
        a, b, c = (result[k] for k in triangle)
        area = (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
        if area:
            visible.append(triangle if area > 0 else triangle[::-1])

    for face in faces:
        polygon = points[face]
        if np.max(np.abs(polygon[:, 2] + 6.)) > 2e-6:
            visible.append(face)
            continue
        outside = (polygon[:, :2] @ normals.T > radius).any(axis=0)
        if not outside.any():
            cap(face)
            continue
        for axis in normals[outside]:
            delta = polygon[:, :2] @ axis - radius
            clipped = []
            for j, current in enumerate(polygon):
                if delta[j-1] * delta[j] < 0:
                    t = delta[j-1] / (delta[j-1] - delta[j])
                    clipped.append(polygon[j-1] + t * (current - polygon[j-1]))
                if delta[j] <= 0:
                    clipped.append(current)
            polygon = np.asarray(clipped)
            if len(polygon) < 3:
                break
        if len(polygon) >= 3:
            first = len(result)
            result.extend(polygon.tolist())
            for j in range(2, len(polygon)):
                cap([first, first+j-1, first+j])
    return [result, visible]
