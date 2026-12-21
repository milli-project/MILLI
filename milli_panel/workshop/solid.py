"""Compound rigid bodies and convex cut faces. Geometry in mm, masses in kg."""
import numpy as np
from milli_living.parts import FIXED, HANDS, PART, add
from ..scene import paint


def compound(node, parts):
    """Combine (mass, centre, box envelope) subparts with the parallel-axis rule."""
    mass = sum(m for m, _, _ in parts)
    center = sum(m*np.array(p) for m, p, _ in parts)/mass
    tensor = np.zeros((3, 3))
    for m, p, size in parts:
        delta = np.asarray(p)-center
        sq = np.square(size)
        tensor += m*(np.diag((sq.sum()-sq)/12) + (delta@delta)*np.eye(3)-np.outer(delta, delta))
    add(node, "inertial", mass=mass, pos=center*.001,
        fullinertia=tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]*1.e-6)


def convex(asset, node, name, points, color, *, moving=False, friction=.35):
    """A convex polyhedron is both visual and collidable, with no hidden funnel."""
    add(asset, "mesh", name=name, vertex=(np.array(points)*.001).ravel())
    geom = add(node, "geom", name=name, type="mesh", mesh=name, mass=0,
               contype=PART if moving else FIXED, conaffinity=PART | FIXED | HANDS if moving else PART | HANDS,
               condim=4, friction=(friction, .00035, .00002), solref=(.0015, 1),
               solimp=(.96, .999, .00012))
    paint(geom, color)
