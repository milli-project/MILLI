"""Recessed board screw. Outer dimensions come from the compiled fixture in mm."""
from math import cos, pi, sin


def socket_head(radius, height):
    # A blind six-sided socket. Match the collision envelope exactly at
    # the rim. The drive dimensions are visual estimates for this head size.
    rings = [(radius-.08, 0., False), (radius, .08, False),
             (radius, height-.18, False), (radius-.18, height, False),
             (1.12, height, True), (1., height-.12, True), (1., height-.85, True)]
    n = 48
    vertices, faces = [], [list(reversed(range(n)))]
    for i, (r, z, hexagon) in enumerate(rings):
        for j in range(n):
            theta = j * 2*pi/n
            rr = r / cos((j % 8 - 4)*2*pi/n) if hexagon else r
            vertices.append((rr*cos(theta), rr*sin(theta), z))
            if i:
                a, b = (i-1)*n+j, (i-1)*n+(j+1)%n
                faces.append((a, b, b+n, a+n))
    faces.append(list(range(len(vertices)-n, len(vertices))))
    return vertices, faces


def graduations(root):
    # The physical deck extends from -83 mm. A shifted root can otherwise
    # leave scale ticks over the empty end of the jig.
    for i in range(21):
        x = root - 13. - 2.*i
        if x > -82.8:
            yield i, x
