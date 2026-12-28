"""Plain weave in the filter's local frame, all dimensions in mm."""

PITCH_X, PITCH_Y = .531, .568
WARP_RADIUS, WEFT_RADIUS = .100, .074
MID = 4.595
THROW = .104


def threads():
    for i in range(-28, 29):
        x = i * PITCH_X
        points = [(x, j * PITCH_Y, MID + (-1)**(i+j) * THROW) for j in range(-70, 71)]
        yield "lint", WARP_RADIUS, [(x, -40., points[0][2]), *points, (x, 40., points[-1][2])]
    for j in range(-70, 71):
        y = j * PITCH_Y
        points = [(i * PITCH_X, y, MID - (-1)**(i+j) * THROW) for i in range(-28, 29)]
        yield "milky", WEFT_RADIUS, [(-15.1, y, points[0][2]), *points, (15.1, y, points[-1][2])]
