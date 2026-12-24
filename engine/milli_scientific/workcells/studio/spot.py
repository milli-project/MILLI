"""Position of the reflected spot on the first receiving surface, in centimetres."""


def spot_state(m):
    i = int(m["captured"])
    distance = [38.0, 6.725, 28.125][i]
    u = (distance - 8.6) / 21.4
    a = (1 - u) * m["near_y"] + u * m["far_y"]
    c = (1 - u) * m["near_z"] + u * m["far_z"]
    return (-10 - a * 0.1, 38.5 + distance - 0.002, 15.2 + c * 0.1), not (i > 0 or m["end"])
