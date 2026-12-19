"""One drawing for the equipment trays, cases and guards. Units: cm, right/back/up.
Conversion to MuJoCo coordinates is handled in workcells.furniture.
"""

DECK = (125.0, 130.0, 4.2)
ORIGIN = (0.0, 32.5, -2.1)
PAPERS = {
    "S01": (31.8, 44.8, -7.0),
    "S05": (-35.7, 38.4, 9.0),
    "S11": (-35.4, 48.8, 8.0),
    "S26": (-31.2, 43.8, 7.0),
}
CASES = {"S11": (15.3, 62.4, -9.0, 27.0, 16.0, 4.7), "S26": (10.9, 57.2, -8.0, 23.8, 14.4, 5.7)}
METER = (-28.0, 34.67)
DUST = ((27.7, 68.1), (35.1, 69.0))
BOOKS = {
    "S01": (30.9, 83.2, -3.0),
    "S05": (-34.7, 77.7, 1.0),
    "S11": (-34.1, 82.4, -3.0),
    "S26": (-33.2, 79.3, 3.0),
}
SHELF = (34.0, 22.0, 11.8)
# A corner of the fibre line and detector cable cross the edge of the reach
# volume. The permanent, dressed cable sections share the collision centreline.
METER_LEAD = (
    (-15.70, 34.85, 7.99),
    (-13.5, 34.85, 7.99),
    (-11.8, 34.3, 6.84),
    (-11.7, 34.5, 3.14),
    (-13.6, 37.5, 0.27),
    (-16.0, 42.7, 0.19),
    (-22.0, 47.8, 0.17),
    (-29.0, 48.7, 0.17),
    (-34.0, 45.0, 0.17),
    (-34.4, 41.6, 0.17),
    (-31.2, 39.2, 0.17),
    (-23.8, 39.8, 0.17),
    (-17.8, 37.6, 0.18),
    (-15.0, 32.6, 0.17),
    (-14.5, 26.8, 0.25),
    (-14.2, 23.2, 2.43),
    (-13.0, 23.1, 7.01),
    (-12.0, 26.7, 10.5),
    (-10.8, 27.0, 10.86),
    (-8.72, 27.0, 10.86),
)
FIBRE = (
    (-7.206, 59.33, 10.86),
    (-7.206, 63.8, 10.86),
    (-8.2, 68.1, 9.4),
    (-10.5, 72.0, 6.1),
    (-15.8, 76.5, 1.9),
    (-23.6, 80.0, 0.23),
    (-35.0, 81.2, 0.164),
    (-49.0, 87.0, 0.158),
    (-55.0, 96.0, 0.2),
    (-55.0, 101.0, 3.4),
)


# Keep the arm envelope clear of props on the longer optical benches.
for _i in range(1, 31):
    _k = f"S{_i:02d}"
    if _k not in PAPERS:
        _side = 1 if _i % 3 == 0 else -1
        PAPERS[_k] = (42.0 * _side, 32.0 + (_i % 4) * 2.0, -5.0 * _side)
        BOOKS[_k] = (34.8 * _side, 81.0 + (_i % 3) * 1.5, -4.0 * _side)


PAPERS["S06"] = (39.0, 14.0, -5.0)
PAPERS["S19"] = (-41.5, 4.5, 4.0)


def props(key):
    """Conservative bounding volumes in the same coordinates as the dressing."""
    x, y, angle = PAPERS[key]
    yield "register", (x, y, 1.18), (24.0, 33.4, 2.36), angle, ".58 .56 .47 1"
    x, y, angle = BOOKS[key]
    yield "reference", (x, y, SHELF[2] / 2), SHELF, angle, ".07 .17 .14 1"
    if key == "S01":
        yield "power_meter", (*METER, 5.99), (17.0, 8.2, 11.98), 0.0, ".47 .07 .08 1"
        yield "db9", (-17.47, 34.86, 7.96), (4.57, 2.44, 4.38), 0.0, ".51 .07 .08 1"
        for i, (x, y) in enumerate(DUST):
            yield "dust" + str(i), (x, y, 1.23), (4.91, 4.91, 2.46), 0.0, ".07 .08 .09 1"
    if key in CASES:
        x, y, a, w, d, h = CASES[key]
        import math

        z = math.radians(a)
        yield "case", (x, y, h / 2), (w + 0.8, d + 1.0, h + 0.34), a, ".40 .21 .092 1"
        r = d * 0.5 + 2.27
        yield (
            "lid",
            (x - r * math.sin(z), y + r * math.cos(z), h + d * 0.47),
            (w + 0.5, 5.65, d + 1.0),
            a,
            ".38 .19 .076 1",
        )
    if key == "S05":
        yield "tools", (35.0, 63.0, 1.8), (24.0, 18.0, 3.6), -8.0, ".11 .15 .14 1"
