"""Installed services. These props sit outside the manipulation envelope."""

from .atelier import (
    X,
    black,
    bolt,
    box,
    char,
    coal,
    cyl,
    felt,
    fine,
    group,
    inkblue,
    ivory,
    knurl,
    leather,
    mat,
    now,
    paper,
    pi,
    porc,
    radians,
    ring,
    stroke,
    tab,
    txt,
    written,
    zero,
)
from .equipment import steel2, brass, arminset, bluegreen
from .architecture import rail


def thermostat(x):
    # A passive room monitor and a spot-check sticker. No simulated metrology output.
    start = now()
    lcd = mat("Wall monitor", "ABC5B1", 0.16, 0.39, 23, 0.21)
    ink = mat("Thermometer digits", "203332", 0, 0.55)
    box((0, 0, 0), (11.9, 4.56, 15.5), arminset, 0.5)
    box((0, -0.61, 0), (11.83, 4.25, 15.41), porc, 0.69)
    box((0, -2.712, 1.44), (10.82, 0.45, 10.8), coal, 0.409)
    box((0, -2.967, 1.44), (9.87, 0.124, 9.82), lcd, 0.147)
    for i, (t, unit) in enumerate((("20.1", "°C"), ("46", "% RH"))):
        z = 3.77 - i * 4.68
        txt(t, (-0.681, -3.046, z), 3.874, ink)
        txt(unit, (3.527, -3.046, z + 0.258), 1.088, ink)
        txt(("TEMP" if not i else "HUM"), (-3.68, -3.047, z + 1.78), 0.544, ink, strong=True)
    box((0, -3.032, 1.41), (9.23, 0.004, 0.058), ink, 0.006)
    txt("ROOM MONITOR", (0, -2.747, -4.937), 0.68, ink, strong=True)
    for i, t in enumerate(("MAX", "MIN", "RESET")):
        box((-3.2 + 3.2 * i, -2.808, -6.24), (2.54, 0.22, 0.873), steel2, 0.135)
        txt(t, (-3.2 + 3.2 * i, -2.927, -6.244), 0.377, coal, strong=True)
    for j in range(14):
        box((-4.26 + 0.64 * j, 0.239, 7.746), (0.171, 1.97, 0.047), coal, 0.021)
    group(start, (x, 95.834, 30.5))


from .cards import CARDS, lab


def wallchart(x, key):
    ref = now()
    # Laminated instruction sheet held with two magnetic buttons.
    box((0, 0, -0.162), (21.86, 28.68, 0.328), rail, 0.145)
    box((0, 0, 0.021), (21.18, 28.07, 0.086), ivory, 0.09)
    box((0, 11.12, 0.082), (19.04, 2.82, 0.01), felt, 0.005)
    title = (
        {
            "S01": "FILTER REGISTER",
            "S05": "ALIGNMENT ROUTE",
            "S11": "GAUGE STATION",
            "S26": "BALANCE CHECK",
        }[key]
        if key not in CARDS
        else CARDS[key][0].upper()
    )
    written(title, -8.83, 11.11, 0.109, 1.27, ivory, 0, True, True)
    written(key, 8.04, 11.17, 0.11, 1.242, tab, 0, True)
    written(
        "MILLI     /     SCIENTIFIC       •       WORKING COPY",
        -9.43,
        8.644,
        0.12,
        0.549,
        coal,
        0,
        True,
        True,
    )
    for j in range(9):
        y = 6.7 - 1.737 * j
        stroke(-9.51, y - 0.713, 9.52, y - 0.713, 0.103, 0.034, fine)
        written(str(j + 1).zfill(2), -9.24, y, 0.127, 0.615, leather, 0, True, True)
        written(
            (
                "Bench ID",
                "Reference",
                "Set-up",
                "Date",
                "First check",
                "Repeat",
                "Readback",
                "Tools returned",
                "Comments",
            )[j],
            -7.62,
            y,
            0.122,
            0.71,
            char,
            0,
            False,
            True,
        )
        if j < 4:
            written(
                (
                    key,
                    {"S01": "56-658", "S05": "M3 · UC2", "S11": "2046A", "S26": "TAL220"}[key]
                    if key not in CARDS
                    else CARDS[key][1],
                    "07",
                    "19 Dec 2026",
                )[j],
                1.45,
                y,
                0.119,
                0.74,
                inkblue,
                0.021,
                False,
                True,
                True,
            )
        if j >= 4:
            for x1 in (5.46, 7.26):
                box((x1, y, 0.133), (0.82, 0.82, 0.009), char, 0.021)
                box((x1, y, 0.141), (0.74, 0.74, 0.01), paper, 0.021)
    written("CHECKED     /     07", -9.12, -10.84, 0.117, 0.689, felt, 0, True, True)
    for j in range(2):
        ring((6.79, -10.85, 0.139), 1.62 + 0.11 * j, 0.043, leather, zero)
    written("LAB", 6.79, -10.8, 0.151, 0.876, leather, -0.24, True)
    for x1 in (-8.52, 8.52):
        cyl((x1, 13.524, 0.363), 0.557, 0.526, black, edge=0.103)
        cyl((x1, 13.524, 0.637), 0.454, 0.028, steel2)
    group(ref, (x, 97.65, 31.0), (pi / 2, -0.014, 0))


def sockets(key):
    # Patch plate just above the rear raceway. Cable ends disappear into a
    # grommet, not through the visible tabletop.
    for x, z, cap in (
        [(-55.0, 1.20, "FIBRE")]
        if key == "S01"
        else [(-1.0, 1.06, "FIBRE"), (-18.11, 3.61, "CARD  N"), (-18.45, 3.59, "CARD  F")]
    ):
        if cap == "CARD  F":
            continue
        box((x, 97.834, z + 1.27), (5.7, 0.78, 4.53), rail, 0.191)
        for j in (-1, 1):
            bolt((x + j * 2.23, 97.36, z + 0.26), 0.16, X)
        cyl((x, 97.43, z), 0.88, 0.86, coal, X)
        cyl((x, 96.92, z), 0.615, 0.21, brass, X, edge=0.031, n=6)
        knurl(x, 96.71, z, 0.537, 0.26, black, X, 24)
        txt(
            cap if cap == "FIBRE" else "CARD  N + F",
            (x, 97.411, z + 2.65),
            0.511,
            coal,
            strong=True,
        )


def bench_tag(key):
    # Small removable lab ID, engraved strip held by two stainless bolts.
    x, y = -42.0, 11.2
    if key in CARDS:
        from .placement import PAPERS

        x, y = (42.0 if PAPERS[key][0] < 0 else -42.0), -3.2
    if key in ("S01", "S05"):
        x, y = -38.0, 2.44
    g = now()
    box((0, 0, 0.14), (14.45, 4.2, 0.28), coal, 0.163)
    box((0, 0, 0.307), (13.851, 3.56, 0.067), rail, 0.153)
    box((-4.66, 0, 0.354), (3.0, 3.3, 0.032), bluegreen, 0.064)
    written(key, -4.66, 0.03, 0.376, 1.38, paper, 0, True)
    written("MILLI    /    SCIENTIFIC", 1.27, 0.611, 0.356, 0.83, coal, 0, True)
    title = (
        {
            "S01": "FILTER  WHEEL",
            "S05": "BEAM  ALIGNMENT",
            "S11": "DIAL  INDICATOR",
            "S26": "BALANCE",
        }[key]
        if key not in CARDS
        else CARDS[key][0].upper()
    )
    written(title, 1.28, -0.582, 0.357, 0.613, black, 0, True)
    for x1 in (-6.5, 6.53):
        bolt((x1, 0, 0.374), 0.185)
    group(g, (x, y, 0), (0, 0, radians(4.6)))


def stations(key, replace_room=False):
    if not replace_room:
        thermostat(57.7 if key != "S26" else 46.5)
        wallchart({"S01": -42.5, "S05": -22.3, "S11": -11.0, "S26": -17.42}[key], key)
    bench_tag(key)
    if key in ("S01", "S05"):
        sockets(key)
