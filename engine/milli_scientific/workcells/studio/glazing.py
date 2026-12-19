"""Daylit laboratory facade. Units are centimetres. No flat photograph behind the glass."""

from .atelier import X, Y, bolt, box, cyl, mat, pi, porc, ring, rng, steel, vellum, zero
from .architecture import rail, shadow


def daylight():
    # A separate, defocused service building across a narrow court.
    sky = mat("Overcast sky", "D9EEF4", 0, 0.99, 0, 2.23)
    wall = mat("Distant limestone", "B2BAB6", 0.03, 0.99, 1.0, 1.13)
    ledge = mat("Painted drip edge", "A5B7C1", 0.11, 0.61, 0, 0.75)
    blind = mat("Distant slats", "DFD9C5", 0.09, 0.61, 0, 1.14)
    glass = [
        mat("Reflection " + x, x, 0.17, 0.16, 0, k)
        for x, k in [
            ("91AEB7", 0.75),
            ("647E87", 0.7),
            ("8EA29F", 0.95),
            ("6C848D", 0.8),
            ("B9C7CC", 1.46),
        ]
    ]
    box((870, 0, 80), (8, 2260, 2380), sky, 0)
    box((635, 35, -298), (27, 1697, 1280), wall, 0.75)
    # The near jambs conceal the ends of the neighbouring facade.
    for level in (-2, -1, 0, 1):
        y = level * 268 - 143
        box((605.0, 0, y - 104.0), (35, 1658, 14.0), ledge, 0.5)
        box((617.0, 0, y + 8.0), (12.0, 1630, 198.0), glass[1], 0.9)
        for j in range(-7, 8):
            x = j * 105.0 + 18.0
            box((610.0, x, y + 8.0), (2.0, 102.0, 193.0), rng.choice(glass), 0.0)
            box((607.0, x - 49.0, y + 7.0), (9.0, 6.0, 195.0), ledge, 0.45)
            box((609.0, x, y + 59.0), (6.0, 101.0, 6.0), ledge, 0.36)
            if rng.random() > 0.58:
                h = rng.uniform(42.0, 121.0)
                box((606.0, x, y + 97.0 - h * 0.5), (1.6, 95.0, h), blind, 0.0)
        for x in (-533.0, -218.0, 97.0, 412.0):
            box((592.0, x, y + 22.0), (25.0, 25.0, 274.0), wall)
    for i in range(9):
        box((612.0, 166.0, 360.0 + 10 * i), (3.0, 329.0, 6.0), ledge, 0.27)


def facade(key):
    if key == "S05":
        # A light-tight barrier behind the folded curtain.
        box((101.0, -10.0, 27.0), (6.0, 225.0, 267.0), shadow)
        return
    daylight()
    # Two degrees of haze in the unprinted glass. A scattering privacy film on the
    # lower panes obscures the view without turning the window into a white card.
    upper = mat("Insulating glass", "E8F6FA", 0.01, 0.155, 0, 0, 0.94)
    lower = mat("Fritted glass", "D2E4E5", 0.01, 0.353, 0, 0.49, 0.69)
    ink = mat("Ceramic frit", "EBF1EB", 0, 0.62, 15, 0.32, 0.27)
    edge = mat("Spacer", "355255", 0.69, 0.27, 22)
    gasket = mat("EPDM seal", "2A3939", 0.03, 0.77, 30)
    # Broad daylight returns are outside the work volume.
    box((99.0, -10.0, -53.0), (6.0, 221.0, 122.0), porc, 0.21)
    for yy in (-88.0, -36.0, 16.0, 68.0):
        box((96.22, yy, 40.5), (0.492, 51.91, 63.3), lower, 0.008)
        box((96.22, yy, 110.5), (0.492, 51.91, 77.3), upper, 0.008)
        for z in [9.98, 71.98, 148.2]:
            box((95.66, yy, z), (0.82, 51.9, 5.07), gasket, 0.047)
        for i in range(4):
            box((95.949, yy, 20.4 + 0.529 * i), (0.019, 51.4, 0.216), ink, 0.004)
        for dy in (-23.82, 23.82):
            box((95.67, yy + dy, 80.14), (0.76, 0.797, 139.2), gasket, 0.066)
            box((94.78, yy + dy, 80.14), (1.66, 0.38, 138.7), edge, 0.058)
        # External safety rails are diffuse through the lower panel.
        for z in (22.0, 45.0, 68.0):
            cyl((112.0, yy, z), 1.558, 52.0, rail, X)
        cyl((112.0, yy + 24.0, 34.0), 1.21, 68.0, rail)
    for yy in (-10.0, 42.0):
        for z in (25.0, 52.0):
            box((91.97, yy + 1.29, z), (0.82, 2.32, 5.64), rail, 0.22)
            cyl((91.381, yy + 2.1, z), 0.59, 4.8, edge, edge=0.077)
            for dz in (-2.17, 2.17):
                bolt((91.54, yy + 0.69, z + dz), 0.176, (0, -pi / 2, 0))
        # Frame latch and shallow return, on the interior side of the casement.
        y = yy - 0.321
        box((91.694, y, 36.0), (0.62, 2.426, 8.717), porc, 0.25)
        cyl((90.426, y, 37.0), 0.883, 2.145, rail, Y, 0.176)
        box((89.34, y, 33.188), (1.521, 1.857, 9.993), porc, 0.564, (0, 0.062, 0.024))
        for dz in (-3.55, 3.55):
            bolt((91.327, y, 36.0 + dz), 0.231, (0, -pi / 2, 0))
    for y in (-57.0, 65.0):
        for j in (0, 1):
            x = 87.0 + 0.458 * j
            cyl((x, y, 92.0), 0.041, 108.0, vellum)
            cyl((x, y, 37.965), 0.159, 1.9, porc)
            ring((x, y, 38.49), 0.158, 0.024, steel, zero)
