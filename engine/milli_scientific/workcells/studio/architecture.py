"""Separate optical breadboards and quiet granite benches in the same laboratory."""

from .atelier import (
    X,
    Y,
    al,
    area,
    arraymesh,
    black,
    bolt,
    box,
    coal,
    cos,
    cyl,
    deck,
    grain_stone,
    label,
    mat,
    paper,
    pi,
    porc,
    rng,
    ring,
    rubber,
    s,
    sin,
    steel,
    txt,
    void,
    window,
    wire,
)
from .placement import ORIGIN, DECK
from .equipment import steel2, brass

floor = grain_stone("PVC floor / cool fleck", ["484B49", "6C7473", "8A928C"], 4, 0.58)
wall = mat("Warm matte epoxy", "D4D9D4", 0, 0.61, 5)
pine = mat("Fir enamel", "1D4B46", 0.15, 0.43, 32)
fjord = mat("Sage enamel", "416760", 0.13, 0.37, 32)
shadow = mat("Shadow gap", "1C2827", 0.11, 0.59, 22)
ash = mat("Corian", "B7BAAE", 0.12, 0.36, 23)
rail = mat("Dull aluminium", "A1A6A1", 0.79, 0.32, 21)
curtain = mat("Light trap / cotton pile", "11302D", 0.01, 0.91, 70)
curtain.node_tree.nodes.get("Principled BSDF").inputs["Sheen Weight"].default_value = 0.3
yellow = mat("LED diffuser", "FFE4BC", 0.04, 0.31, 0, 3.5)
charcoal = grain_stone(
    "Lapped granite surface",
    ["15181A", "24282C", "303439", "3C4144", "585A5D", "767979"],
    14,
    0.315,
)
sage = grain_stone("Composite slab", ["384442", "505E5B", "526561", "596967", "65746F"], 11, 0.39)


def board():
    """25 mm M6 grid. Every bore has a countersink, two dark thread roots, and a floor."""
    v = []
    f = []
    mi = []
    N = 16
    profile = [
        (1.25, 0, 0),
        (0.36, 0, 0),
        (0.294, -0.065, 1),
        (0.285, -0.108, 2),
        (0.261, -0.147, 3),
        (0.289, -0.174, 2),
        (0.261, -0.21, 3),
        (0.282, -0.253, 2),
        (0.258, -0.31, 2),
        (0.25, -0.48, 2),
    ]
    for i in range(-24, 24):
        x = (i + 0.5) * 2.5
        for j in range(-12, 38):
            y = (j + 0.5) * 2.5
            base = len(v)
            for k, (radius, z, id) in enumerate(profile):
                for u in range(N):
                    a = (u / N) * 2 * pi + pi / 4
                    rad = radius if k else radius / max(abs(sin(a)), abs(cos(a)))
                    v.append((x + rad * cos(a), y + rad * sin(a), z))
                    if k:
                        r = base + N * (k - 1)
                        A = r + u
                        B = r + (u + 1) % N
                        f.append((A, B, B + N, A + N))
                        mi.append(id)
    arraymesh("Breadboard M6 · 25 mm", v, f, mi, [deck, al, void, steel2])
    box((0, 32.5, -2.34), (125, 130, 3.72), coal, 0.195)
    for x in (-61.25, 61.25):
        box((x, 32.5, -0.24), (2.5, 130, 0.48), deck, 0.041)
    for y in (-31.25, 96.25):
        box((0, y, -0.24), (120.0, 2.5, 0.48), deck, 0.041)
    brushed = mat("Scuffed SS", "98A1A4", 0.83, 0.245)
    for di in range(65):
        cx = (rng.randint(-18, 18) + 0.5) * 2.5
        cy = (rng.randint(-7, 32) + 0.5) * 2.5
        a = rng.random() * pi
        for _ in range(rng.randrange(1, 5)):
            R = rng.uniform(0.39, 0.8)
            a += rng.uniform(0.1, 1.8)
            wire(
                [
                    (cx + R * cos(a + 0.15 * k), cy + R * sin(a + 0.15 * k), 0.00051)
                    for k in range(rng.randrange(4, 13))
                ],
                rng.uniform(0.0023, 0.006),
                brushed,
            )
    for j in range(4):
        x = -53.75 + j * 2.5
        cyl((x, 73.75, 0.014), 0.375, 0.1, black, edge=0.02)
        bolt((x, 73.75, 0.134), 0.33)
    for x in (-45, 45):
        box((x, -32.51, -2.28), (12.0, 0.067, 1.66), black, 0.027)
        txt(
            "M6   /   25     ·     1.25 × 1.30",
            (x, -32.56, -2.24),
            0.62,
            paper,
            strong=True,
        )
        for dx in (-5.54, 5.54):
            bolt((x + dx, -32.59, -2.28), 0.15, X)


def worktop(key):
    from .cards import lab, FAMILIES, CARDS

    if lab(key) == 0:
        board()
    else:
        board_material = charcoal if key == "S26" else sage
        if key in CARDS:
            green = grain_stone(
                "Antistatic dissipative mat",
                ["17423E", "224A48", "285951", "2A5E53", "3D6B5F"],
                27,
                0.55,
            )
            compact = grain_stone(
                "Phenolic laminate", ["536764", "718481", "859893", "93A6A1", "ACBEB7"], 21, 0.426
            )
            slate = grain_stone(
                "Basalt lab finish", ["161B23", "26343B", "354149", "405057", "455359"], 17, 0.31
            )
            board_material = (deck, compact, charcoal, green, slate, sage)[lab(key)]
        box(ORIGIN, DECK, board_material, 0.22)
        for y in (-32.503, 97.5):
            box((0, y, -3.2), (122, 0.025, 0.13), coal, 0.005)
        box((-37, -32.52, -2), (13.2, 0.04, 2.2), brass, 0.06)
        txt(
            (FAMILIES[lab(key)] + "   /   " if key in CARDS else "METROLOGY   /   ") + key,
            (-37, -32.55, -1.7),
            0.62,
            coal,
            strong=True,
        )
        txt(
            "CONTROLLED BAY     ·     20 °C" if key in CARDS else "SURFACE PLATE     ·     20 °C",
            (-37, -32.55, -2.4),
            0.38,
            coal,
        )
        for x in (-42.9, -31.1):
            bolt((x, -32.59, -2.12), 0.16, X)
    for x in (-49, 49):
        for y in (-17, 82):
            cyl((x, y, -5.025), 4.65, 1.65, rubber, edge=0.22)
            cyl((x, y, -5.121), 4.69, 0.17, al)
    box((0, 34, -7.65), (155, 148, 3.6), ash, 0.31)
    box((0, 34, -9.0), (155.2, 148.2, 0.27), shadow, 0.07)


def bench(*, replace_room=False):
    # Continuous return at the service wall, levelling feet, slide pulls and lock details.
    if not replace_room:
        box((0, 6, -99.8), (490, 490, 3.0), floor, 0.03)
        box((0, 101, 30), (380, 3.5, 296), wall, 0.15)
        box((0, 99.0, 22), (360, 1.8, 64), pine, 0.18)
    for x in (-67, 67):
        for y in (-34.4, 91):
            box((x, y, -49), (5.0, 5.0, 80.0), fjord, 0.19)
            cyl((x, y, -93.58), 1.1, 9, steel)
            cyl((x, y, -97.0), 3.35, 2.6, rubber)
            box((x, y, -12), (5.08, 5.08, 1.5), rail, 0.15)
    box((0, -35, -13.56), (138, 3.3, 8.3), pine, 0.13)
    for side in (-1, 1):
        x = side * 44
        box((x, -1.0, -50.2), (39.0, 65.0, 69.0), shadow, 0.25)
        for j, (height, z) in enumerate(
            [(11.7, -22.6), (11.7, -34.55), (19.0, -50.16), (24.6, -72.17)]
        ):
            box((x, -34.7, z), (38.64, 2.2, height), pine if j < 3 else fjord, 0.23)
            for dx in (-9.0, 9.0):
                cyl((x + dx, -36.81, z + height / 2 - 3.7), 0.38, 2.12, rail, X)
            cyl((x, -37.8, z + height / 2 - 3.7), 0.49, 19.2, al, Y, 0.16)
            if j == 0:
                cyl((x + 15.3, -35.94, z + 2), 0.99, 0.54, steel2, X)
                box((x + 15.3, -36.23, z + 2), (0.78, 0.08, 0.22), void)
    if replace_room:
        # Keep the cable sockets at the back edge of the instrument bench.
        box((0, 99.0, -1.0), (125, 1.8, 13), pine, 0.18)
        return
    for x in (-129.0, 129.0):
        box((x, 33.0, -7.65), (102.0, 148.0, 3.6), ash, 0.29)
        box((x, 34.0, -9.0), (102.0, 148.0, 0.26), shadow, 0.052)
        box((x, 27.0, -51.0), (100.0, 95.0, 81.0), pine, 0.22)
        for j in (-1, 1):
            box((x + 25 * j, -21.0, -50.0), (49.7, 2.0, 78.9), fjord, 0.24)
            cyl((x + 3.2 * j, -23.0, -31.0), 0.5, 24.0, al)


def cupboards(open_index=None):
    # Offset the front edge beyond the occupied motion volume.
    box((-17, 95.4, 78.0), (248.0, 12.0, 53.0), shadow, 0.25)
    box((-17, 96.1, 126.0), (248.0, 14.0, 44.0), wall, 0.26)
    for j in range(6):
        if j == open_index:
            continue
        x = -120.0 + j * 41.22
        box((x, 88.4, 78.0), (40.91, 2.22, 52.3), pine, 0.28)
        side = 1 if j % 2 == 0 else -1
        xx = x + side * 16.8
        for z in (56.8, 70.4):
            cyl((xx, 86.04, z), 0.44, 2.56, al, X)
            cyl((xx, 87.18, z), 0.76, 0.25, rail, X)
        cyl((xx, 84.86, 63.6), 0.55, 14.62, steel2, edge=0.25)
        if j in (1, 3, 5):
            # Paper slip retained behind clear channel.
            px = x + side * 5.2
            box((px, 87.21, 56.41), (13.4, 0.13, 2.25), rail, 0.09)
            box((px, 87.12, 56.41), (13.02, 0.06, 1.73), paper, 0.018)
            txt(
                {1: "MOUNTS   /   M6", 3: "REFERENCE  SETS", 5: "CABLES  &  LEADS"}[j],
                (px, 87.072, 56.39),
                0.84,
                coal,
                strong=True,
            )
    for x in (-73, 32):
        box((x, 91.0, 50.53), (104.0, 6.0, 1.92), rail, 0.14)
        box((x, 90.53, 49.56), (100.0, 4.0, 0.67), yellow, 0.192)
        for xx in (x - 50, x + 50):
            box((xx, 90.4, 50.52), (0.4, 4.69, 1.91), porc, 0.096)
        area((x, 89.3, 48.86), (x, 74.0, 0), (95.0, 3.0), 8830, "FFE5B9")


def outlet(x, z):
    """A recessed ceramic cup and tangent lip with two contact shutters."""
    N = 64
    pts, faces = [], []
    # Walking from the rear square rim to the recess floor.
    for k, (size, y, square) in enumerate(
        [
            (3.62, 95.98, True),
            (3.62, 94.75, True),
            (3.6, 94.64, True),
            (3.53, 94.58, True),
            (2.35, 94.58, False),
            (2.3, 94.57, False),
            (2.23, 94.50, False),
            (2.18, 94.48, False),
            (2.1, 94.48, False),
            (2.04, 94.51, False),
            (2.01, 94.59, False),
            (1.99, 95.68, False),
            (1.97, 95.76, False),
            (1.89, 95.8, False),
        ]
    ):
        for i in range(N):
            a = 2 * pi * i / N
            t = size / max(abs(cos(a)), abs(sin(a))) if square else size
            pts.append((x + t * cos(a), y, z + t * sin(a)))
            if k:
                j = (k - 1) * N + i
                h = (k - 1) * N + (i + 1) % N
                faces.append((j, h, h + N, j + N))
    faces.append(tuple(range(len(pts) - N, len(pts))))
    arraymesh("Outlet / recessed shell", pts, faces, [0] * len(faces), [porc])
    ring((x, 94.577, z), 2.36, 0.023, shadow, X, 64)
    for j in [-1, 1]:
        px = x + j * 0.95
        cyl((px, 95.786, z), 0.307, 0.041, shadow, X, 0.015, 28)
        cyl((px, 95.763, z), 0.238, 0.016, void, X, 0.006, 28)
        ring((px, 95.767, z), 0.284, 0.032, rail, X, 32)
        # Upper and lower ground springs turn back inside the cup.
        box((x, 95.13, z + j * 1.91), (0.753, 1.147, 0.121), al, 0.056)
        box((x, 94.61, z + j * 2.032), (0.689, 0.14, 0.296), steel2, 0.061)
        box(
            (x, 95.34, z + j * 1.796),
            (0.485, 0.64, 0.127),
            steel2,
            0.052,
            (j * 0.23, 0, 0),
        )
        bolt((x + 2.992 * j, 94.559, z + 2.979 * j), 0.147, X)
    bolt((x, 95.756, z), 0.214, X)


def service():
    box((0.0, 97.8, 9.46), (255.0, 3.6, 8.7), pine, 0.13)
    for z in (5.24, 13.65):
        box((0.0, 95.90, z), (255.0, 0.42, 0.31), rail, 0.074)
    for offset in (-67.0, -29.0, 27.0, 65.0):
        for i in range(3):
            x = offset + i * 7.4
            outlet(x, 9.49)
        box((offset + 7.4, 95.944, 15.23), (11.2, 0.15, 1.81), label, 0.042)
        txt(
            "LINE    " + str(int(offset + 91)) + "   /   230 V",
            (offset + 7.4, 95.843, 15.26),
            0.802,
            coal,
            strong=True,
        )


def drape(x, ya, yb, z0, z1, side):
    # Sewn waves with displacement towards the bottom, double seam and bottom hem.
    v = []
    f = []
    N = 400
    M = 40
    for k in range(M + 1):
        u = k / M
        for j in range(N + 1):
            a = j / N
            y = ya + a * (yb - ya)
            q = (
                (y - ya) * 2 * pi / 9.54
                + 0.18 * sin(0.56 * y)
                + 0.21 * u * sin(0.19 * y)
                + 0.01 * u * y
            )
            dx = side * (
                (2.42 + 0.58 * u) * sin(q)
                + 0.34 * sin(2 * q)
                + 0.19 * sin(3 * q)
                + 0.094 * sin(y * 0.93 + u * 11)
            )
            dx += side * (0.46 * sin(a * 22) + 0.33 * sin(a * 45)) * u
            z = z1 * (1.0 - u) + z0 * u + u * u * (0.58 * sin(y * 0.53) + 0.12 * cos(y * 0.91))
            v.append((x + dx, y, z))
            if k and j:
                r = len(v) - 1
                f.append((r, r - 1, r - N - 2, r - N - 1))
    o = arraymesh("Blackout cloth / fir", v, f, [0] * len(f), [curtain])
    o.data.polygons.foreach_set("use_smooth", [True] * len(f))
    for j in (0, N):
        wire([v[k * (N + 1) + j] for k in range(M + 1)], 0.100, curtain)
    for i in range(2):
        wire([(x, y, z + 0.4 + i * 0.20) for x, y, z in v[-(N + 1) :: 3]], 0.072, curtain)


def windows(key):
    from .glazing import facade

    facade(key)
    for y in [-114, -62, -10, 42, 94]:
        box((95.0, y, 82.0), (2.8, 4.48, 148.0), shadow, 0.08)
        box((93.7, y, 82.0), (3.36, 3.71, 148.0), porc, 0.156)
    for z in [9.0, 72.0, 149.0]:
        box((94.9, -10.0, z), (2.6, 210.0, 4.21), shadow, 0.068)
        box((93.5, -10.0, z), (3.1, 210.0, 3.61), porc, 0.146)
    box((91.0, -10.0, 6.2), (13.0, 212.0, 2.33), porc, 0.172)
    box((91.0, -10.0, 4.74), (11.0, 211.0, 0.6), rail, 0.125)
    blades = {"S05": 23, "S01": 29, "S11": 24, "S26": 32}[key]
    for i in range(blades):
        box(
            (88.0, -10.0, 148.0 - 3.5 * i),
            (5.29, 201.0, 0.106),
            porc,
            0.045,
            (0, -0.51, 0),
        )
    for y in (-105.0, -52.0, -4.0, 48.0, 89.0):
        for x in (86.0, 90.0):
            cyl((x, y, 148.0 - 1.75 * blades), 0.078, 3.5 * blades, paper)
    if key == "S05":
        drape(81.0, -106.0, 92.0, -5.6, 143.0, 1.0)
        drape(-165.0, -111.0, 93.0, -5.6, 143.0, -1.0)
    else:
        drape(80.0, 79.0, 94.0, -4.64, 141.0, 1.0)
        drape(-166.0, -96.0, 94.0, -5.6, 144.0, -1.0)
    box((-17.0, -6.0, 164.0), (300.0, 230.0, 0.6), wall)
    for x in (-56.0, 25.0):
        box((x, 17.0, 162.0), (27.0, 112.0, 2.93), rail, 0.3)
        box((x, 17.0, 160.48), (24.0, 109.0, 0.534), window, 0.13)


def lights(key):
    dark = key == "S05"
    area((76, 23, 63), (3, 27, 9), (59, 87), 16600 if dark else 85900, "C9E5FF")
    area((-11, 36, 119), (-5, 37, 3), (104, 19), 33400 if dark else 50800, "F0F7FF")
    area((-49, 61, 58), (0, 31, 8), (9, 52), 30400, "FFD3A1")
    area((5, -34, 41), (0, 29, 10), (35, 54), 14600, "D2EBFC")
    area((-24, 3, 20), (-2, 35, 11), (2.4, 29), 3680, "FFF4E3")
    area((36, 21, 23), (-2, 35, 12), (1.8, 26), 2800, "FDE6C8")
    area((3, 12, 20), (-2, 35, 11), (3.1, 20), 1560, "BBD9F0")
    area((-18, 56, 25), (3, 34, 7), (5, 25), 3700, "A7E2FA")
    area((0, -48, 69), (0, 8, 31), (40, 42), 11400, "FFD4B5")


def room(key, *, replace_room=False):
    original = key
    from .cards import lab, CARDS

    if key in CARDS:
        key = "S05" if key == "S04" else ("S01", "S11", "S26", "S11", "S26", "S11")[lab(key)]
    s.view_settings.exposure = -0.14 if key != "S05" else 0.01
    area((-1.0, 95.0, 26.0), (3, 38, 12), (45.0, 3.8), 3760, "E7F6FF")
    area((11.0, 23.0, 30.0), (1, 36, 11), (2.34, 27.0), 2200, "FFE2BF")
    area((-30.0, 21.0, 19.0), (1, 36, 14), (1.79, 16.0), 1610, "C6E1F8")
    worktop(original)
    bench(replace_room=replace_room)
    if replace_room:
        # Keep the local task emitters above the instrument and the worktop.
        # The room renderer supplies windows, cabinets and ambient light.
        area((-11, 36, 119), (-5, 37, 3), (104, 19), 33400 if key == "S05" else 50800, "F0F7FF")
        return
    if original in CARDS:
        from .aloft import service_library, cupboard, tint

        cupboards(cupboard(original))
        service_library(original)
        tint(original)
    else:
        cupboards()
    service()
    windows(key)
    lights(key)
