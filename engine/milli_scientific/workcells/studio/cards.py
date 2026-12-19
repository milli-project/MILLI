"""Bench-specific traveller cards. Values are bench limits and units, not invented readings."""

from math import cos, sin, pi
from .atelier import stroke, ring, zero, felt, inkblue, black, written, leather

FAMILIES = ("OPTICS", "MICROSCOPY", "METROLOGY", "ELECTRONICS", "MATERIALS", "MECHANICS")


def lab(key):
    i = int(key[1:])
    return sum(i > k for k in (6, 10, 15, 20, 25))


# Short title, equipment, discipline, working standard, five points, notes for the next operator.
CARDS = {
    "S02": (
        "Dual beam",
        "Cary 5000",
        "Solid transmission",
        "2 channels",
        "Sample|Ref. plate|Air gap|Tilt|Clearance",
        "A|B|0.20 mm|0.5°|0.50 mm",
        "Check both window edges",
    ),
    "S03": (
        "Post height",
        "VPH-3",
        "Post retention",
        "1 N",
        "Centre|Yaw|Lock|Proof|Drift",
        "0.25 mm|0.5°|seat|200 ms|0.10 mm",
        "Check after releasing the post",
    ),
    "S04": (
        "Extinction",
        "EX-5543A",
        "Polarisation",
        "180°",
        "Dark|Maximum|Minimum|Phase|Residual",
        "offset|I max|I min|1°|0.04 %",
        "Subtract the dark signal first",
    ),
    "S06": (
        "Image plane",
        "OS-8459",
        "Geometric optics",
        "500 mm",
        "Object|Lens|Screen|Axis|Light",
        "u|f|1 mm|1 mm|70 %",
        "Locate both focal positions",
    ),
    "S07": (
        "Refocus",
        "ECLIPSE Ei",
        "Bright field",
        "40×",
        "Index|Detent|Field|Centre|Focus",
        "0.3°|90 %|40×|5 %|90 %",
        "Return to the marked field",
    ),
    "S08": (
        "Reticle",
        "CFI 10XCM",
        "Stage micrometer",
        "500 µm",
        "Index A|Index B|Baseline|Skew|Lens",
        "3 µm|3 µm|500 µm|0.2°|10×",
        "Use the same two marks",
    ),
    "S09": (
        "Stage centre",
        "LV100N POL",
        "Rotation test",
        "15 µm",
        "North|East|South|West|Sweep",
        "0°|90°|180°|270°|359°",
        "Record one continuous turn",
    ),
    "S10": (
        "Condenser",
        "ECLIPSE Si",
        "Köhler illumination",
        "Field stop",
        "Vertical|Horizontal|Edge|Iris|Crop",
        "1 %|1 %|2 %|102–105 %|none",
        "Focus the diaphragm rim",
    ),
    "S12": (
        "Diameter",
        "103-137",
        "Micrometry",
        "0–25 mm",
        "Fixed face|Spindle|Axis|Force|Error",
        "contact|contact|1°|5–10 N|0.03 mm",
        "Avoid the corner chamfer",
    ),
    "S13": (
        "Thickness",
        "7301",
        "Flat contacts",
        "1.4 N",
        "Upper|Anvil|Hole|Edge|Error",
        "flat|flat|0.5 mm|0.5 mm|0.03 mm",
        "Stay on solid stock",
    ),
    "S14": (
        "Film check",
        "456 / F1",
        "Coating thickness",
        "Fe",
        "Blank|Foil|Tilt|Centre|Slip",
        "zero|check|2°|0.5 mm|0.10 mm",
        "Lift the probe between checks",
    ),
    "S15": (
        "Step height",
        "192-130",
        "Transfer heights",
        "NIST",
        "Approach|Edge|Lift|Error|Return",
        "down|0.3 mm|0.05 mm|0.05 mm|0.02 mm",
        "Use one direction of approach",
    ),
    "S16": (
        "Test points",
        "TP175",
        "Continuity",
        "250 ms",
        "Red|Common|Offset|Force|Slip",
        "TP1|COM|0.65 mm|0.1–1 N|0.15 mm",
        "Keep pressure on both pads",
    ),
    "S17": (
        "Probe hook",
        "N2843A",
        "Wire retention",
        "Loop",
        "Clearance|Capture|Neck|Drift|Proof",
        "0.15 mm|wire|0.10 mm|0.30 mm|pull",
        "Seat the wire inside the hook",
    ),
    "S18": (
        "Kelvin pair",
        "16089B",
        "Four terminals",
        "Ø 5 mm",
        "Force +|Sense +|Force −|Sense −|Slip",
        "contact|contact|contact|contact|0.3 mm",
        "Check all four leaves",
    ),
    "S19": (
        "Slide wire",
        "Metre bridge",
        "Null comparison",
        "1 m",
        "Left|Right|Position|Pointer|Slip",
        "400 mm|600 mm|1 mm|2 %|0.2 mm",
        "Lift before moving the contact",
    ),
    "S20": (
        "LF trim",
        "N2843A",
        "Compensation",
        "1 kHz",
        "Centre|Slot|Flatness|Peak|Release",
        "0.15 mm|60 %|2 %|2 %|clear",
        "Read a complete period",
    ),
    "S21": (
        "Bend setup",
        "2810-182",
        "Three point flexure",
        "Ø 10 mm",
        "Span|Centre|Ends|Yaw|Seats",
        "0.50 mm|0.25 mm|1 mm|1°|both",
        "Secure both roller supports",
    ),
    "S22": (
        "Grip setup",
        "2710-111",
        "Tensile coupon",
        "1BA",
        "Upper|Lower|Tilt|Depth|Slip",
        "0.30 mm|0.30 mm|0.5°|0.50 mm|0.10 mm",
        "Keep the waist free",
    ),
    "S23": (
        "Rivet row",
        "LTW2018-1",
        "Eddy current scan",
        "Row A",
        "Offset|Tilt|Coverage|Gap|Shoes",
        "0.50 mm|1°|98 %|10 ms|both",
        "Record both wear shoes",
    ),
    "S24": (
        "Slip angle",
        "A122-10",
        "Inclined plane",
        "2 mm/s",
        "Edges|Rate|Onset|Dwell|Overrun",
        "0.50 mm|0.2–1°/s|2 mm/s|50 ms|0.30°",
        "Watch the upper specimen",
    ),
    "S25": (
        "Spring load",
        "ES30",
        "Compression",
        "1.27 mm/rev",
        "Centre|First|Second|Error|Overshoot",
        "0.5 mm|2 N|4 N|0.15 N|0.30 N",
        "Check zero after unloading",
    ),
    "S27": (
        "Beam balance",
        "750-S0",
        "Three riders",
        "610 g",
        "Hundreds|Tens|Fine|Zero|Hold",
        "100 g|10 g|0.1 g|0.50 mm|500 ms",
        "Read after the pointer settles",
    ),
    "S28": (
        "Photogate",
        "ME-9506",
        "Bifilar pendulum",
        "ME-8752",
        "Release|Tolerance|Speed|Centre|Passes",
        "10°|0.5°|1°/s|1 mm|4",
        "Count complete light breaks",
    ),
    "S29": (
        "Inertia",
        "ME-3420",
        "Rotating masses",
        "380 mm",
        "Rod|Weights|Radius|Pair|Drift",
        "28 g|2 × 75 g|0.50 mm|0.30 mm|0.20 mm",
        "Check the free half turn",
    ),
    "S30": (
        "Levelling",
        "CPA224S",
        "Analytical balance",
        "3 supports",
        "Pitch|Roll|Vial|Drift|Settle",
        "0.05°|0.05°|0.30 mm|0.50 mm|500 ms",
        "Allow the bubble to settle",
    ),
}


def sheet_for(key):
    short, model, subject, nom, items, refs, note = CARDS[key]
    return short, model, subject, items.split("|"), refs.split("|"), nom, note


def shelf_labels(key):
    short, model, subject, nom, items, refs, note = CARDS[key]
    q = FAMILIES[lab(key)]
    return (
        q + "   /   " + short.upper(),
        key,
        subject,
        model,
        (
            "Reference   " + model,
            "Check   " + nom,
            items.split("|")[0] + "   •   " + refs.split("|")[0],
            items.split("|")[-1] + "   •   " + refs.split("|")[-1],
        ),
    )


def icon(key, z, x=3.65, y=4.30, size=1.0):
    """Miniatures for stationery, not dimensional reference drawings."""
    i = int(key[1:])

    def pt(u, v):
        return x + size * u, y + size * v

    def ln(a, b, c, d, m=black, w=0.036):
        if abs(a - c) + abs(b - d) > 1e-5:
            stroke(*pt(a, b), *pt(c, d), z, size * w, m)

    def curve(points, m=black, w=0.036):
        for a, b in zip(points, points[1:]):
            ln(*a, *b, m, w)

    def arc(u, v, r, a=0, b=360, m=felt, w=0.022):
        if b - a == 360:
            ring((*pt(u, v), z + 0.005), r * size, w * size, m, zero, 40)
        else:
            curve(
                [
                    (
                        u + cos(pi / 180 * (a + (b - a) * j / 24)) * r,
                        v + sin(pi / 180 * (a + (b - a) * j / 24)) * r,
                    )
                    for j in range(25)
                ],
                m,
                2 * w,
            )

    def frame(a, b, c, d, m=black):
        curve([(a, b), (a, d), (c, d), (c, b), (a, b)], m)

    def txt(t, u, v, m=felt):
        written(t, *pt(u, v), z + 0.008, 0.29 * size, m, 0, True)

    def arrow(a, b, c, d, m=inkblue):
        ln(a, b, c, d, m, 0.045)
        r = ((a - c) ** 2 + (b - d) ** 2) ** 0.5
        for s in (-1, 1):
            ln(
                c,
                d,
                c + (0.24 * (a - c) + 0.1 * s * (b - d)) / r,
                d + (0.24 * (b - d) - 0.1 * s * (a - c)) / r,
                m,
            )

    def ruler(n, u, v, d, w, major=5):
        for j in range(n + 1):
            ln(u + d * j, v, u + d * j, v + w * (1 if j % major == 0 else 0.53), felt, 0.02)

    if i == 2:
        for k, m in ((1, inkblue), (-1, leather)):
            v = 0.76 * k
            frame(-1.89, v - 0.35, -1.44, v + 0.35)
            frame(-0.24, v - 0.55, 0.24, v + 0.55)
            frame(1.24, v - 0.45, 1.55, v + 0.45)
            arrow(-1.39, v, 1.21, v, m)
            txt("A" if k > 0 else "B", 1.85, v)
        ln(-0.53, -1.42, -0.53, 1.42, felt, 0.017)
    elif i == 3:
        frame(-0.58, -1.41, 0.58, 0.38)
        frame(-0.28, 0.38, 0.28, 1.29)
        frame(-0.55, 1.06, 1.38, 1.34)
        frame(0.58, -0.45, 1.43, -0.17)
        frame(1.44, -0.64, 1.92, 0.05)
        ruler(5, 1.51, -0.64, 0.072, 0.63, 1)
        arrow(-1.21, 0.64, -1.21, -0.97)
        txt("1 N", -1.29, 1.05)
    elif i == 4:
        for x0 in (-0.88, 0.91):
            arc(x0, 0.21, 0.74)
            for y0 in (-0.46, 0, 0.46):
                if x0 < 0:
                    ln(x0 + y0, -0.31, x0 + y0, 0.73, inkblue)
                else:
                    ln(x0 - 0.52, 0.21 + y0, x0 + 0.52, 0.21 + y0, leather)
        txt("P", -0.88, -0.95)
        txt("A", 0.91, -0.95)
    elif i == 6:
        ln(0, -1.24, 0, 1.24)
        ln(-1.94, 0, 1.94, 0, felt, 0.017)
        for a in (-1, 1):
            curve([(0.0, 1.24), (0.19 * a, 0.5), (0.19 * a, -0.5), (0.0, -1.24)])
            curve([(-1.89, a * 0.84), (0, a * 0.84), (1.74, -a * 0.63)], inkblue)
        ln(1.74, -1.26, 1.74, 1.26)
        txt("f", 0.84, -1.09)
    elif i == 7:
        arc(-0.02, 0, 1.39)
        for k in range(4):
            u, v = -0.02 + 0.86 * cos(k * pi / 2), 0.86 * sin(k * pi / 2)
            arc(u, v, 0.38)
            txt(["10", "40", "4", "20"][k], u, v)
        arc(1.52, 0, 0.146, m=leather)
        arrow(-1.78, -0.25, -1.17, -0.91)
    elif i == 8:
        for sign in (-1, 1):
            u = sign * 0.99
            arc(u, 0, 0.909)
            ruler(10, u - 0.72, 0, 0.144, 0.57)
            ruler(10, u - 0.72, 0, 0.144, -0.57)
            ln(u, -0.68, u, 0.68, leather)
        txt("500 µm", 0, -1.22)
    elif i in (9, 10):
        arc(0, 0, 1.37)
        if i == 9:
            arc(0, 0, 0.617)
            arc(0.62, 0, 0.147, m=leather)
            ln(-1.5, 0, 1.5, 0, inkblue)
            ln(0, -1.5, 0, 1.5, inkblue)
            arc(0, 0, 1.57, 23, 105, inkblue)
        else:
            curve(
                [(0.97 * cos(pi * k / 4) + 0.11, 0.97 * sin(pi * k / 4) + 0.08) for k in range(9)],
                leather,
                0.052,
            )
            arrow(-1.93, 0, -1.11, 0)
            arrow(1.83, 0, 1.25, 0)
    elif i == 12:
        arc(-0.32, 0, 1.39, 0, 180)
        arc(-0.32, 0, 1.13, 0, 180)
        frame(-1.71, -0.31, -1.01, 0)
        frame(0.37, -0.31, 1.94, 0)
        arc(-0.32, -0.15, 0.68)
        ruler(10, 0.88, -0.31, 0.095, 0.3)
        txt("OD", -0.32, -0.18)
    elif i == 13:
        arc(0, 0.72, 0.63)
        ln(0, 0.72, -0.42, 0.89)
        frame(-0.19, -0.44, 0.19, 0.05)
        frame(-0.48, -0.66, 0.48, -0.44)
        frame(-1.82, -0.87, 1.84, -0.66, inkblue)
        frame(-0.62, -1.37, 0.62, -0.88)
        curve([(0.51, 0.89), (1.42, 0.89), (1.42, -1.23), (0.61, -1.23)])
    elif i == 14:
        frame(-1.86, -0.99, 1.86, -0.46)
        frame(0.01, -0.46, 1.8, -0.23, leather)
        frame(-1.38, -0.46, -0.53, 0.96)
        frame(0.48, -0.22, 1.33, 1.18)
        txt("0", -0.99, 0.18)
        txt("µm", 0.92, 0.48)
    elif i == 15:
        curve(
            [
                (-1.83, -1.01),
                (-0.62, -1.01),
                (-0.62, -0.6),
                (0.31, -0.6),
                (0.31, -0.22),
                (1.24, -0.22),
                (1.24, -1.31),
                (-1.83, -1.31),
                (-1.83, -1.01),
            ]
        )
        frame(-1.78, -0.71, -1.52, 1.29)
        frame(-1.88, 0.41, -1.18, 0.9)
        curve([(-1.18, 0.58), (0.95, 0.58), (0.95, -0.16)], inkblue, 0.08)
        arrow(1.67, -1.28, 1.67, -0.19)
    elif i == 16:
        for a, c in ((-1, black), (1, leather)):
            arc(a, -0.69, 0.28)
            curve([(a, -0.69), (a, 0.31), (a * 1.42, 1.19)], c, 0.105)
        ln(-0.69, -0.69, 0.69, -0.69, inkblue)
        txt("COM", -1.0, -1.26)
        txt("Ω", 1.0, -1.26)
    elif i == 17:
        arc(0.08, -0.41, 0.46, m=leather)
        frame(-0.91, 0.51, 0.91, 1.29)
        curve(
            [
                (0.0, 0.51),
                (0.0, 0.14),
                (0.66, 0.14),
                (0.66, -0.83),
                (0.17, -1.11),
                (-0.57, -0.78),
                (-0.57, -0.41),
            ],
            inkblue,
            0.11,
        )
        arrow(-1.48, 1.32, -1.48, 0.24)
    elif i == 18:
        frame(-0.59, -0.28, 0.59, 0.28)
        for a in (-1, 1):
            curve(
                [(1.96 * a, 0.85), (0.93 * a, 0.85), (0.75 * a, 0), (0.61 * a, 0)], leather, 0.063
            )
            curve([(1.96 * a, -0.85), (0.93 * a, -0.85), (0.75 * a, 0)], inkblue, 0.063)
            txt("I", a * 1.46, 1.15)
            txt("V", a * 1.46, -1.15)
    elif i == 19:
        frame(-1.76, -0.91, 1.76, 0.93)
        arc(0, 0.05, 0.34)
        txt("G", 0, 0.05)
        ln(0, 0.93, 0, 0.39)
        ln(0, -0.29, -0.41, -0.91)
        for i0 in (-0.97, 0.97):
            frame(i0 - 0.4, 0.78, i0 + 0.4, 1.08)
        ruler(20, -1.76, -0.91, 0.176, -0.36)
    elif i == 20:
        for a in (-1.0, -0.5, 0, 0.5, 1.0):
            ln(-2, a, 2, a, felt, 0.012)
        for j in range(9):
            ln(-2 + j * 0.5, -1.2, -2 + j * 0.5, 1.2, felt, 0.012)
        curve(
            [
                (-2.0, -0.78),
                (-1.25, -0.78),
                (-1.25, 0.75),
                (0.30, 0.75),
                (0.30, -0.78),
                (1.48, -0.78),
                (1.48, 0.75),
                (2.0, 0.75),
            ],
            inkblue,
            0.059,
        )
    elif i == 21:
        frame(-1.91, -0.19, 1.91, 0.11)
        for a in (-1.4, 1.4):
            arc(a, -0.51, 0.31)
            ln(a - 0.41, -0.89, a + 0.41, -0.89)
        arrow(0, 1.39, 0, 0.23)
    elif i == 22:
        for a in (-1, 1):
            curve(
                [
                    (-1.64, a * 0.6),
                    (-1, a * 0.6),
                    (-0.58, a * 0.23),
                    (0.58, a * 0.23),
                    (1, a * 0.6),
                    (1.64, a * 0.6),
                ]
            )
            frame(a * 1.11, -0.87, a * 1.63, 0.87, inkblue)
        ln(-0.39, -0.23, -0.39, 0.23)
        ln(0.39, -0.23, 0.39, 0.23)
    elif i == 23:
        frame(-1.85, -0.96, 1.85, 0.96)
        for a in range(-2, 3):
            for v in (-0.47, 0.47):
                arc(0.69 * a, v, 0.17)
        arrow(-1.7, 0.47, 1.7, 0.47)
        txt("A", -1.93, 0.46)
    elif i == 24:
        curve([(-1.91, -1.08), (1.58, 0.86), (1.58, -1.08), (-1.91, -1.08)])
        curve([(-0.14, -0.07), (-0.47, 0.53), (0.59, 1.12), (0.92, 0.53)], inkblue)
        arc(-1.91, -1.08, 1.0, 0, 29, leather)
    elif i == 25:
        for y0 in (-1.16, 1.05):
            frame(-1, y0, 1.0, y0 + 0.17)
        curve([(-0.61 if j % 2 else 0.61, -0.98 + 0.18 * j) for j in range(12)], inkblue, 0.079)
        arrow(1.4, 1.19, 1.4, -0.58)
    elif i == 27:
        for j in range(3):
            v = 0.48 - 0.49 * j
            ln(-1.82, v, 1.81, v)
            frame(-0.91 + j * 0.6, v, -0.59 + j * 0.6, v + 0.34, inkblue)
        ruler(12, -1.51, -0.49, 0.25, -0.262)
    elif i == 28:
        for a in (-1, 1):
            curve([(0, 1.27), (0.75 * a, -0.36)])
            frame(0.75 * a - 0.21, -0.88, 0.75 * a + 0.21, -0.36)
        ln(-1.88, -0.62, 1.88, -0.62, inkblue)
        arc(0, 1.27, 2.19, 250, 290, inkblue)
    elif i == 29:
        arc(0, 0, 0.31)
        arc(0, 0, 1.31)
        ln(-1.91, 0, 1.91, 0, inkblue, 0.135)
        for j in (-1, 1):
            frame(j * 1.18, -0.36, j * 1.52, 0.36)
    elif i == 30:
        arc(0, 0, 1.37)
        arc(0, 0, 0.71)
        arc(-0.1, 0.174, 0.28, m=inkblue)
        for d in (-1, 1):
            ln(0.85 * d, 0, 1.88 * d, 0)
            ln(0, 0.85 * d, 0, 1.53 * d)
