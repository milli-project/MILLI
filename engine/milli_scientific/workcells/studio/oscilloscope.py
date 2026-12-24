"""Four-channel oscilloscope, spring-hook fixture and compensated probe.
The waveform comes from the experiment's captured port, with a display LUT.
"""

from math import pi, sin, cos
import numpy as np
from .machining import Plane, face, pos, half, radius, recolor, hide, hideone
from .atelier import black, steel, paper, ivory, mat, led, rubber, al, amber, void, cable
from .surfaces import (
    crystal,
    matte,
    jet,
    hard,
    nickel,
    brass,
    gold,
    oxide,
    steelblue,
    azure,
    indigo,
    ivor,
    leaf,
    wine,
    sea,
    resin,
    silver,
    ceram,
    peach,
    lacquer,
)
from .electronics import (
    egray,
    smoke,
    teal,
    boot,
    redmat,
    dialknob,
    indicator,
    smallkey,
    plateboard,
    board_edge,
    chip,
    track,
    silk,
    vias,
    solder,
    dip,
)
from .tooling import serial, plate, coax
from .dimensions import retouch, sapphire, shadow
from .projection import signal
from .accessories import bin_tray

lemon = mat("Yellow / Ch 1", "F3C52E", 0.02, 0.418, light=0.245)
mint = mat("Green / Ch 2", "64B87E", 0.04, 0.411)
aqua = mat("Blue / Ch 3", "399CCD", 0.036, 0.395)
mauve = mat("Violet / Ch 4", "BC77C3", 0.06, 0.44)
typeface = mat("LCD type / upper", "DBEAF5", 0.025, 0.48, light=0.91)
cyan = mat("LCD / cyan", "78D3E7", 0.02, 0.43, light=0.88)
glow = mat("LED run", "72D77B", 0.04, 0.39, light=1.26)
screen = mat("Scope LCD", "0C141C", 0.001, 0.41)
grid = mat("Raster grid", "2A415A", 0.02, 0.4, light=0.46)
frame = mat("Key surround", "2B3D50", 0.12, 0.43, 54)
slate = lacquer("Graphite moulding", "2E343F", 0.06, 0.374)
keys = mat("Dome keys", "B3BCBC", 0.03, 0.453, 55)
channels = (lemon, mint, aqua, mauve)


def scope_lcd(r, p, active):
    # The physical glass and panel have a 195 × 124 mm clear opening.
    d = p.shift(-62.0, 10.0, 3.01)
    for s in (-1, 1):
        d.box(0, s * 63.1, -1.4, 197.8, 2.69, 3.42, smoke, 1.12)
        d.box(s * 98.52, 0, -1.47, 2.44, 125.97, 3.54, smoke, 0.92)
    d.box(0, 0, 0.051, 193.53, 122.99, 0.061, screen, 0.025)
    d.box(0, 55.11, 0.139, 191.29, 9.73, 0.109, frame, 0.039)
    d.label("MILLI", -83.6, 55.33, 0.218, 4.78, typeface, True)
    d.box(-61.9, 55.12, 0.25, 18.68, 6.22, 0.131, mint if active else redmat, 0.06)
    d.label(
        "RUN" if active else "STOP", -61.9, 55.12, 0.345, 3.62, screen if active else typeface, True
    )
    d.label("Time", -43.67, 55.12, 0.268, 3.56, cyan)
    d.label("400 µs/div", -23.22, 55.06, 0.268, 4.26, typeface, True)
    d.label("DC", -2.18, 55.06, 0.268, 3.54, cyan, True)
    for i in range(21):
        x = 7.73 + i * 2.13
        d.line(x, 55.42, x, 55.42 + (2.21 if not i % 5 else 1.13), 0.251, 0.223, cyan)
    d.line(7.71, 55.33, 50.54, 55.33, 0.258, 0.216, cyan)
    d.strokes(
        [(26.41, 54.11, 29.02, 52.27, 0.79), (29.02, 52.27, 31.63, 54.11, 0.79)], 0.266, lemon
    )
    d.label("CH1", 61.39, 55.22, 0.304, 4.1, lemon, True)
    d.label("EDGE", 81.25, 55.22, 0.327, 3.97, cyan, True)
    if active:
        signal(
            r,
            d,
            "scope",
            -16.0,
            0.0,
            0.285,
            147.0,
            96.0,
            gain=1.84,
            base="071021",
            tone=[
                (0.0, "060C17"),
                (0.005, "091425"),
                (0.00912, "23354A"),
                (0.0145, "344D63"),
                (0.044, "C08B21"),
                (0.111, "E6B731"),
                (0.42, "FFE159"),
                (0.795, "FFF084"),
                (1.0, "FFFFC5"),
            ],
        )
    else:
        # An idle, unconnected scope has a graticule only. The hook trial is mechanical.
        d.strokes(
            [(-89.5 + x * 14.7, -48, -89.5 + x * 14.7, 48, 0.131) for x in range(11)]
            + [(-89.5, y * 9.6, 57.5, y * 9.6, 0.131) for y in range(-5, 6)],
            0.25,
            grid,
        )
    d.strokes(
        [(-16.0 + x * 2.94, -1.12, -16.0 + x * 2.94, 1.12, 0.105) for x in range(-25, 26)]
        + [(-17.03, y * 1.92, -14.97, y * 1.92, 0.105) for y in range(-25, 26)],
        0.323,
        oxide,
    )
    d.label("T", -16, 48.43, 0.38, 3.38, lemon, True)
    d.label("1", -92.86, -18.39, 0.36, 4.17, lemon, True)
    d.line(-91.78, -18.4, -89.91, -18.4, 0.367, 0.637, lemon)
    d.label("Channel  1", 76.39, 45.27, 0.261, 4.22, lemon, True)
    for j, (label, value) in enumerate(
        [
            ("Coupling", "DC"),
            ("Probe", "10 : 1"),
            ("Invert", "Off"),
            ("Trigger", "Rising"),
            ("Source", "CH 1"),
        ]
    ):
        y = 30.97 - 17.73 * j
        d.box(76.8, y, 0.199, 32.87, 16.33, 0.077, frame, 0.034)
        d.box(60.67, y, 0.25, 0.96, 16.33, 0.082, lemon if not j else grid, 0.038)
        d.label(label, 76.6, y + 3.32, 0.293, 3.29, cyan)
        d.label(value, 76.6, y - 2.82, 0.296, 3.93, typeface, True)
        # These five keys are aligned with the five soft menus.
        p.box(45.72, y + 10.0, 0.48, 12.81, 10.21, 1.48, jet, 0.69)
        p.box(45.72, y + 10.0, 1.98, 11.21, 8.77, 3.39, keys, 1.61)
        p.line(42.46, y + 10.0, 46.35, y + 10.0, 3.69, 0.56, egray)
    d.box(0, -55.07, 0.128, 191.07, 9.53, 0.092, frame, 0.044)
    for i, color in enumerate(channels):
        x = -90.92 + i * 32.01
        d.box(x, -55.12, 0.215, 6.16, 6.03, 0.086, color, 0.032)
        d.label(str(i + 1), x, -55.12, 0.279, 4.06, jet, True)
        val = "261 mV" if not i and active else "Off" if i else "250 mV"
        d.label(val, x + 14.38, -55.12, 0.271, 3.9, lemon if not i else silver, True)
    d.label("CAL    1.000 kHz" if active else "NO INPUT", 60.23, -55.11, 0.32, 4.11, cyan, True)
    # A thin, low-reflection protective layer. The packed UV atlas sits behind it.
    film = crystal("AR-coated display", "FFFFFF", 1.0, 0.0, 1.14, 0.054)
    film.node_tree.nodes.get("Principled BSDF").inputs["Coat Weight"].default_value = 0.035
    d.box(0, 0, 0.702, 194.61, 123.72, 0.48, film, 0.21)


def bnc(p, x, y, band):
    q = p.shift(x, y)
    q.disc(0, 0, 1.28, 10.32, 2.56, band, 0.54)
    q.disc(0, 0, 3.33, 8.91, 2.72, hard, 0.452, n=6)
    q.sleeve(0, 0, 9.46, 4.31, 6.03, 12.11, nickel, 0.267)
    q.sleeve(0, 0, 5.97, 4.01, 6.64, 2.71, steel, 0.175)
    q.sleeve(0, 0, 15.61, 4.42, 5.92, 2.75, hard, 0.194)
    q.sleeve(0, 0, 11.38, 1.43, 4.29, 7.83, ceram, 0.163)
    q.sleeve(0, 0, 11.72, 0.703, 1.626, 7.69, brass, 0.123)
    q.disc(0, 0, 11.34, 0.804, 3.12, void, 0.103)
    for a in (0, 180):
        q.shift(0, 0, 11.88, a=a, bank=90).disc(0, 0, 5.89, 1.17, 2.39, hard, 0.198)
    return q


def controls(r, p, active):
    p.box(112.46, 21.04, 0.079, 117.33, 145.82, 0.278, frame, 0.137)
    p.box(111.62, -51.82, 0.229, 118.12, 1.17, 0.115, teal, 0.047)
    for j, (left, right) in enumerate(
        [("SCALE", "LEVEL"), ("POSITION", "OFFSET"), ("TIME/DIV", "DELAY"), ("INTENSITY", "ENTRY")]
    ):
        y = -35.0 + 37 * j
        for k, title in enumerate((left, right)):
            x = 76.0 + 61 * k
            if active:
                hideone(r, f"key/{k}/{j}")
            p.disc(x, y, 0.672, 12.05, 1.01, jet, 0.38)
            p.sleeve(
                x,
                y,
                1.25,
                10.11,
                11.87,
                0.838,
                lemon if not k and j < 2 else nickel if j == 2 else oxide,
                0.242,
            )
            p.disc(x, y, 8.48, 10.24, 15.26, keys, 0.887)
            p.grip(x, y, 9.66, 10.50, 12.09, ivor, 49, 0.384)
            p.disc(x, y, 16.08, 9.12, 1.82, keys, 0.79)
            p.disc(x, y, 16.93, 6.94, 0.128, ivor, 0.063)
            p.label(title, x, y + 14.24, 0.328, 2.778, paper, True)
            if j != 0:
                p.label(
                    ("PUSH  ZERO" if j != 3 else "PUSH  SET"),
                    x,
                    y - 14.43,
                    0.33,
                    2.22,
                    silver,
                    True,
                )
            p.strokes(
                [
                    (
                        x + 12.72 * cos(a),
                        y + 12.72 * sin(a),
                        x + 13.61 * cos(a),
                        y + 13.61 * sin(a),
                        0.235,
                    )
                    for a in np.linspace(-2.91, -0.23, 11)
                ],
                0.909,
                ivory,
            )
        for k, title in enumerate(
            [
                ("1", "2", "3", "4"),
                ("COUPLING", "MATH", "REF", "FFT"),
                ("HORIZ", "ZOOM", "CURSOR", "MEAS"),
                ("RUN", "SINGLE", "AUTO", "UTIL"),
            ][j]
        ):
            x = 97.61 + 17.19 * (k % 2)
            yy = y + (5.29 if k < 2 else -5.29)
            cap = (
                channels[k]
                if j == 0
                else (mint if active else redmat)
                if j == 3 and k == 0
                else (lemon if j == 3 and k == 2 else keys)
            )
            smallkey(p, x, yy, 0.40, 14.96, 8.24, title, cap, jet)
        for l, title in enumerate(
            [("TRIG", "50 %"), ("EDGE", "FORCE"), ("ACQ", "SAVE"), ("PRINT", "HELP")][j]
        ):
            smallkey(
                p,
                160.24,
                y + (5.53 if not l else -5.53),
                0.38,
                14.59,
                8.63,
                title,
                steelblue,
                paper,
            )
    for j, tag in enumerate(
        ["FILE", "DISPLAY", "CURSOR", "MEASURE", "WAVEFORM", "ANALYZE", "DEFAULT"]
    ):
        smallkey(p, -142.91 + j * 27.04, -58.49, 0.028, 23.54, 6.74, tag, keys, jet)
    for j, x in enumerate((-87, -17, 53, 123)):
        if active:
            hideone(r, "input/" + str(3 - j))
        bnc(p, x, -76.0, channels[j])
        p.label("CH " + str(j + 1), x + 21.23, -73.71, 0.172, 4.71, jet, True)
        p.label("1 MΩ", x + 21.22, -79.26, 0.168, 3.11, matte, True)
        p.line(x + 11.95, -84.72, x + 30.54, -84.72, 0.163, 0.974, channels[j], 0.079)
    for x, name in ((-137.0, "CAL"), (-159.0, "GND")):
        p.disc(x, -76, 0.514, 6.43, 1.31, frame, 0.34)
        p.disc(x, -76, 2.88, 5.11, 3.95, matte, 0.454)
        p.disc(x, -76, 7.21, 2.81, 8.16, hard, 0.53)
        p.sleeve(x, -76, 10.55, 1.07, 2.79, 3.62, nickel, 0.31)
        p.disc(x, -76, 10.32, 1.21, 0.591, void, 0.063)
        p.label(name, x, -86.22, 0.087, 3.45, jet, True)
    p.label("1 kHz", -119.11, -76.96, 0.142, 3.61, matte, True)
    p.strokes(
        [
            (-126, -72.91, -122, -72.91, 0.4),
            (-122, -72.91, -122, -69.03, 0.4),
            (-122, -69.03, -115, -69.03, 0.4),
            (-115, -69.03, -115, -72.91, 0.4),
            (-115, -72.91, -111, -72.91, 0.4),
        ],
        0.16,
        matte,
    )
    p.box(-137.24, 85.41, 0.382, 54.08, 12.66, 0.822, teal, 0.31)
    p.label("M I L L I", -137.24, 85.41, 0.829, 7.51, paper, True)
    p.label("DSO   4", -87.09, 85.33, 0.142, 7.14, jet, True)
    p.label("DIGITAL  STORAGE  OSCILLOSCOPE", -17.23, 85.31, 0.155, 4.52, egray, True, fit=92.32)
    p.disc(44.61, 81.16, 1.14, 6.94, 2.44, jet, 0.87)
    p.sleeve(44.61, 81.16, 2.37, 4.86, 5.91, 0.443, glow, 0.132)
    p.disc(44.61, 81.16, 2.81, 4.53, 1.79, smoke, 0.718)
    p.sleeve(44.61, 81.16, 3.74, 1.88, 2.31, 0.069, paper, 0.03, n=33, a=122, span=296)
    p.line(44.61, 81.48, 44.61, 84.23, 3.75, 0.45, paper)


def scope(r, active):
    p = Plane(r, None, "front", (582.5, 0, 112))
    if active:
        retouch(
            r,
            [
                ("stand-1 stand1", rubber, 2.24),
                ("scope/case", ivor, 9.37),
                ("scope/front", keys, 5.92),
                ("scope/glass", screen, 1.21),
            ],
        )
    else:
        p.box(0, 0, -82.5, 361.0, 200.0, 139.0, ivor, 9.37)
        p.box(0, 0, -6.5, 358.0, 196.0, 13.0, keys, 5.92)
        p.box(-62, 10, 1.5, 195.0, 124.0, 3.0, screen, 1.21)
        for i in (-1, 1):
            p.box(i * 137.0, -106.0, -82.5, 24.0, 12.0, 111.0, rubber, 2.24)
    p.box(0, 0, -13.48, 359.41, 197.23, 2.47, slate, 1.21)
    p.box(0, 0, -19.31, 361.46, 200.63, 8.77, ivor, 3.26)
    for a in (-1, 1):
        s = p.shift(a * 180.54, 0, -85.41, bank=90 * a)
        s.box(4.37, -10.24, 0.42, 89.71, 105.29, 1.96, oxide, 0.962)
        for j in range(26):
            y = -55.24 + 3.6 * j
            s.box(4.31, y, 1.51, 81.55, 1.64, 0.842, jet, 0.362)
            s.line(-35.24, y - 0.62, 44.01, y - 0.62, 1.93, 0.228, ivor)
        s.disc(0, 67.28, 1.18, 15.71, 5.11, egray, 0.729)
        s.disc(0, 67.28, 5.23, 12.29, 4.98, slate, 0.954)
        s.sleeve(0, 67.28, 7.77, 8.19, 10.18, 0.67, nickel, 0.219)
        s.bolt(0, 67.28, 7.81, 4.87, hard, 0.517)
        for x in (-50.1, 51.66):
            for y in (-85.3, 85.3):
                s.bolt(x, y, 0, 2.94, egray, 0.13, "cross")
        p.box(a * 157.87, -99.72, -81.11, 9.22, 1.13, 109.1, oxide, 0.512)
        p.box(a * 174.31, 0, -147.78, 8.24, 175.48, 12.64, steelblue, 4.04)
    top = p.shift(0, 100.0, -83.0, tilt=-90)
    for s in (-1, 1):
        top.box(147.33 * s, 0, 0.19, 33.42, 107.31, 0.67, ivor, 0.327)
        for j in range(20):
            top.box(147.41 * s, -44.71 + j * 4.68, 0.511, 27.71, 2.29, 0.74, slate, 0.34)
        top.box(103.41 * s, 3.94, 0.31, 15.33, 102.64, 0.782, keys, 0.291)
        top.box(102.64 * s, 22.33, 5.14, 11.71, 79.77, 10.52, egray, 4.73)
        top.box(102.64 * s, -15.79, 5.29, 14.11, 20.62, 12.25, slate, 3.11)
        top.bolt(102.64 * s, -15.83, 11.13, 3.84, nickel, 0.31, "slot")
    top.box(0.01, 55.41, 6.06, 206.7, 16.8, 11.02, egray, 4.16)
    top.box(0.01, 55.46, 5.86, 155.6, 17.27, 12.22, smoke, 4.18)
    for j in range(13):
        top.box(-68.9 + j * 11.21, 55.49, 11.98, 3.13, 11.82, 0.99, rubber, 0.407)
    plate(
        top,
        34.21,
        -21.49,
        0.116,
        83.48,
        23.83,
        "DSO    •    SERIES  4",
        "M I L L I       /       INSTRUMENTATION",
        ivory,
        jet,
    )
    serial(top, -35.68, -21.49, 0.041, 43.34, 14.81, "ED04   660 0314")
    rear = p.shift(0, 0, -152, bank=180)
    rear.bolts(163.31, 83.44, 3.14, 0.01, m=steel, raised=0.377)
    rear.box(29.72, -18.83, 0.21, 116.42, 73.33, 0.7, keys, 0.32)
    rear.box(29.72, -18.83, 0.671, 110.26, 68.26, 0.31, egray, 0.14)
    serial(rear, 29.72, -18.83, 0.872, 72.41, 21.73, "LAB DSO 4    660 0314")
    rear.label(
        "MILLI     /     DIGITAL  STORAGE   OSCILLOSCOPE",
        29.72,
        3.21,
        0.887,
        3.86,
        paper,
        True,
        fit=92.42,
    )
    rear.box(-125.92, -31.42, 2.48, 51.12, 34.11, 5.64, slate, 2.1)
    rear.box(-125.92, -31.42, 7.61, 29.73, 21.69, 14.92, rubber, 3.52)
    rear.disc(-125.92, -31.42, 19.74, 7.78, 14.22, rubber, 1.02)
    for j in range(4):
        rear.sleeve(-125.92, -31.42, 16.48 + 2.51 * j, 6.26, 8.56, 1.18, egray, 0.41)
    # Service cord falls behind the housing, then turns away at bench level.
    # Keep the run on the free side of the stack of handbooks.
    rear.wire(
        [
            (-125.92, -31.42, 25.21),
            (-125.92, -31.42, 45.13),
            (-112.0, -43.1, 79.68),
            (-88.0, -85.4, 99.57),
            (-48.0, -103.89, 117.44),
            (-10.0, -108.21, 144.46),
            (6.0, -108.31, 179.46),
            (8.0, -108.34, 241.38),
            (9.0, -112.92, 254.41),
            (12.0, -160.0, 259.81),
        ],
        3.22,
        cable,
    )
    controls(r, p, active)
    scope_lcd(r, p, active)
    return p


def coax_feed(r, p):
    # Global bench coordinates (right, back, height) in mm, follows the two RF bosses.
    q = Plane(r, None, "top", (0.0, 0.0, 0.0))
    for j in (-1, 1):
        cap = face(r, "rf" + str(j), "left" if j == 1 else "right")
        cap.sleeve(0, 0, -3.31, 3.81, 6.51 if j < 0 else 5.13, 3.98, hard, 0.42, n=6)
        cap.disc(0, 0, 3.63, 4.13, 7.84, slate, 1.02)
        cap.sleeve(0, 0, 1.27, 3.52, 4.74, 2.21, nickel, 0.39)
        for i in range(5):
            cap.disc(0, 0, 5.91 + i * 1.63, 4.07 - 0.27 * i, 1.13, slate, 0.29)
        cap.disc(0, 0, 9.08, 2.86, 6.23, smoke, 0.31)
    a = p.shift(-87, -76, 0)
    a.sleeve(0, 0, 16.62, 5.97, 8.62, 13.06, hard, 0.53)
    a.grip(0, 0, 20.19, 8.97, 6.05, hard, 56, 0.39)
    a.disc(0, 0, 24.63, 7.44, 4.15, nickel, 0.47)
    a.disc(0, 0, 30.83, 6.77, 10.04, smoke, 0.62)
    a.disc(0, 0, 30.89, 6.92, 3.53, lemon, 0.263)
    for i in range(5):
        a.disc(0, 0, 35.19 + 2.12 * i, 6.38 - 0.62 * i, 1.585, slate, 0.42)
    a.disc(0, 0, 40.27, 3.18, 10.22, rubber, 0.41)
    q.wire(
        [
            (-87.0, 537.51, 36.0),
            (-87.0, 518.23, 36.0),
            (-74.34, 494.41, 29.84),
            (-40.31, 480.13, 18.83),
            (-9.19, 473.41, 12.64),
            (21.51, 464.45, 12.39),
            (41.29, 447.81, 11.1),
            (46.85, 418.63, 21.63),
            (26.21, 397.03, 36.97),
            (0.72, 393, 43.29),
            (-21.9, 393.0, 43.5),
        ],
        2.23,
        cable,
    )
    # Probe point is fitted to CAL, the ground return is fitted to GND.
    b = p.shift(-137.0, -76.0, 0.0)
    b.disc(0, 0, 16.91, 0.777, 11.99, nickel, 0.23)
    for v, z, d, m in (
        (2.21, 25.11, 5.46, matte),
        (3.66, 31.42, 7.43, resin),
        (4.66, 40.38, 11.12, oxide),
        (5.14, 48.14, 5.53, black),
        (9.28, 54.39, 7.41, rubber),
        (7.19, 62.42, 9.62, slate),
        (7.46, 69.54, 4.9, lemon),
        (6.62, 91.27, 39.12, slate),
        (5.69, 114.26, 7.42, black),
        (4.38, 123.21, 11.23, smoke),
        (3.16, 134.78, 12.32, resin),
    ):
        b.disc(0, 0, z, v, d, m, 0.41)
    for j in range(6):
        b.sleeve(0, 0, 116.31 + 2.34 * j, 3.15, 5.59 - 0.21 * j, 0.92, smoke, 0.259)
    p.shift(-137, -76, 40.33).sleeve(0, 0, -1.87, 4.43, 5.06, 4.13, hard, 0.42)
    q.wire(
        [
            (-137, 540.32, 40.53),
            (-144.6, 540.1, 46.0),
            (-157.31, 545.62, 47.11),
            (-159.0, 552.1, 38.14),
            (-159.0, 557.0, 36.0),
        ],
        1.37,
        cable,
    )
    p.disc(-159, -76, 18.88, 3.94, 12.79, smoke, 0.723)
    p.disc(-159, -76, 25.41, 2.22, 5.92, rubber, 0.698)
    p.disc(-159, -76, 12.82, 0.941, 5.4, nickel, 0.16)
    q.wire(
        [
            (-137.0, 442.04, 36.0),
            (-137.0, 424.0, 36.0),
            (-158.0, 396.8, 30.41),
            (-166.03, 375.4, 31.37),
            (-157.0, 357.5, 34.02),
            (-131.06, 359.4, 40.46),
            (-116.48, 385.5, 43.38),
            (-109.46, 393.0, 43.5),
            (-103.02, 393.0, 43.5),
        ],
        2.02,
        cable,
    )
    for x in (489.1, 504.2):
        t = q.shift(-137.0, x, 7.0)
        t.box(0, 0, 1.86, 37.66, 14.41, 3.73, egray, 1.28)
        t.box(0, 0, 12.21, 16.11, 11.42, 20.41, steel, 1.43)
        t.box(0, 0, 21.15, 20.61, 12.29, 2.51, rubber, 0.99)
        for i in (-1, 1):
            t.bolt(i * 14.36, 0, 3.72, 2.01, nickel, 0.48)
            t.box(i * 8.45, 0, 25.18, 3.59, 11.24, 10.76, rubber, 1.21)
    u = Plane(r, None, "top", (489, 137, 42.68))
    u.label("10×", 0, -0.43, 0.014, 2.55, paper, True, 90, fit=12.45)


def accessory_set(r):
    # Bench inspection kit. Loose caps, trim tools and coaxial standards are
    # physically supported by a shaped insert, clear of the manipulator.
    t = Plane(r, None, "top", (704.0, -372.0, 0), -9.42)
    p = bin_tray(t, 244.0, 189.2, slate)
    p.box(0, -5.75, 3.34, 233.1, 166.8, 6.66, frame, 2.31)
    p.box(-68.91, 83.1, 0.27, 84.27, 9.21, 0.481, ivory, 0.198)
    p.label("PROBE   ACCESSORIES", -68.91, 83.1, 0.529, 4.29, smoke, True)
    serial(p, 77.92, 82.54, 0.15, 61.18, 10.71, "ACC    10X   210169")
    for i in range(3):
        x = -86.4 + i * 47.86
        p.box(x, -0.4, 6.723, 40.0, 137.1, 0.317, jet, 0.151)
        p.box(x, -0.4, 6.897, 23.51, 134.9, 0.231, rubber, 0.11)
        p.label(["1.4", "1.8", "2.5"][i] + "   mm", x, -78.41, 6.79, 4.58, paper, True)
        p.line(x - 14.0, 72.01, x + 14.0, 72.01, 6.748, 0.622, oxide)
        a = p.shift(x, 0.74, 15.22, a=[-1.59, 0.81, 1.44][i], tilt=90)
        for z, h, v, m in (
            (-61.46, 7.3, 7.66, ivor),
            (-55.37, 5.62, 6.65, slate),
            (-23.42, 57.66, 8.19, [redmat, azure, sea][i]),
            (8.11, 5.41, 7.87, smoke),
            (18.69, 16.12, 6.56, slate),
            (27.45, 3.19, 8.16, [redmat, azure, sea][i]),
            (45.62, 33.61, 1.89, ceram),
        ):
            a.disc(0, 0, z, v, h, m, 0.476)
        a.box(0, 0, 64.46, [1.4, 1.8, 2.5][i], 0.57, 4.12, ceram, 0.039)
        a.grip(0, 0, 18.0, 6.68, 10.71, resin, 46, 0.21)
        a.sleeve(0, 0, -48.31, 7.91, 8.23, 1.89, ivory, 0.172)
        a.sleeve(0, 0, 1.56, 7.91, 8.24, 2.18, jet, 0.19)
        p.label("CERAMIC", x, 22.63, 23.619, 2.51, ivory, True, 90)
    for j in range(2):
        for i in range(3):
            x = 56.18 + 38.8 * j
            y = 52.44 - 46.17 * i
            a = p.shift(x, y, 6.65)
            a.disc(0, 0, 0.231, 15.43, 0.624, jet, 0.137)
            a.sleeve(0, 0, 0.61, 9.87, 12.78, 0.76, slate, 0.134)
            a.disc(0, 0, 3.87, 9.37, 7.06, nickel, 0.588, n=6)
            a.disc(0, 0, 10.89, 7.77, 7.18, hard, 0.532)
            a.grip(0, 0, 11.3, 7.91, 4.23, hard, 51, 0.23)
            a.disc(0, 0, 16.24, 7.33, 4.46, [lemon, aqua, mauve][i], 0.54)
            a.sleeve(0, 0, 22.49, 4.51, 6.73, 9.71, nickel, 0.32)
            a.sleeve(0, 0, 20.32, 1.29, 4.51, 6.22, ceram, 0.319)
            a.disc(0, 0, 21.65, 1.12, 6.98, brass, 0.274)
            a.label(["50 Ω", "75 Ω", "BNC"][i], 0, -19.64, 0.09, 3.87, paper, True)
    plate(p, 75.09, -76.39, 6.78, 69.11, 13.92, "COAXIAL   /   LAB  4", None, teal, paper)


def compensate(r):
    accessory_set(r)
    p = scope(r, True)
    plateboard(r, "ESD", "PASSIVE PROBE     •     10×", "LF   COMPENSATION    /    1 kHz")
    coax_feed(r, p)
    retouch(
        r,
        [
            ("tray", matte, 1.83),
            ("rack/boss-1 rack/boss1", hard, 1.14),
            ("vise/base", steelblue, 1.41),
            ("vise/bed", silver, 1.37),
            ("vise/jaw-1 vise/jaw1", slate, 0.62),
            ("compensator", egray, 1.46),
            ("insulation", ceram, 0.034),
            ("screwdriver/edge", ceram, 0.018),
            ("screwdriver/rod", ceram, 0.081),
            ("screwdriver/lip", azure, 0.383),
            ("screwdriver/socket", slate, 0.71),
            ("screwdriver/handle", azure, 1.45),
            ("screwdriver/ferrule", smoke, 0.266),
            ("screwdriver/cap", ivor, 0.631),
            ("rotor/floor", brass, 0.014),
        ],
    )
    q = face(r, "vise/base")
    q.bolts(62.11, 44.63, 2.42, 0, m=hard, raised=0.608)
    plate(
        q,
        0,
        -41.27,
        0.062,
        74.13,
        11.68,
        "MILLI   /   LF  ADJUST",
        "CC  20    •    PASSIVE  PROBE",
        jet,
        paper,
    )
    q = face(r, "vise/base", "front")
    q.box(0, 0, 0.331, 88.23, 9.28, 0.809, jet, 0.36)
    q.label("PASSIVE    /    10×", 0, 0.093, 0.771, 4.87, ivory, True)
    for i in (-1, 1):
        q = face(r, "vise/jaw" + str(i))
        q.bolts(16.8, 3.42, 1.25, 0, m=hard, raised=0.297)
        q = face(r, "vise/bolt" + str(i))
        q.bolt(0, 0, -0.321, 2.72, nickel, 0.294)
        q = face(r, "vise/bed")
        for j in (-1, 1):
            q.bolt(j * 31.0, i * 25.14, 0, 2.3, hard, 0.334)
        s = face(r, "rack/boss" + str(i), "front" if i == -1 else "rear")
        s.line(-0.13, -14.81, -0.13, 14.81, 0.041, 4.1, oxide)
        s.bolt(0.12, -13.67, 0.05, 1.71, steel, 0.41)
        s.bolt(0.12, 13.67, 0.05, 1.71, steel, 0.41)
    q = face(r, "tray")
    q.bolts(29, 27, 1.96, 0, raised=0.476)
    q.disc(0, 0, 0.146, 14.11, 0.633, rubber, 0.23)
    q.sleeve(0, 0, 0.577, 2.18, 6.63, 0.642, slate, 0.245)
    q.label("CERAMIC", 0, -25.27, 0.083, 4.17, paper, True)
    q.label("2.2  ×  0.62   mm", 0.082, 25.87, 0.104, 3.44, paper, True)
    hide(r, "rack/lip/")
    q = Plane(r, "rack/lip/00", origin=(326, -135, 60.5))
    q.sleeve(0, 0, 0, 4.0, 15.0, 3.0, steel, 0.26, n=80)
    q.sleeve(0, 0, 0.341, 13.83, 15.039, 0.714, slate, 0.134)
    q.sleeve(0, 0, 1.416, 10.36, 12.93, 0.388, oxide, 0.049)
    q = Plane(r, "screwdriver/socket")
    q.grip(0, 0, 0.357, 6.29, 8.11, egray, 36, 0.169)
    q.sleeve(0, 0, -5.3, 5.71, 6.28, 1.47, peach, 0.27)
    q = face(r, "screwdriver/handle", "front")
    q.label("M I L L I", 0, 13.31, 0.038, 2.64, paper, True)
    q.label("2.2", 0, 4.57, 0.024, 4.26, paper, True)
    q.label("CERAMIC", 0, 0.166, 0.026, 2.36, paper, True)
    for j in range(4):
        q.line(-4.97, -15.57 + 2.41 * j, 4.97, -15.57 + 2.41 * j, 0.038, 0.61, steelblue)
    q = face(r, "screwdriver/cap")
    q.sleeve(0, 0, 0.044, 5.6, 6.67, 0.126, azure, 0.021)
    q.line(0, -4.0, 0, 4.0, 0.093, 1.89, slate)
    q = face(r, "compensator")
    q.bolts(17.86, 7.04, 1.03, 0, m=oxide, raised=0.16, drive="cross")
    q.line(-18.7, -4.59, -5.01, -4.59, 0.061, 0.47, lemon)
    q.label("10×", -12.16, -1.56, 0.052, 4.43, paper, True)
    q.label("LF   COMP", -11.43, 3.34, 0.063, 2.23, paper, True)
    q.label("BNC", 11.69, 1.28, 0.064, 2.65, paper, True)
    q.strokes(
        [
            (7, -2.73, 15, -2.73, 0.343),
            (13, -4.01, 15, -2.73, 0.343),
            (13, -1.45, 15, -2.73, 0.343),
        ],
        0.05,
        paper,
    )
    q.sleeve(0, 0, 0.264, 3.62, 5.43, 0.614, slate, 0.196)
    q.sleeve(0, 0, 0.72, 3.59, 4.71, 0.69, hard, 0.156)
    for a in range(-90, 91, 10):
        t = q.shift(a=a)
        t.line(0, 5.98, 0, 7.8 if a % 30 == 0 else 7.06, 0.069, 0.168, paper)
    # Preserve the exact radial clearance and the cut-out in the brass rotor.
    hide(r, "throat/")
    q = Plane(r, "throat/00", origin=(393.0, 62.0, 51.95))
    q.sleeve(0, 0, 0, 1.52, 3.45, 2.15, resin, 0.049, n=108)
    q.sleeve(0, 0, 1.039, 2.45, 2.77, 0.088, oxide, 0.014)
    q.sleeve(0, 0, 0.71, 3.26, 3.457, 0.114, peach, 0.013)


def wire_coupon(r):
    plateboard(r, "plate", "SPRING   HOOK   /   S17", "RETENTION TEST   •   0.10 N")
    retouch(
        r,
        [
            ("standoff", silver, 1.44),
            ("bent-flange", hard, 0.799),
            ("mast", frame, 1.62),
            ("guide-mount", steelblue, 1.11),
            ("tail", egray, 1.17),
            ("bridge", smoke, 0.51),
            ("riser", nickel, 0.28),
            ("barrel/grip", smoke, 1.14),
            ("barrel/tube", slate, 0.219),
            ("barrel/neck", resin, 0.071),
            ("barrel/blue", azure, 0.214),
            ("barrel/safety", rubber, 0.411),
            ("yoke/link", hard, 0.76),
            ("yoke/rib yoke/ear", smoke, 0.42),
            ("sleeve/grip", azure, 1.19),
        ],
    )
    q = face(r, "standoff", "front")
    plate(
        q, 0, -0.34, 0.046, 45.91, 22.67, "TP   1   /   2", "5.08   mm    JUMPER", steelblue, paper
    )
    q = face(r, "bent-flange")
    q.bolts(19.42, 24.99, 1.32, 0, m=slate, raised=0.271)
    p = board_edge(r, "testboard")
    for i in (-1, 1):
        for j in (-1, 1):
            n = f"insulator/{i}/{j}"
            Plane(r, n).disc(0, 0, -0.29, 3.55, 5.21, brass, 0.121, n=6)
            p.sleeve(13.0 * j, 20.0 * i, 0.031, 1.61, 3.17, 0.141, nickel, 0.05)
            p.bolt(13.0 * j, 20.0 * i, 0.143, 2.31, hard, 0.634, "cross")
        for n, x in (("loop", 0), ("neighbor", 8)):
            recolor(r, n, nickel)
            recolor(r, f"{n}/{i}/pin", nickel)
            recolor(r, f"{n}/{i}/fillet", solder)
            p.sleeve(x, 2.54 * i, 0.056, 1.31, 1.61, 0.098, gold, 0.032)
            p.sleeve(x, 2.54 * i, 0.073, 1.68, 1.81, 0.069, jet, 0.016)
            p.torus(x, 2.54 * i, 0.355, 0.633, 0.133, solder)
            track(
                p,
                [
                    (x, 4.07 * i),
                    (x, 8.88 * i),
                    (x - 3.11, 11.99 * i),
                    (x - 3.11, 19.2 * i),
                    (x - 5.1, 21.19 * i),
                    (x - 5.1, 24.0 * i),
                ],
                0.46,
            )
            vias(p, [(x, 8.87 * i), (x - 3.11, 18.19 * i)])
    for j, x in enumerate((0, 8)):
        silk(p, x, 0, 5.16, 10.43)
        p.label("TP" + str(j + 1), x, -7.37, 0.036, 1.86, paper, True)
        p.label("A" if not j else "B", x, 7.16, 0.048, 1.78, paper, True)
        for i in (1, -1):
            chip(p, x + 2.32, 13.28 * i, ("000" if j else "103"), None, 90, 1.05)
            vias(p, [(x + 2.32, 10.87 * i), (x + 2.32, 15.72 * i)], 0.44)
    p.label("5.08    mm", 0, -15.94, 0.067, 1.92, paper, True, fit=9.68)
    for j in range(7):
        x = (j - 3) * 2.42
        p.box(x, 24.48, 0.021, 1.46, 4.0, 0.064, gold, 0.012)
        p.box(x, -24.48, 0.02, 1.42, 3.34, 0.057, gold, 0.012)
    p.label("S17", -0.16, -20.34, 0.047, 2.21, paper, True)
    p.label("M I L L I", -0.21, 20.72, 0.046, 1.97, paper, True)
    for x in (-14.31, 14.31):
        for i in range(4):
            y = 10.2 - 6.8 * i
            chip(p, x, y, "102" if i % 2 else None, None, 0, 0.804)
            track(p, [(x - 2.01, y), (x - 3.06, y + 1.06), (x - 3.06, y + 2.72)], 0.266)
            vias(p, [(x - 3.06, y + 2.72)], 0.41)
    # Through-bored sleeves in place of the collision sectors. Keep the same
    # working ID, OD, axial limits and pose as the registered moving sleeve.
    datum = pos(r, "nose") - np.array([0.0, 0.885, 0.105])
    for key, y, a, b, d, finish in (
        ("nozzle", 5.0, 1.21, 1.53, 6.0, resin),
        ("barrel/cone", 14.0, 1.22, 3.6, 12.0, matte),
        ("collar", 24.0, 1.24, 8.50, 8.0, azure),
    ):
        hide(r, key + "/")
        s = Plane(r, key + "/00", "left", datum + [0.0, y, 0.0])
        s.sleeve(0, 0, 0, a, b, d, finish, 0.026, n=104)
        if key == "nozzle":
            s.sleeve(0, 0, 1.94, 1.41, 1.54, 0.41, oxide, 0.034)
        if key == "barrel/cone":
            for i in range(3):
                s.sleeve(0, 0, 1.59 + 1.44 * i, 3.46, 3.62, 0.291, black, 0.043)
            s.sleeve(0, 0, -5.24, 3.41, 3.62, 0.446, steelblue, 0.051)
        if key == "collar":
            s.sleeve(0, 0, -3.867, 4.45, 6.94, 0.351, slate, 0.083)
            s.sleeve(0, 0, -3.903, 5.24, 6.33, 0.356, nickel, 0.071)
            s.grip(0, 0, -0.183, 8.531, 5.68, azure, 56, 0.31)
    for k in ("floor", "tip", "lip", "shank"):
        recolor(r, k, nickel)
        radius(r, k, 0.014)
    radius(r, "nose", 0.054)
    recolor(r, "nose", slate)
    # Coaxial shaft and return spring guide, entirely outside the 1 mm wire envelope.
    g = face(r, "barrel/neck", "right")
    g.sleeve(0, 0, 2.02, 1.68, 3.48, 4.12, slate, 0.22)
    g.sleeve(0, 0, 4.45, 1.61, 3.17, 1.03, hard, 0.14)
    q = Plane(r, "barrel/safety", "left")
    q.grip(0, 0, 0.21, 9.03, 6.12, rubber, 58, 0.37)
    q.sleeve(0, 0, 4.39, 8.71, 9.02, 0.47, slate, 0.092)
    p = Plane(r, "barrel/tube", "left")
    p.sleeve(0, 0, 16.21, 6.27, 6.52, 2.11, oxide, 0.062)
    p.sleeve(0, 0, -16.81, 6.06, 6.52, 1.67, lemon, 0.07)
    p.sleeve(0, 0, 18.61, 4.82, 6.44, 0.962, hard, 0.07)
    q = face(r, "barrel/tube", "front")
    q.label("10 ×     /     PASSIVE", 0.31, 0.01, 0.067, 2.343, ivory, True, fit=26.66)
    q = face(r, "barrel/tube")
    q.label("M I L L I", 0.31, 0.13, 0.064, 2.43, paper, True)
    for n, c, t in (("sleeve/grip", paper, "OPEN"), ("barrel/grip", paper, "BODY")):
        q = face(r, n, "front")
        q.label(t, 0.16, 1.92, 0.067, 3.83, c, True)
        q.line(-5.7, -2.14, 5.7, -2.14, 0.076, 0.531, c)
        for j in range(3):
            q.line(-5.71, -9.16 + j * 1.94, 5.71, -9.16 + j * 1.94, 0.073, 0.62, frame)
        q = face(r, n)
        q.bolt(0, 0, -0.06, 2.89, nickel, 0.19)
        q.sleeve(0, 0, 0.024, 3.29, 4.01, 0.103, lemon if t == "OPEN" else oxide, 0.032)
    p = face(r, "yoke/link")
    for u in (-68, 68):
        p.bolt(u, 0, -0.017, 1.41, oxide, 0.174)
    p.label("SLEEVE   /   2.35   mm", 0, 0.02, 0.042, 2.31, jet, True)
    p.line(-51, 0, -24, 0, 0.043, 0.389, jet)
    p.line(24, 0, 51, 0, 0.043, 0.389, jet)
    for n in ("yoke/ear", "yoke/rib"):
        p = face(r, n)
        p.bolt(0, 1.08, 0, 1.79, nickel, 0.328)
    p = face(r, "guide-mount")
    p.bolts(10.83, 23.33, 1.89, 0, raised=0.27)
    for j in (-1, 1):
        q = Plane(r, "guide/" + str(j))
        q.sleeve(0, 0, -10.17, 2.974, 5.57, 7.54, oxide, 0.33)
        q.sleeve(0, 0, 1.27, 3.05, 5.79, 13.95, slate, 0.57)
        q.sleeve(0, 0, 9.62, 3.13, 4.88, 2.88, brass, 0.206)
        q.disc(0, 0, 13.79, 4.41, 0.964, steel, 0.34)
        q.bolt(0, 0, 14.13, 2.25, hard, 0.27)
        # Side cheeks leave 0.2 mm nominal radial play by the axial carriage.
        q = Plane(r, "tail")
        q.box(0, 13.82 * j, -0.15, 14.13, 0.728, 12.31, hard, 0.282)
    q = face(r, "tail", "left")
    q.disc(0, 0, 0.621, 5.98, 1.23, slate, 0.38)
    q.sleeve(0, 0, 2.693, 2.73, 4.33, 3.73, nickel, 0.281)
    q.sleeve(0, 0, 1.27, 2.69, 3.23, 1.93, brass, 0.154)
    q.disc(0, 0, 1.91, 2.66, 0.24, void, 0.052)
    # No electrical reading is taken here. The unconnected scope remains in STOP.
    scope(r, False)
