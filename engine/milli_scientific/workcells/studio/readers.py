"""Articulated signal monitors for optical instruments with a real virtual camera port."""

from math import sin, cos, pi, radians
from .machining import Plane
from .tooling import plate, serial, coax
from .projection import signal
from .cards import CARDS, lab
from .placement import PAPERS
from .atelier import (
    mat,
    al,
    black,
    coal,
    ivory,
    steel,
    amber,
    led,
    cable,
    paper,
    rubber,
    void,
    inkblue,
)
from .surfaces import (
    steelblue,
    matte,
    jet,
    resin,
    ivor,
    sea,
    peach,
    leaf,
    azure,
    nickel,
    hard,
    brass,
)

PORTS = {
    "S03": ("reticle", "RETICLE", "AUTOCOLLIMATION", "62 mm", "13 px/mm"),
    "S07": ("eyepiece", "CAMERA 1", "BRIGHTFIELD", "OBJECTIVE", "10×    /    40×"),
    "S08": ("coincidence", "SPLIT", "COINCIDENCE", "A   /   B", "500 µm"),
    "S09": ("eyepiece", "POL", "CROSSED NICOLS", "CENTRE", "15 µm"),
    "S10": ("illuminator", "FIELD", "DIAPHRAGM", "IRIS", "KÖHLER"),
    "S17": ("inspection", "MACRO", "HOOK VIEW", "CLEARANCE", "0.15 mm"),
    "S22": ("marks", "CAMERA 2", "MARK TRACKER", "1BA", "TENSILE"),
    "S27": ("index", "INDEX", "BEAM POSITION", "BEAM", "ZERO"),
    "S28": ("alignment", "CAMERA 1", "PHOTOGATE", "PASSAGE", "4 PASSES"),
    "S30": ("vial", "LEVEL", "CIRCULAR VIAL", "CPA", "X  /  Y"),
}


def side(key):
    return -1 if PAPERS[key][0] > 0 else 1


def location(key):
    sign = side(key)
    return (
        sign * (367 if key not in ("S09", "S28") else 381),
        798.0,
        sign * (-10.8 if key not in ("S10", "S27") else -4.3),
    )


def controller(r):
    key = r.key
    if key not in PORTS:
        return
    port, label, mode, field, unit = PORTS[key]
    x, y, angle = location(key)
    station = Plane(r, None, "top", (y, -x, 0), angle)
    # Low VESA column seated on four silicone plugs.
    for a in (-1, 1):
        for t in (-1, 1):
            station.disc(73 * a, 43 * t, 1.71, 7.21, 3.42, rubber, 1.11)
    station.box(0, 0, 7.47, 179, 118, 8.18, matte, 3.74)
    station.box(0, 0, 11.25, 172.16, 111.3, 2.83, steelblue, 1.22)
    station.box(0, 13.0, 16.33, 81.0, 63.0, 7.45, matte, 2.63)
    station.box(0, 19.0, 79, 47.0, 30, 122, matte, 3.66)
    station.box(0, 3.61, 81, 13.89, 1.26, 111, rubber, 0.54)
    station.box(0, 2.84, 74, 6.13, 0.58, 68, al, 0.21)
    for i in (-1, 1):
        station.box(22.1 * i, 12, 76, 2.02, 21, 109, hard, 0.89)
    axis = station.shift(0, 17, 132, 0, 0, 90)
    axis.disc(0, 0, 0, 16.44, 63, matte, 2.21)
    for i in (-1, 1):
        axis.disc(0, 0, i * 32.7, 14.29, 4.22, hard, 0.84)
    d = station.shift(0, -21, 134, 0, 79.5)
    d.box(0, 0, -4.0, 249.5, 161.8, 27.1, matte, 5.37)
    d.box(0, 0, 6.9, 251.3, 163.0, 4.58, jet, 1.49)
    d.box(0, 0, 10.34, 250.6, 162.85, 4.38, resin, 2.07)
    d.box(-17, 1, 12.88, 193.0, 146.9, 1.54, black, 0.71)
    d.box(-17, 1, 13.712, 187.7, 142.7, 0.58, jet, 0.26)
    d.box(-31.6, 2.01, 14.1, 126.13, 126.18, 0.21, steelblue, 0.09)
    emitter = mat("LCD backlight / type", "A6D7DD", 0, 0.34, 0, 0.89)
    accent = mat("LCD backlight / auto", "F8BE53", 0, 0.33, 0, 1.12)
    if key == "S03":
        tone = [
            (0.0, "061017"),
            (0.024, "3C6F7B"),
            (0.072, "7D9CA2"),
            (0.36, "FCAC3D"),
            (1.0, "FFFCCF"),
        ]
    else:
        tone = None
    signal(
        r,
        d,
        port,
        -31.6,
        2.01,
        14.24,
        124.5,
        124.5,
        1.55 if key != "S03" else 2.15,
        "EFFBF2",
        "070F15",
        tone,
    )
    # The margin is reserved for acquisition settings. It never contains a synthetic pass light.
    for a in (-1, 1):
        for v in (-1, 1):
            u = -31.6 + a * 63.11
            h = 2.01 + v * 63.11
            d.line(u, h, u - 4 * a, h, 14.33, 0.42, emitter)
            d.line(u, h, u, h - 4 * v, 14.33, 0.42, emitter)
    d.box(33.66, 2.0, 14.12, 0.316, 124.0, 0.048, steelblue, 0)
    d.box(52.62, 57.4, 14.21, 33.3, 11.75, 0.06, sea, 0)
    d.label("INPUT", 52.6, 57.4, 14.29, 5.19, emitter, True)
    for i, word in enumerate([label, mode, field, unit, "240 × 240", "50 Hz"]):
        d.label(
            word,
            52.62,
            42.57 - i * 13.47,
            14.29,
            5.32,
            accent if i in (0, 2) else emitter,
            i % 2 == 0,
            fit=34.9,
        )
        if i % 2 == 1:
            d.box(52.64, 35.21 - i * 13.47, 14.173, 32.66, 0.19, 0.047, steelblue, 0)
    for i in range(4):
        d.line(43.0 + i * 2.55, -54.0, 43.0 + i * 2.55, -52.55 + 1.24 * i, 14.32, 1.2, emitter)
    d.label("LIVE", 59.37, -51.0, 14.28, 5.17, emitter, True)
    d.label("M I L L I", 101.3, 65.98, 13.0, 7.0, paper, True)
    d.label("VIDEO", 101.3, 56.62, 13.0, 3.32, al, True)
    for i, word in enumerate(["SOURCE", "ZOOM", "HOLD"]):
        z = 38.0 - 15.7 * i
        d.box(101.45, z, 14.61, 23.44, 8.58, 4.28, black, 1.69)
        d.label(word, 101.5, z, 16.84, 3.27, paper, True)
    d.disc(101.0, -21.35, 13.73, 16.11, 2.07, jet, 0.72)
    d.disc(101.0, -21.35, 17.38, 13.98, 7.87, matte, 0.99)
    d.grip(101.0, -21.35, 17.24, 14.72, 6.49, steelblue, 78, 0.36)
    d.disc(101.0, -21.35, 21.48, 12.16, 1.73, black, 0.67)
    d.line(98.71, -15.11, 96.98, -10.75, 22.37, 0.88, paper)
    d.label("LEVEL", 101.0, -42, 12.83, 3.5, al)
    d.disc(101.0, -58.73, 13.49, 5.68, 2.58, matte, 0.63)
    d.sleeve(101.0, -58.73, 14.87, 2.26, 2.81, 0.16, paper, 0, a=130, span=280, n=46)
    d.line(101.0, -58.31, 101.0, -55.2, 14.99, 0.46, paper)
    d.disc(88.6, -58.6, 13.21, 1.32, 1.64, led, 0.39)
    for u in (-118.0, 118.0):
        for v in (-74.0, 74.0):
            d.bolt(u, v, 12.6, 1.51, hard, 0.267, "cross")
    d.label("M V   /   2 4 0     •     " + key, -16.74, -76.79, 12.93, 3.28, al, True)
    q = d.shift(0, 0, -17.46, bank=180)
    for i in (-1, 1):
        for j in range(19):
            q.box(i * (42 + 3.84 * j), 48, 0, 1.84, 38, 1.01, void, 0.42)
    serial(q, 78, -37, 0.03, 51, 13, key + "  /  240  MV")
    q.box(0, 0, 9.57, 68, 60, 20.58, matte, 1.97)
    q.bolts(26.0, 23.0, 2.12, 19.96)
    # Strain reliefs, loops and shielded cable sit behind the pillar.
    for j in (-1, 1):
        coax(q, j * 58, -47.1, 0.16, black, 0.69)
        p0 = d.shift(j * 58, -47.1, -34.68).origin
        p1 = d.shift(j * 58, -47.1, -52.28).origin
        top = station.R.transposed()
        a0 = top @ (p0 - station.origin)
        a1 = top @ (p1 - station.origin)
        station.wire(
            [a0, a1, (j * 65, 48, 61), (j * 47, 48, 24), (j * 24, 42, 15.6), (j * 16.4, 31.5, 22)],
            1.85,
            cable,
            "Coax feed",
        )
