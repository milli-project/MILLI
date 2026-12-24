"""Materials test fixtures. Coordinates in millimetres in the apparatus reference frame."""

from math import sin, cos, radians, pi
import numpy as np
from .machining import Plane, face, recolor, radius, hide, pos, half
from .tooling import plate, serial, thread
from .atelier import al, steel, black, coal, rubber, void, ivory, paper, led, mat, coat, amber
from .surfaces import (
    hard,
    nickel,
    brass,
    bronze,
    silver,
    oxide,
    steelblue,
    jet,
    matte,
    ivor,
    ceram,
    resin,
    peach,
    leaf,
    wine,
    sea,
    pine,
    azure,
    indigo,
    crystal,
    lacquer,
    alloy,
)
from .dimensions import retouch, tap, satin, shadow
from .finishing import relief

china = lacquer("RAL 9002 / press finish", "DBDCD4", 0.147, 0.388)
navy = lacquer("Load frame / marine enamel", "23425A", 0.226, 0.391)
slate = lacquer("Slide carrier / blue black", "25323B", 0.37, 0.416)
saffron = lacquer("Marker yellow", "F3AD23", 0.12, 0.391)
sol = mat("Screen printing / ochre", "F9B337", 0.04, 0.48)
stop = mat("Witness dye / vermilion", "AC2A18", 0.11, 0.42)
extra = alloy("Satin Ti · shim", "989788", 0.376, 0)
baseplate = mat("Work surface / impact resin", "404949", 0.21, 0.474, 42)
etched = mat("Oxidised engraving", "121D20", 0.048, 0.52, 16)
trunk = mat("Blow moulded / charcoal", "182026", 0.052, 0.439, 63)
poly = mat("Machined / filled PA", "E0D5B8", 0.03, 0.443, 27)
relief(poly, 8.11, 0.00023, 0.041, (0.7, 9.63, 1.54))
foam = mat("Die cut PE / anthracite", "272E2E", 0.007, 0.66, 111)
relief(foam, 21.6, 0.0013, 0.048, (4.8, 5.6, 6.43))


def base(r, name, code):
    a, b, h = half(r, name)[[1, 0, 2]]
    q = Plane(r, name)
    recolor(r, name, baseplate)
    radius(r, name, min(h * 0.41, 1.75))
    q.box(0, 0, -h + 0.56, 2 * a + 0.31, 2 * b + 0.45, 1.11, trunk, 0.533)
    q.box(0, 0, -h + 1.61, 2 * a + 0.15, 2 * b + 0.22, 0.53, oxide, 0.24)
    for i in (-1, 1):
        for j in (-1, 1):
            u, v = i * (a - 8), j * (b - 8)
            q.sleeve(u, v, h - 0.181, 3.06, 4.87, 0.618, matte, 0.17, n=40)
            q.bolt(u, v, h - 0.072, 2.72, hard, 0.294)
        q.line(i * (a - 5.5), -b + 17, i * (a - 5.5), b - 17, h + 0.056, 0.61, trunk)
        q.line(-a + 17, i * (b - 5.5), a - 17, i * (b - 5.5), h + 0.053, 0.62, trunk)
    return q.shift(w=h)


def witness(p, u, v, w, d, ink=stop):
    p.line(u, v, u, v + d, w, 0.254, ink)
    p.line(u, v, u + 0.71, v + 0.92 * np.sign(d), w, 0.278, ink)
    p.line(u, v, u - 0.71, v + 0.92 * np.sign(d), w, 0.278, ink)


def gauge_strip(q, halfwidth, h=16.4, label="mm", on=ivor, ink=jet, color=stop, high=False):
    # Centre-zero, millimetre graduations. Fixed to the beam, never to a shoe.
    a = halfwidth
    q.box(0, 0, 0.556, 2 * a + 21.61, h, 1.132, matte, 0.46)
    q.box(0, 0, 1.107, 2 * a + 19.21, h - 0.73, 0.632, on, 0.244)
    v = 0.5 * h - 1.02
    q.ruler(
        -a, a, v, 1.451, 1, 10, 5, (-3.1, -4.28, -6.44), ink, 0.149, lambda i: str(abs(i - a)), 3.13
    )
    q.line(-a, v + 0.031, a, v + 0.031, 1.46, 0.204, ink)
    q.line(0, v - 0.14, 0, v - 6.11, 1.49, 0.38, color)
    for j in (-1, 1):
        q.bolt(j * (a + 6.09), 0.094, 1.42, 1.29, oxide, 0.129, "slot")
        if label:
            q.label(label, j * (a - 2.41), -h * 0.5 + 1.978, 1.457, 2.4, color, True)
    if high:
        q.label("DISTANCE    FROM    CENTRE", -1.2, -h * 0.5 + 2.1, 1.471, 2.28, ink)
    return q


def hazard(q, u, v, z, size=1):
    p = q.shift(u, v, z)
    s = size
    for a, c in ((0, jet), (0.78, saffron)):
        p.shift(a=90).disc(
            0, 0, (0.086 + a * 0.149) * s, (11.12 - a * 2.11) * s, 0.16 * s, c, 0.058 * s, n=3
        )

    p.label("!", 0, 0.11, 0.335 * s, 8.66 * s, jet, True)


def sample_mark(q, length, width, ref, band=navy, ink=jet):
    for j in (-1, 1):
        q.box(j * (length * 0.5 - 7.1), 0, 0.016, 2.42, width * 0.956, 0.027, band, 0.009)
        q.box(j * (length * 0.5 - 9.76), 0, 0.019, 0.91, width * 0.958, 0.03, band, 0.009)
        q.line(0, 0.274 * j, 0, (width * 0.5 - 0.18) * j, 0.035, 0.134, ink)
    q.label(ref, -length * 0.5 + 31.43, 0.4, 0.03, 2.88, ink, True, fit=36)
    q.label("M I L L I   /   MAT", length * 0.5 - 31.05, 0.44, 0.03, 2.57, ink, fit=36)
    for x in (-0.28 * length, 0.28 * length):
        for j in (-1, 1):
            y = (0.5 * width - 0.21) * j
            q.line(x, y, x, y - 2.16 * j, 0.034, 0.197, ink)


def keying(r, name, word, stopcolor=saffron):
    for side in ("right", "front"):
        q = face(r, name, side)
        q.label(word, 0, 0.24, 0.059, 5.21, paper, True, fit=12.31)
        q.box(0, 7.03, 0.041, 11.32, 0.844, 0.055, stopcolor, 0.024)
        q.label("LOCK", 0, -7.08, 0.046, 2.5, paper, True)
    q = face(r, name, "top", turn=90)
    q.disc(0, 0, -0.04, 5.48, 0.168, jet, 0.052)
    q.sleeve(0, 0, 0.122, 3.86, 5.0, 0.27, oxide, 0.077)
    q.bolt(0, 0, 0.032, 3.07, steelblue, 0.227)
    q.line(0, -7.23, 0, -5.23, 0.048, 0.539, stopcolor)


def saddle(r, tag):
    def k(n):
        return tag + "/" + n

    mark = stop if tag == "near" else sea
    retouch(
        r,
        [
            (k("plate"), slate, 0.796),
            (k("bracket"), steelblue, 0.513),
            (k("hub"), satin, 0.42),
            (k("handle"), navy, 1.81),
            (k("brake"), rubber, 0.141),
            (k("spindle"), nickel, 0),
            (k("follower"), extra, 0.233),
        ],
    )
    q = face(r, k("plate"), "top", turn=90)
    for j in (-1, 1):
        q.bolt(j * 10.78, -39.52, 0.01, 2.16, hard, 0.352)
        q.bolt(j * 10.78, 11.37, 0.01, 2.17, hard, 0.243)
        q.line(j * 12.91, -44.71, j * 12.91, 58.52, 0.035, 0.25, oxide)
    plate(q, 0, -17.04, 0.016, 20.81, 29.13, "A" if tag == "near" else "B", "10 mm", navy, paper)
    # Profiled wipers and thin replaceable liners resting on the bearing tracks.
    for j in (-1, 1):
        name = k("boss" + str(j))
        radius(r, name, 0.611)
        recolor(r, name, satin)
        recolor(r, k("top" + str(j)), satin)
        q = Plane(r, k("plate"), "xyz")
        q.box(0, 44.0 + 23.0 * j, -4.119, 27.15, 10.22, 0.247, bronze, 0.062)
        # Rounded bearing ears have the same axis as the individual free rollers.
        q = face(r, k("axle" + str(j)), "left" if j == 1 else "right")
        q.sleeve(0, 0, -1.204, 3.151, 6.74, 1.451, steelblue, 0.29, n=80)
        q.sleeve(0, 0, -0.633, 4.813, 6.21, 1.07, hard, 0.276, n=80)
        q.sleeve(0, 0, -0.601, 3.341, 4.65, 0.488, rubber, 0.081, n=72)
        q.bolt(0, 0, -0.024, 2.43, hard, 0.212)
        q.line(-7.13, 1.04, -6.56, 1.04, -1.45, 0.58, mark)
        q = face(r, name, "left" if j == 1 else "right")
        q.bolt(0, -3.51, 0.038, 1.56, oxide, 0.145, "slot")
    p = Plane(r, k("hub"))
    p.grip(0, 0, 0, 13.164, 3.41, oxide, 90, 0.285)
    p.sleeve(0, 0, -2.446, 12.71, 13.11, 0.429, jet, 0.135)
    p.sleeve(0, 0, 2.32, 12.74, 13.03, 0.392, hard, 0.092)
    p = face(r, k("hub"), "top", turn=90)
    for i in range(-10, 11):
        a = p.shift(a=i * 3.1)
        a.line(
            0,
            -11.69 if i % 5 else -10.91,
            0,
            -12.86,
            0.069,
            0.18 if i else 0.41,
            jet if i else wine,
        )
    q = Plane(r, k("bracket"), "xyz")
    q.bolt(-10.23, 11.58, 4.51, 2.11, hard, 0.314)
    q.bolt(10.23, 11.58, 4.51, 2.11, hard, 0.314)
    q.sleeve(0, -15.0, 3.99, 4.26, 6.8, 6.45, brass, 0.249)
    q.sleeve(0, -15.0, 6.49, 5.63, 8.07, 0.79, oxide, 0.136)
    q.sleeve(0, -15.0, -3.61, 6.12, 8.66, 3.34, slate, 0.459)
    q.box(0, -19.69, -3.54, 17.42, 9.24, 1.89, slate, 0.521)
    q.box(0, -26.52, -5.42, 6.14, 10.14, 3.29, satin, 0.548)
    q.box(0, -31.68, -10.63, 6.14, 1.45, 12.21, hard, 0.411)
    q.box(0, -35.86, -15.874, 14.02, 8.63, 1.67, satin, 0.493)
    q.line(0, -40.0, 0, -31.56, -14.992, 0.24, mark)
    keying(r, k("handle"), "A" if tag == "near" else "B")
    # Disc springs and stem are carried by different physical components.
    q = Plane(r, k("follower"))
    q.disc(0, 0, -2.79, 3.37, 2.61, oxide, 0.23)
    q.sleeve(0, 0, -2.482, 3.56, 4.88, 0.685, brass, 0.201)
    q = face(r, k("brake"))
    q.box(0, 0, 0.331, 12.42, 9.81, 0.776, steelblue, 0.239)


def bending(r):
    base(r, "liner", "BM 21")
    retouch(
        r,
        [
            ("beam", matte, 1.2),
            ("rail rail1 rail-1", hard, 0.326),
            ("upper/pillar", china, 2.96),
            ("upper/bracket", navy, 0.721),
            ("upper/spindle", hard, 0.293),
            ("upper/mandrel", nickel, 0.097),
            ("tray", slate, 2.34),
            ("rack-1 rack1", navy, 0.851),
            ("coupon", poly, 0.123),
        ],
    )
    q = Plane(r, "beam", "xyz")
    for j in (-1, 1):
        q.box(147.21 * j, 0, 3.42, 15.21, 177.62, 3.58, steelblue, 1.37)
        for i in (-1, 1):
            q.sleeve(147.21 * j, 76.0 * i, 5.44, 3.01, 4.94, 0.614, oxide, 0.196)
            q.bolt(147.21 * j, 76.0 * i, 5.32, 3.16, steelblue, 0.857)
    for n in ("rail-1", "rail1", "rail"):
        p = face(r, n, "top", turn=90)
        for j in (-1, 1):
            p.bolt(j * 125.72, 0.069, -0.123, 1.883, matte, 0.318)
            p.line(-131.0, j * 3.772, 131.0, j * 3.772, 0.025, 0.24, oxide)
    q = Plane(r, "beam", "xyz", origin=(380.0, -125.17, 6.0))
    q.box(0, 0, 4.88, 273.23, 22.52, 9.76, slate, 0.959)
    q.box(0, -0.27, 9.51, 271.27, 20.12, 1.27, oxide, 0.457)
    gauge_strip(q.shift(w=10.17), 120, 16.41, "mm", satin, jet, stop, True)
    p = Plane(r, "beam", "xyz", origin=(380.0, -157.02, 6.0))
    plate(
        p,
        -71.0,
        0.11,
        0.056,
        115.17,
        19.53,
        "SADDLE  POSITION",
        "DISTANCE   FROM   MIDPOINT    /    mm",
        steelblue,
        ivory,
    )
    p.label("A", 46.51, 0.02, 0.04, 6.22, ivory, True)
    p.label("B", 100.55, 0.02, 0.04, 6.22, ivory, True)
    p.line(52.77, 0, 94.62, 0, 0.039, 0.522, ivory)
    for i in (-1, 1):
        p.line(52.77, 0, 56.21, i * 1.83, 0.039, 0.522, ivory)
        p.line(94.62, 0, 91.22, i * 1.83, 0.039, 0.522, ivory)
    p.label("SPAN", 73.52, 5.78, 0.041, 4.79, sol, True)
    for n in ("near", "far"):
        saddle(r, n)
    # Fixed crosshead shown in the parking position. Loading is outside this task.
    p = face(r, "upper/pillar", "front")
    p.box(0, -0.12, 0.418, 35.81, 128.67, 1.12, navy, 0.496)
    p.box(0, 14.0, 1.211, 19.84, 77.46, 0.88, jet, 0.32)
    p.box(0, 14.0, 1.601, 15.75, 73.27, 0.48, silver, 0.221)
    for j in (-1, 1):
        p.line(j * 5.52, -21.0, j * 5.52, 48.0, 1.886, 0.514, steelblue)
        p.bolt(0, 14.0 + 31.91 * j, 1.889, 2.1, hard, 0.33)
        p.bolt(0, j * 58.0, 0.991, 2.32, satin, 0.523)
    plate(p, 0, -39.1, 1.026, 31.32, 20.21, "M I L L I", "FLEXURE", slate, paper, False)
    q = face(r, "upper/pillar", "right")
    q.box(0, 4.0, 0.199, 25.82, 111.56, 0.68, slate, 0.327)
    q.box(0, 5.26, 0.587, 17.43, 109.61, 0.43, oxide, 0.159)
    for j in (-1, 1):
        q.box(j * 5.96, 3.34, 0.87, 1.33, 100.32, 0.168, jet, 0.07)
        q.box(j * 12.01, 4.0, 0.653, 3.79, 112.26, 0.624, hard, 0.219)
    q.box(0, 53.66, 1.57, 33.04, 28.99, 2.99, navy, 1.18)
    q.box(0, 53.23, 3.32, 32.49, 2.62, 0.94, steelblue, 0.229)
    q.bolts(9.41, 49.66, 1.72, 0.41, m=hard, raised=0.483)
    q = face(r, "upper/pillar")
    q.box(0, 0, 0.58, 47.27, 47.15, 3.03, matte, 1.41)
    q.bolts(18.92, 18.94, 2.05, 2.071, m=hard, raised=0.227)
    q.disc(0, 0, 3.17, 12.59, 2.46, hard, 0.428)
    q.sleeve(0, 0, 4.91, 4.36, 10.21, 1.71, oxide, 0.271, n=6)
    q.disc(0, 0, 5.72, 4.17, 7.13, steelblue, 0.282)
    q.disc(0, 0, 11.21, 14.63, 8.07, matte, 1.24)
    q.grip(0, 0, 11.39, 14.92, 5.55, slate, 83, 0.437)
    q.bolt(0, 0, 15.25, 3.49, hard, 0.32)
    q = face(r, "upper/bracket", "front")
    q.bolt(-12.55, 0.014, 0, 2.43, hard, 0.318)
    q.bolt(12.49, 0.014, 0, 2.44, hard, 0.318)
    q.box(0, 0.061, 0.171, 14.83, 11.81, 0.51, saffron, 0.194)
    q.label("10", 0, 0.031, 0.491, 6.62, jet, True)
    q = face(r, "upper/bracket")
    q.box(0, 0, -0.216, 41.44, 24.98, 2.19, slate, 0.918)
    q.bolts(13.96, 8.27, 1.904, 0.92, m=hard, raised=0.56)
    p = face(r, "upper/mandrel", "right")
    p.sleeve(0, 0, -0.016, 3.13, 4.25, 0.25, satin, 0.073, n=56)
    p.bolt(0, 0, 0.024, 2.25, steelblue, 0.37)
    q = Plane(r, "upper/spindle", "right")
    q.sleeve(0, 0, -2.41, 2.92, 6.57, 4.03, steelblue, 0.689)
    q.sleeve(0, 0, 0.25, 3.08, 5.26, 1.33, brass, 0.23)
    # A serial label and etched centre mark survive changes of target span.
    q = Plane(r, "liner", "xyz", origin=(380.0, 180.0, 6.0))
    plate(
        q,
        -82.36,
        1.55,
        0.062,
        131.81,
        26.63,
        "THREE-POINT   BEND",
        "PARKED   HEAD     /     S21",
        navy,
        paper,
    )
    serial(q, 99.27, 0, 0.061, 63.78, 14.54, "MILLI    /    BM-021-08")
    q = face(r, "tray", "top", turn=90)
    for i in (-1, 1):
        q.box(0, i * 22.76, 0.419, 248.02, 3.68, 2.32, matte, 0.691)
        q.bolt(i * 117.0, 0.023, -0.04, 2.63, hard, 0.485)
        q.bolt(i * 107.0, 0.021, -0.04, 1.44, hard, 0.19)
        p = face(r, "rack" + str(i), "right")
        p.bolt(0, 2.49, -0.043, 1.554, hard, 0.196)
        p.line(-2.71, -4.07, 2.71, -4.07, 0.044, 0.545, sol)
    q = face(r, "tray", "right")
    plate(q, 0, 2.98, 0.051, 89.14, 8.72, "STRIP    /    231 × 18 × 6    mm", None, slate, ivory)
    q = face(r, "coupon", "top", turn=90)
    sample_mark(q, 231.0, 18.0, "21    /    F–03")
    p = face(r, "coupon", "right")
    for j in (-1, 1):
        p.box(108.4 * j, 0, 0.013, 2.33, 5.89, 0.022, navy, 0.011)
        p.box(105.74 * j, 0, 0.014, 0.89, 5.88, 0.023, navy, 0.011)
    p.line(0, -2.81, 0, 2.81, 0.021, 0.184, jet)
    spare(r)


def spare(r):
    # Specimen rack, including spring dividers, a used piece and thickness shims.
    p = Plane(r, None, "xyz", (395.0, 406.0, 0.0), 4.0)
    for i in (-1, 1):
        for j in (-1, 1):
            p.disc(118.0 * j, 59.25 * i, 1.566, 7.53, 3.13, rubber, 0.7)
    p.box(0, 0, 9.31, 283.43, 151.19, 13.85, slate, 5.01)
    p.box(0, 0, 15.41, 277.87, 145.36, 6.41, satin, 2.23)
    p.box(0, 0, 17.56, 269.39, 139.15, 5.91, foam, 1.96)
    for i in (-1, 1):
        p.box(0, 71.41 * i, 14.21, 278.66, 6.23, 22.22, navy, 2.518)
        p.box(137.48 * i, 0, 14.31, 5.98, 140.65, 21.65, navy, 2.35)
        p.box(121.96 * i, 0, 20.46, 4.12, 126.01, 12.23, matte, 0.79)
        for j in (-1, 1):
            p.bolt(i * 128.0, j * 61.21, 18.67, 1.96, hard, 0.43)
    for j in range(4):
        y = -34.61 + 25.94 * j
        p.box(0, y, 23.49, 231.0, 18.02, 6.0, [poly, poly, extra, poly][j], 0.234)
        pp = p.shift(0, y, 26.53)
        sample_mark(pp, 231.0, 18.0, "21    /    F–0" + str(j + 4), [navy, sea, stop, navy][j])
        for i in (-1, 1):
            p.box(i * 99.0, y + 11.23, 22.36, 28.25, 1.89, 10.54, matte, 0.71)
    plate(p, 0, -55.7, 20.54, 153.26, 16.95, "COUPONS    /    BATCH     F", None, steelblue, paper)
    for j in (-1, 1):
        p.bolt(j * 103.0, -55.83, 20.512, 2.24, hard, 0.43)
