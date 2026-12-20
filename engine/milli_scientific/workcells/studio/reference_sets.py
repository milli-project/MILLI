"""Bench metrology supplies. Nominal sizes only, no traceability marks or grade claims."""

from math import sin, cos, radians
from .atelier import mat, rgb, paper, coal, ivory, black, al, rubber, cable, steel, coat
from .surfaces import (
    hard,
    matte,
    steelblue,
    jet,
    nickel,
    silver,
    wine,
    oxide,
    bronze,
    brass,
    sea,
    pine,
    resin,
    ivor,
    gold,
    ceram,
    epoxy,
)
from .machining import Plane
from .tooling import plate, serial
from .readers import side
from .finishing import relief
from .accessories import bin_tray


def casewood():
    w = coat(mat("Oiled oak · planed", "855C3A", 0.035, 0.42), 0.29, 0.33)
    nt = w.node_tree
    ns = nt.nodes.new
    link = nt.links.new
    noise = ns("ShaderNodeTexNoise")
    scale = ns("ShaderNodeVectorMath")
    scale.operation = "MULTIPLY"
    scale.inputs[1].default_value = (0.39, 6.29, 21.43)
    link(ns("ShaderNodeTexCoord").outputs["Object"], scale.inputs[0])
    link(scale.outputs[0], noise.inputs[0])
    noise.inputs["Scale"].default_value = 2.1
    noise.inputs["Detail"].default_value = 4.1
    noise.inputs["Roughness"].default_value = 0.61
    noise.inputs["Distortion"].default_value = 0.73
    ramp = ns("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.14
    ramp.color_ramp.elements[0].color = rgb("6E412A")
    ramp.color_ramp.elements[1].position = 0.87
    ramp.color_ramp.elements[1].color = rgb("D6A573")
    ramp.color_ramp.elements.new(0.56).color = rgb("A26E44")
    link(noise.outputs[0], ramp.inputs[0])
    link(ramp.outputs[0], nt.nodes.get("Principled BSDF").inputs["Base Color"])
    relief(w, 7.37, 0.003, 0.14, (0.23, 4.21, 16.18))
    return w


felt = mat("Wool felt · dark viridian", "153D33", 0, 0.93, 78)
felt.node_tree.nodes.get("Principled BSDF").inputs["Sheen Weight"].default_value = 0.42
nest = mat("EVA / graphite", "182226", 0.015, 0.897, 94)
oak = casewood()


def rear(key):
    a = int(key[1:])
    s = side(key)
    return (s * 367 + (a - 13) * 8, 739 - 6 * (a % 4), -s * (3.6 + 1.74 * (a % 4)))


def set_case(r):
    key = r.key
    x, y, angle = rear(key)
    p = Plane(r, None, "top", (y, -x, 0), angle)
    p.box(0, 0, 0.87, 272, 132, 1.74, oak, 0.74)
    p.box(-32, 0, 14.15, 192.5, 115.6, 24.82, nest, 0.18)
    p.box(-32, 0, 26.82, 192.5, 115.6, 0.57, felt, 0.19)
    for k in (-1, 1):
        p.box(k * 132.11, 0, 17.31, 7.78, 132, 31.36, oak, 1.42)
        p.box(0, k * 62.14, 17.31, 257.1, 7.72, 31.36, oak, 1.27)
        p.box(k * 130.87, 0, 33.01, 3.97, 123.68, 0.96, oak, 0.39)

    # Machined pockets for the long bars, depth varies. All tops clear the lid.
    def pocket(x, y, w, h):
        p.box(x, y, 14.15, w, h, 24.82, nest, 0.067)
        p.box(x, y, 26.82, w, h, 0.57, felt, 0.094)

    for x, w in [(64.52, 0.54), (96.27, 0.88), (127.72, 0.81)]:
        pocket(x, 0, w, 115.53)
    for j in range(4):
        pocket(96.1, 29.675 - 21.25 * j, 62.71, 9.79)
    pocket(96.1, 51.98, 62.71, 11.49)
    pocket(96.1, -53.5, 62.71, 8.56)
    for sign in (-1, 1):
        p.box(0, 63.3 * sign, 33, 267.2, 4.31, 1.06, oak, 0.37)
        p.box(132.24 * sign, 0, 33, 4.33, 123.63, 1.06, oak, 0.38)
    # Two stepped rows. The marked size is the distance across the opposed
    # lapped faces. The remaining edges have a small polished break.
    size1 = [1, 1.01, 1.02, 1.03, 1.04, 1.05, 1.06, 1.07, 1.08, 1.09, 1.1]
    size2 = [1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8, 1.9, 2, 3, 4]
    for j, row in enumerate((size1, size2)):
        v = 27.5 - 54.7 * j
        for i, nom in enumerate(row):
            u = -113 + i * 16.28
            p.box(u, v, 0.166 + 27.071, 13.14, 42.06, 0.477, nest, 0.224)
            p.box(u, v + 2.15, 27.452, 10.02, 33.02, 0.45, jet, 0.206)
            p.box(u, v + 2.15, 27.663 + 0.5 * nom, 9, 30, nom, hard, 0.083)
            z = 27.673 + nom
            p.label(f"{nom:g}", u, v + 10.74, z, 2.72, jet, True, fit=8.05)
            p.label(str(1 + j * 11 + i).zfill(2), u, v - 7.04, z, 1.84, jet)
            p.line(u - 2.44, v + 6.66, u + 2.44, v + 6.66, z, 0.096, oxide)
            p.label(f"{nom:g}", u, v - 17.53, 27.519, 2.47, paper)
    # Auxiliary blocks rest upright in individual pockets. Only the upper
    # portion of each bar is above the felt.
    for j, h in enumerate([5, 6, 7, 8, 9, 10, 15, 20, 25, 30]):
        x = 80.4 + 31.74 * (j % 2)
        y = 40.3 - 21.25 * (j // 2)
        z = 31.86 - h
        if z > 1.75:
            p.box(x, y, (1.74 + z) * 0.5, 30.47, 10.92, z - 1.74, jet, 0.27)
        p.box(x, y, 31.86 - 0.5 * h, 30, 9, h, hard, 0.154)
        p.label(str(h), x, y, 31.9, 3.09, jet, True)
    p.label("mm", 94, -52.4, 27.16, 3.47, paper, True)
    # Open lid with hinges, stopped brass stays, latches and a set inventory.
    lid = p.shift(0, 64 + 130.4 * cos(radians(74.6)), 34.22 + 130.4 * sin(radians(74.6)), tilt=74.6)
    lid.box(0, -65.11, -6.44, 272, 131.91, 12.84, oak, 2.31)
    lid.box(0, -65.1, -0.24, 255, 116, 1.58, nest, 0.57)
    lid.box(0, -65.1, 0.64, 249.7, 111.2, 0.83, felt, 0.36)
    for j in (-1, 1):
        h = p.shift(j * 79.41, 65.83, 33.79, bank=90)
        h.disc(0, 0, 0, 2.89, 33.72, brass, 0.34)
        for k in (-1, 1):
            h.sleeve(0, 0, k * 7.74, 2.72, 3.03, 0.61, bronze, 0.065)
        lid.box(j * 79, -126, 0.56, 29.93, 9.28, 1.29, brass, 0.47)
        for sx in (-1, 1):
            lid.bolt(j * 79 + sx * 8.75, -125.07, 1.26, 1.25, bronze, 0.34, "slot")
        latch = p.shift(84.9 * j, -65.83, 20.61, tilt=90)
        latch.box(0, 0, 1.27, 25.41, 18.67, 2.69, brass, 1.18)
        latch.box(0, 0.77, 2.99, 12.89, 17.77, 2.01, bronze, 0.58)
        latch.box(0, 5.18, 4.56, 8.42, 6.39, 2.47, brass, 0.98)
        latch.bolts(9.28, 5.61, 1.37, 2.62, drive="slot", raised=0.34)
        lid.box(84.9 * j, -3.54, 0.86, 20.24, 6.15, 1.96, brass, 0.34)
        lid.box(84.9 * j, -6.4, 3.09, 11.71, 3.65, 3.49, bronze, 0.67)
        p.wire(
            [
                (j * 131.68, -3.23, 33.22),
                (j * 131.78, 22.14, 54.74),
                (j * 131, 52.66, 86.17),
                (j * 131.5, 81.14, 98.09),
            ],
            0.91,
            brass,
        )
    a = lid.shift(-42.3, -64.1, 1.18, a=-0.61)
    a.box(0, 0, 0.17, 145.13, 84.91, 0.33, ivor, 0.11)
    a.line(-65.21, 25.81, 65.21, 25.81, 0.369, 0.673, jet)
    a.label("LENGTH     /     32  PIECES", -29.2, 32.54, 0.36, 5.84, jet, True)
    a.label("M I L L I", 45.8, 32.69, 0.36, 5.32, pine, True)
    for i, t in enumerate(("SET   A", "SET   B", "SET   C", "SET   D", "SET   E")):
        v = 19.5 - i * 11.34
        a.label(t, -53.87, v, 0.378, 3.46, jet, True)
        a.label(
            ("1.00 – 1.10", "1.2 – 1.9", "2 – 4", "5 – 10", "15 – 30")[i],
            -15.35,
            v,
            0.38,
            4.08,
            jet,
        )
        a.label(("0.01", "0.1", "1", "1", "5")[i], 28.68, v, 0.378, 3.89, jet)
        a.label((11, 8, 3, 6, 4)[i], 55.3, v, 0.376, 4.07, jet, True)
        a.line(-65.21, v - 5.94, 65.21, v - 5.94, 0.36, 0.16, oxide)
    a.label("NOMINAL VALUES     •     MILLIMETRES", 0.12, -36.14, 0.375, 3.44, pine, True)
    plate(
        lid,
        73.6,
        -63.03,
        1.13,
        77.36,
        31.36,
        "GAUGE BLOCKS",
        "METRIC     /     32",
        brass,
        jet,
        True,
    )
    lid.label("CLEAN BEFORE USE", 73.61, -88.66, 1.29, 3.51, paper)
    p1 = p.shift(0, -66.18, 13.3, tilt=90)
    plate(p1, 0, 0, 0, 86.31, 15.08, "MILLI     /     GB 32", None, matte, paper, True)


def tray_items(r):
    s = side(r.key)
    x = s * (430 if r.key != "S14" else 461)
    y = {"S12": 381, "S13": 392, "S14": 368, "S15": 396}[r.key]
    p = Plane(r, None, "top", (y, -x, 0.0), s * 6.78)
    t = bin_tray(p, 139, 102, ivor)
    t.box(0, 0, 0.34, 126.08, 88.91, 0.646, felt, 0.27)
    if r.key == "S12":
        for x, y, j in [(-37, 18, 0), (0.7, 18, 1), (35.9, 18, 2)]:
            t.sleeve(x, y, 4.21, 4.0, 11.0, 7.0, hard, 0.34)
            t.sleeve(x, y, 7.61, 5.54, 9.34, 0.34, oxide, 0.073)
            t.sleeve(x, y, 7.83, 6.03, 8.81, 0.313, silver, 0.071)
            t.label("608", x, y + 7.5, 8.05, 1.54, jet, True)
            t.label("B  /  " + str(2 + j), x, -0.54, 0.79, 3.3, paper)
        q = t.shift(0, -22, 5.5, bank=90)
        q.disc(0, 0, 0, 3.48, 88.51, hard, 0.41)
        for j in (-1, 1):
            q.grip(0, 0, 31.41 * j, 4.65, 14.6, steelblue, 45, 0.25)
        q.disc(0, 0, 45.01, 2.67, 2.11, brass, 0.246)
    elif r.key in ("S13", "S14"):
        for i in range(3):
            u = t.shift(-9.7 + 8.64 * i, -2.83 + 5.32 * i, 0.74 + i * 1.27, a=-6 + i * 7.79)
            u.box(0, 0, 0.67, 91, 45, 1.28, epoxy if r.key == "S13" else silver, 0.41)
            u.box(-21, 1, 1.37, 36, 29, 0.174, ivor, 0.076)
            u.label("R " + str(1 + i), -21, 1, 1.49, 5.66, jet, True)
            if r.key == "S13":
                for j in range(23):
                    u.box(-26 + 3 * j, -18, 1.34, 1.76, 7.42, 0.092, gold, 0.08)
            else:
                u.box(15, 0, 1.36, 30.75, 30, 0.134, brass, 0.029)
    else:
        for i in range(3):
            u = t.shift(-37.7 + i * 35.73, 0.3, 3.47, tilt=90)
            u.disc(0, 0, 0, 2.77, 65.6, hard, 0.28)
            u.disc(0, 0, 29, 3.39, 10.71, brass, 0.26)
            u.bead(0, 0, -34.5, 2.7, wine)
            t.label("T " + str(i + 1), -28 + 35.73 * i, -7, 1, 3.2, paper, True, 90)
    p = p.shift(0, -50.97, 9.2, tilt=90)
    p.label(("SPARES    /    " + r.key), 0, 0, 0.07, 3.62, jet, True)


def standards(r):
    set_case(r)
    tray_items(r)
