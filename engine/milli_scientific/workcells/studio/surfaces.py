"""Render finishes for the production bench, in centimetres."""

from math import sin, cos, pi
from .atelier import (
    arraymesh,
    mat,
    coat,
    black,
    coal,
    steel,
    rubber,
    al,
    paper,
    amber,
    cable,
    ivory,
)
from .equipment import brass, steel2, bluegreen, clear, pan, lcd, dot
from .finishing import relief


def lacquer(name, color, metal=0.15, rough=0.34):
    return coat(mat(name, color, metal, rough, 31), 0.2, 0.26)


def alloy(name, color, rough=0.27, fine=1, anis=0.21):
    m = mat(name, color, 0.88, rough, 47)
    bs = m.node_tree.nodes.get("Principled BSDF")
    bs.inputs["Anisotropic"].default_value = anis
    relief(m, 9.2, 0.00072, 0.043, (0.21, 0.82, 6.46) if fine else (0.71, 6.43, 0.12))
    return m


def crystal(name, tint, amount, metal=0, ref=1.47, fres=0.035):
    m = mat(name, tint, metal, fres, 0, 0, amount)
    nt = m.node_tree
    bs = nt.nodes.get("Principled BSDF")
    bs.inputs["IOR"].default_value = ref
    bs.inputs["Coat Weight"].default_value = 0.11
    nt.nodes.get("Material Output").location.x = 670
    trans = nt.nodes.new("ShaderNodeBsdfTransparent")
    trans.inputs[0].default_value = (0.86, 0.915, 0.918, 1)
    path = nt.nodes.new("ShaderNodeLightPath")
    mix = nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(path.outputs["Is Shadow Ray"], mix.inputs[0])
    nt.links.new(bs.outputs[0], mix.inputs[1])
    nt.links.new(trans.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], nt.nodes.get("Material Output").inputs[0])
    return m


matte = mat("Satin Type III / oxide", "202831", 0.67, 0.365, 49)
ivor = lacquer("Oyster ABS", "DADAD0", 0.045, 0.349)
ceram = coat(mat("Glazed ceramic", "EDEDE6", 0, 0.287, 37), 0.28, 0.173)
jet = mat("Pad printing / carbon", "10191E", 0.03, 0.533)
oxide = alloy("Stainless · passive oxide", "787F84", 0.32)
bronze = alloy("Phosphor bronze", "CD9061", 0.286)
gold = alloy("Gold plated contacts", "EBB04A", 0.216)
silver = alloy("Brushed aluminium", "AFB7BE", 0.36, 0, 0.34)
hard = alloy("Hardened stainless", "B1B8BD", 0.226)
nickel = alloy("Nickel flashed", "E5E5E4", 0.135)
wine = lacquer("Carmine · safety", "B42E20")
peach = lacquer("Safety orange", "E27E23")
leaf = lacquer("Signal green", "52AC56")
azure = lacquer("Ocean enamel", "12508D")
pine = lacquer("Fir green", "0F5049", 0.33)
sea = lacquer("Verde · anodise", "087371", 0.56)
indigo = lacquer("Deep indigo · case", "303D63")
epoxy = coat(mat("Solder mask", "0F623E", 0.13, 0.34, 47), 0.43, 0.19)
pcb = mat("FR4 edges", "AD9770", 0.06, 0.48, 47)
phos = mat("Scope phosphor", "3DF3D0", 0.12, 0.294, 0, 2.3)
resin = mat("Moulded engineering plastic", "383F47", 0.05, 0.48, 54)
acryl = crystal("PMMA polished", "F7FCFB", 1, 0, 1.49, 0.064)
slide = crystal("Borosilicate slide", "F0FBFA", 1, 0, 1.474)
optic = crystal("Coated optics", "4685A1", 0.74, 0.185, 1.53, 0.062)
film = crystal("Reference film", "90D5CC", 0.96, 0.014)
steelblue = alloy("Gun blue", "34434A", 0.296)
P = {
    "anodic": matte,
    "rubber": rubber,
    "ink": jet,
    "coal": black,
    "grey": oxide,
    "satin": silver,
    "steel": hard,
    "bright": nickel,
    "ivory": ivor,
    "ceramic": ceram,
    "paper": paper,
    "pine": pine,
    "sea": sea,
    "blue": azure,
    "red": wine,
    "orange": peach,
    "amber": amber,
    "gold": gold,
    "copper": bronze,
    "green": leaf,
    "indigo": indigo,
    "optic": optic,
    "film": film,
    "acrylic": acryl,
    "glass": slide,
    "lcd": lcd,
    "phosphor": phos,
    "oxide": steelblue,
    "wire": cable,
    "brass": brass,
    "brushed": steel2,
    "abs": resin,
    "aluminum": al,
    "board": epoxy,
}


def surface(v):
    return P[v["material"][4:]]


def capsule(r, d, m, n=32, k=8):
    # Two poles, twelve or more intermediate latitudes and an unscaled straight run.
    v = [(0, 0, -r - d)]
    f = []
    for sign in (-1, 1):
        for i in range(k):
            q = pi / 2 * ((i + 1) / k - 1 if sign < 0 else i / k)
            z = sign * d + r * sin(q)
            v.extend(
                (r * cos(q) * cos(j * 2 * pi / n), r * cos(q) * sin(j * 2 * pi / n), z)
                for j in range(n)
            )
    tip = len(v)
    v.append((0, 0, r + d))
    for j in range(n):
        a, b = 1 + j, 1 + (j + 1) % n
        f.append((0, b, a))
        for i in range(2 * k - 1):
            f.append((a, b, b + n, a + n))
            a += n
            b += n
        f.append((a, b, tip))
    o = arraymesh("Ball-ended profile", v, f, [0] * len(f), [m])
    for f in o.data.polygons:
        f.use_smooth = True
    return o
