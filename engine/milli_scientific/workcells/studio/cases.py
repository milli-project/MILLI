"""Recessed specimen cases with joinery, velvet inserts, lid markings and hinge hardware."""

from .atelier import (
    X,
    Y,
    black,
    blue,
    bolt,
    box,
    char,
    coal,
    cyl,
    fine,
    group,
    ivory,
    label,
    leather,
    mat,
    now,
    pi,
    radial,
    radians,
    rgb,
    ring,
    rng,
    steel,
    stroke,
    tab,
    tape,
    vellum,
    wire,
    written,
    zero,
)
from .equipment import steel2, brass, navy
from .placement import CASES
from .records import sheet


def timber(name, palette):
    m = mat(name, palette[0], 0.03, 0.41, 32)
    nt = m.node_tree
    coord = nt.nodes.new("ShaderNodeTexCoord")
    stretch = nt.nodes.new("ShaderNodeVectorMath")
    stretch.operation = "MULTIPLY"
    stretch.inputs[1].default_value = (0.55, 16.0, 37.0)
    nt.links.new(coord.outputs["Object"], stretch.inputs[0])
    n = nt.nodes.new("ShaderNodeTexNoise")
    n.inputs["Scale"].default_value = 0.703
    n.inputs["Detail"].default_value = 4.5
    n.inputs["Distortion"].default_value = 0.4
    nt.links.new(stretch.outputs[0], n.inputs["Vector"])
    ramp = nt.nodes.new("ShaderNodeValToRGB")
    stops = ramp.color_ramp.elements
    stops[0].position = 0.24
    stops[0].color = rgb(palette[0])
    stops[1].position = 0.77
    stops[1].color = rgb(palette[-1])
    for i, c in enumerate(palette[1:-1]):
        stops.new(0.24 + 0.52 * (i + 1) / (len(palette) - 1)).color = rgb(c)
    nt.links.new(n.outputs[0], ramp.inputs[0])
    nt.links.new(ramp.outputs[0], nt.nodes.get("Principled BSDF").inputs["Base Color"])
    return m


walnut = timber("Waxed walnut", ["4E2B1A", "774128", "925632", "75432B", "AD7146"])
cherry = timber("Cherry veneer", ["A56433", "B97746", "AE6532", "C2894C", "E3AE66"])
lining = mat("Velveteen", "193B36", 0.02, 0.85, 93)
lining.node_tree.nodes.get("Principled BSDF").inputs["Sheen Weight"].default_value = 0.33
gold = mat("Patinated brass", "C4934A", 0.77, 0.29, 42)
polished = mat("Lapped blocks", "DDDEDC", 0.96, 0.13, 30)
etched = mat("Etched grey", "454A4A", 0.72, 0.38)


def lid(key, w, d, h):
    begin = now()
    # Lid local axes: hinge along x. Rotation slightly over 90 degrees.
    box((0, d * 0.5, -0.12), (w, d, 0.56), walnut, 0.138)
    box((0, d * 0.5, 0.172), (w - 1.19, d - 1.12, 0.125), cherry, 0.052)
    box((0, d * 0.5, 0.28), (w - 1.94, d - 2.14, 0.21), lining, 0.084)
    for sn in (-1, 1):
        box((sn * (w * 0.5 - 0.357), d * 0.5, 0.23), (0.652, d - 0.084, 0.669), walnut, 0.095)
    for y in (0.369, d - 0.37):
        box((0, y, 0.239), (w - 1.31, 0.667, 0.711), walnut, 0.109)
    a = key == "S26"
    # Insert label, a check stamp and the maintenance ticket.
    for y in (d - 1.95, d - 2.01):
        stroke(-w * 0.36, y, w * 0.36, y, 0.394, 0.017, gold)
    written("MASS  STANDARDS" if a else "GAUGE  BLOCKS", 0, d - 3.0, 0.398, 1.26, ivory, 0, True)
    written(
        "REFERENCE    /    METROLOGY      •      " + key, 0, d - 4.06, 0.398, 0.401, label, 0, True
    )
    for y in (d - 4.63, d - 4.72):
        stroke(-w * 0.27, y, w * 0.27, y, 0.397, 0.018, gold)
    for j in range(2):
        x = -4.27 + j * 8.18
        start = now()
        sheet(0, 0, 0.394, 7.555, 4.431, 0.018, vellum, 0, 0.094)
        for t, y in (
            (
                "MILLI    /    INSTRUMENT RECORD" if j == 0 else "CHECK    /    " + key + "     07",
                1.586,
            ),
            (
                "Inventory     " + ("WT-26-06" if a else "GB-11-03")
                if j == 0
                else "19   DEC   2026",
                0.173,
            ),
            ("Temperature      20 °C" if j == 0 else "Working reference", -0.616),
            ("Inspection copy     /    26" if j == 0 else "BENCH LOG    07", -1.37),
        ):
            written(
                t,
                -3.238,
                y,
                0.419,
                0.304 if y > 1 else 0.362,
                char,
                0,
                y > 1,
                True,
                y < 1 and j == 1,
            )
        for y in (1.082, -0.21, -0.963, -1.749):
            stroke(-3.39, y, 3.23, y, 0.42, 0.018, fine)
        if j:
            for r in (0.667, 0.754):
                ring((2.34, 0.261, 0.427), r, 0.023, leather, zero)
            written("LAB", 2.34, 0.313, 0.431, 0.381, leather, -0.28, True)
        sheet(-1.686, 2.12, 0.442, 2.126, 0.651, 0.014, tape, 0.081, 0.034)
        group(start, (x, 4.66, 0), (0, 0, 0.031 if j else -0.022))
    for u in (-1.0, 1.0):
        box((u * w * 0.331, d - 0.221, 0.58), (1.87, 0.322, 0.224), gold, 0.048)
        for dx in (-0.65, 0.65):
            cyl((u * w * 0.331 + dx, d - 0.221, 0.709), 0.107, 0.039, steel2)
    group(begin, (0, d * 0.5 - 0.17, h + 0.012), (radians(102), 0, 0))


def case(key):
    x0, y0, ang, w, d, h = CASES[key]
    start = now()
    box((0, 0, 0.333), (w - 0.084, d - 0.084, 0.663), walnut, 0.192)
    from .fitted import hinge, seats

    for sn in (-1, 1):
        box((sn * (w * 0.5 - 0.36), 0, h * 0.5), (0.722, d, h), walnut, 0.134)
        box((0, sn * (d * 0.5 - 0.36), h * 0.5), (w - 1.318, 0.719, h), walnut, 0.148)
        for z in (0.711, h - 0.55):
            box((0, sn * (d * 0.5 + 0.002), z), (w - 0.249, 0.016, 0.044), gold, 0.005)
        for j in range(6):
            box(
                (sn * (w * 0.5 - 0.423), -d * 0.5 - 0.009, 0.529 + (h - 1.18) * j / 5),
                (0.546, 0.025, 0.318),
                cherry,
                0.021,
            )
        # Drop latch, pivots, brass knuckles and opening stay.
        x = sn * w * 0.331
        box((x, -d * 0.5 - 0.056, h - 1.42), (2.113, 0.176, 2.265), gold, 0.121)
        box((x, -d * 0.5 - 0.197, h - 1.28), (1.483, 0.264, 1.238), brass, 0.092)
        box((x, -d * 0.5 - 0.337, h - 1.02), (0.704, 0.054, 0.344), coal, 0.056)
        cyl((x, -d * 0.5 - 0.246, h - 1.995), 0.121, 1.744, gold, Y)
        for dx in (-0.746, 0.746):
            for z in (h - 2.31, h - 0.52):
                bolt((x + dx, -d * 0.5 - 0.175, z), 0.092, X)
        hinge(x, d, h)
        # The stays are anchored at both ends.
        for yy, zz in ((d * 0.155, h - 0.247), (d * 0.6, h + 8.36)):
            cyl((sn * (w * 0.5 - 0.934), yy, zz), 0.149, 0.35, gold, Y)
        s0 = (sn * (w * 0.5 - 0.91), d * 0.155, h - 0.247)
        s1 = (sn * (w * 0.5 - 0.90), d * 0.6, h + 8.36)
        wire([s0, s1], 0.073, leather)
    lid(key, w, d, h)
    seats(key, w, d, h)
    group(start, (x0, y0, 0), (0, 0, radians(ang)))


def tray():
    start = now()
    box((0, 0, 0.27), (23.88, 17.91, 0.54), navy, 0.28)
    box((0, 0, 0.58), (23.2, 17.2, 0.127), lining, 0.085)
    for t in [-1, 1]:
        box((t * 11.761, 0, 1.074), (0.341, 17.79, 1.752), navy, 0.084)
        box((0, t * 8.757, 1.074), (23.69, 0.341, 1.752), navy, 0.084)
    box((0, 1.0, 0.99), (23.44, 0.21, 1.326), navy, 0.047)
    for x in (-4.0, 4.0):
        box((x, 4.861, 1.0), (0.22, 7.756, 1.443), navy, 0.061)
    for k in range(3):
        x = (k - 1) * 8.0
        for j in range(2):
            o = radial("Retaining ring", 0, 0.0, 0, 1.13, 1.399, 0.392, black if k else steel2)
            o.rotation_euler = (-pi / 2, 0, 0)
            o.location = (x - 1.74 + j * 3.33, 5.0 + rng.uniform(-1.0, 1.0), 0.65)
            ring((x - 1.74 + j * 3.33, o.location.y, 1.032), 1.305, 0.021, steel2, zero)
    for k in range(5):
        y = -7.0 + k * 1.53
        x = -9.1 + 0.54 * k
        r = 0.11 + 0.028 * k
        d = 10.0 + k * 1.6
        cyl((x + d * 0.5, y, 0.648 + r), r, d, steel, Y, edge=0.013, n=6)
        cyl((x, y, 0.648 + r + 0.45), r, 1.0, steel, edge=0.009, n=6)
        cyl((x + d - 0.97, y, 0.648 + r), r + 0.014, 0.73, tab if k % 2 else blue, Y)
    group(start, (35, 63, 0), (0, 0, radians(-8)))
