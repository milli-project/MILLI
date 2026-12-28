"""Renderer-only component recipes. Names are exact solver visual geoms.

The first pass specifies materials. The second specifies a machining process
and axial positions in each part's *own* half-lengths. No position is based
on a camera, contact reading, task goal or trial seed.
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class Part:
    names: str
    finish: str
    operation: str = ""
    locations: tuple = ()


# Linear dimensions are in the original instrument models. Surface finishes
# and small tooling marks are hypotheses, not vendor metrology.
PARTS = {
    "S01": (
        Part("s01_visual11", "optical"),
        Part("s01_post", "chrome"),
        Part("s01_sleeve", "hardcoat", "turn", (-0.83, 0.81)),
        Part("s01_shoe_v", "gunmetal", "edge", (0.68,)),
    ),
    "S02": (
        Part("s02-chamber", "optical"),
        Part("s02-flange421 s02-flange549", "shell", "joint", (-0.56,)),
        Part(
            "sample/grip reference/grip", "teal", "rib", (-0.51, -0.26, 0, 0.26, 0.51)
        ),
        Part("sample/rail-1 sample/rail1 reference/rail-1 reference/rail1", "ground"),
    ),
    "S03": (
        Part("post", "chrome"),
        Part("seat", "hardcoat", "turn", (-0.19,)),
        Part("bracket/base", "gunmetal"),
        Part("bracket/edge", "teal", "joint", (-0.63,)),
        Part("mirror/back", "optical", "turn", (0.54,)),
    ),
    "S04": (
        Part("polarimeter/bench", "gunmetal", "edge", (0.46,)),
        Part("foot0 foot1 foot2 foot3", "optical"),
        Part("holder0 holder1 holder2 holder3", "ground", "turn", (0.69,)),
        Part("meter/case", "resin", "joint", (-0.31,)),
    ),
    "S05": (
        Part("A/mounting_plate B/mounting_plate", "gunmetal", "turn", (0.52,)),
        Part("A/foot B/foot", "fused"),
        Part("A/stand B/stand", "resin"),
        Part("near_stand-rod far_stand-rod", "ground"),
        Part("s05_source", "optical", "turn", (-0.71, 0.63, 0.72)),
    ),
    "S06": (
        Part("extrusion", "satin", "edge", (-0.29, 0.28)),
        Part("rail/l rail/r", "ground"),
        Part("lamp/case", "shell", "joint", (-0.62,)),
        Part("screen/casting", "optical"),
        Part("carriage/grip", "rubber", "rib", (-0.42, 0, 0.42)),
    ),
    "S07": (
        Part("cast/base cast/head", "enamel"),
        Part("objective/stand", "shell", "joint", (0.56,)),
        Part("objective/dial fine/-1 fine/1", "hardcoat", "turn", (-0.48, 0.48)),
        Part("stage/rib-1 stage/rib1", "optical"),
    ),
    "S08": (
        Part("cast/base cast/pillar", "enamel"),
        Part("eyering/stand", "shell", "joint", (0.61,)),
        Part("eyering/dial", "optical", "turn", (0.26,)),
        Part("guide/-1 guide/1", "ground"),
        Part("longitudinal/race lateral/race", "satin", "turn", (-0.45,)),
    ),
    "S09": (
        Part("cast/base cast/shoulder", "enamel"),
        Part("polarizer analyzer", "optical"),
        Part("azimuth/stand", "shell", "joint", (0.50,)),
        Part("azimuth/race optic-u/race optic-v/race", "chrome", "turn", (-0.51, 0.43)),
        Part("bridge/-1 bridge/1", "satin"),
    ),
    "S10": (
        Part("cast/base cast/head", "enamel"),
        Part("led/tray", "optical"),
        Part("field-stop/stand", "shell", "joint", (0.64,)),
        Part("field-stop/dial", "gunmetal", "turn", (-0.45,)),
        Part("condenser-x/stand condenser-y/stand condenser-z/stand", "shell"),
    ),
    "S11": (
        Part("s11_front_body", "gauge", "turn", (-0.54, 0.61)),
        Part("s11_column s11_stem", "chrome"),
        Part("s11_foot", "gauge", "edge", (-0.56,)),
        Part("s11_rail_base", "ground"),
    ),
    "S12": (
        Part("yoke anvil/arm spindle/arm", "gauge"),
        Part("rod", "ground"),
        Part("bushing", "chrome", "turn", (0.38,)),
        Part("inspection/table", "resin", "joint", (-0.68,)),
    ),
    "S13": (
        Part("case", "gauge", "turn", (-0.68, 0.58)),
        Part("bezel", "hardcoat"),
        Part("runner/-1 runner/1", "gunmetal"),
        Part("slideway/-1 slideway/1 shaft", "ground"),
        # Follow the existing nine grip lands (dimensions.thickness) in mm.
        Part(
            "grip", "rubber", "rib", tuple((-11.91 + j * 2.83) / 19 for j in range(9))
        ),
    ),
    "S14": (
        Part("steel sheet/rail-1 sheet/rail1 sheet/tail-1 sheet/tail1", "ground"),
        Part("probe/grip", "rubber", "rib", (-0.33, -0.11, 0.11, 0.33)),
        Part("probe/guide", "chrome", "turn", (-0.38,)),
        Part("bench/pad", "resin", "joint", (-0.54,)),
    ),
    "S15": (
        Part("column/-1 column/1", "chrome"),
        Part("base cast/sole", "gauge", "edge", (-0.58,)),
        Part("rack/race", "satin", "turn", (0.31,)),
        Part("rack/stand", "shell", "joint", (0.66,)),
    ),
    "S16": (
        Part("meter/shell", "boot", "rib", (-0.68, -0.47, -0.26)),
        Part("meter/case", "resin", "joint", (0.12,)),
        Part("meter/switch", "rubber", "turn", (-0.44,)),
        Part("cradle", "satin"),
        Part("meter/base", "rubber"),
    ),
    "S17": (
        Part("barrel/grip", "resin", "joint", (-0.42,)),
        Part("barrel/tube", "rubber", "rib", (-0.55, -0.39, -0.23, -0.07)),
        Part("barrel/safety", "rubber", "turn", (-0.51, 0.41)),
        Part("plate", "hardcoat"),
        Part("standoff bent-flange", "satin"),
    ),
    "S18": (
        Part("high/strip low/strip", "copper"),
        Part("high/post low/post", "satin", "turn", (0.82,)),
        Part("high/base low/base", "resin", "joint", (0.31,)),
        Part("jig", "hardcoat", "edge", (-0.55,)),
        Part("rubber/mat", "rubber"),
    ),
    "S19": (
        Part("bus", "copper"),
        Part("guide", "ground"),
        Part("rim", "chrome", "turn", (0.45,)),
        Part("bakelite", "phenolic", "joint", (-0.56,)),
    ),
    "S20": (
        Part("scope/case", "shell", "joint", (-0.66,)),
        Part("scope/front", "resin"),
        Part("stand-1 stand1", "rubber"),
        Part("vise/base", "hardcoat", "edge", (0.55,)),
    ),
    "S21": (
        Part("rail rail-1 rail1", "ground"),
        Part("beam", "gunmetal", "edge", (0.47,)),
        Part("near/plate far/plate", "satin"),
        Part("upper/spindle", "chrome", "turn", (0.61,)),
        Part("tray", "rubber", "joint", (-0.51,)),
    ),
    "S22": (
        Part("platen", "gunmetal", "edge", (-0.52,)),
        Part("pillar-1 pillar1 linkage", "ground"),
        Part("upper/bridge lower/bridge", "satin", "edge", (0.47,)),
        Part("load-cell", "chrome", "turn", (-0.61, 0.42)),
    ),
    "S23": (
        Part("backer", "hardcoat", "edge", (0.59,)),
        Part("holder", "resin", "joint", (0.32,)),
        Part("transmit/cap receive/cap", "gauge", "joint", (-0.56,)),
        Part("boot", "rubber", "rib", (-0.45, -0.08, 0.29)),
        Part("anchor", "ground"),
    ),
    "S24": (
        Part("plinth", "enamel", "edge", (-0.45,)),
        Part("drive", "gunmetal", "joint", (-0.18,)),
        Part("trunnion", "ground"),
        Part("handwheel", "phenolic", "turn", (-0.44, 0.44)),
        Part("side-1 side1", "hardcoat"),
    ),
    "S25": (
        Part("rim", "phenolic", "turn", (-0.42, 0.42)),
        Part("crank", "rubber", "rib", (-0.4, -0.2, 0, 0.2, 0.4)),
        Part("load-post force-stem", "chrome"),
        Part("meter/case", "resin", "joint", (-0.26,)),
    ),
    "S27": (
        Part("base arm", "teal", "edge", (-0.55,)),
        Part("rail/hundred rail/ten rail/fine", "satin"),
        Part("pivot", "ground", "turn", (-0.91, 0.91)),
    ),
    "S28": (
        Part("gate/-1 gate/1", "resin", "joint", (-0.52,)),
        Part("gate/cross", "optical"),
        Part("upright clamp", "chrome"),
        Part("handle", "rubber", "rib", (-0.49, -0.22, 0.05, 0.32)),
        Part("floor", "gunmetal"),
    ),
    "S29": (
        Part("plate", "satin", "edge", (0.41,)),
        Part("encoder", "optical", "joint", (0.51,)),
        Part("ring", "ground", "turn", (0.34,)),
        Part("north/bridge south/bridge", "satin"),
    ),
    "S30": (
        Part("left/handle right/handle", "teal", "joint", (-0.26,)),
        Part("left/stub right/stub", "chrome"),
        Part("left/threads right/threads", "ground"),
        Part("left/rim right/rim", "resin", "rib", (-0.45, 0.02, 0.49)),
    ),
}
