"""Workcell-specific changes for the opt-in reference profile. Unit: mm.

Each task uses its own builder's stock names. A fixed lamp aim only replaces
lights previously aimed at cfg['C'] on each sampled layout. All other lights
keep their original transforms, in particular the rear panel wash.
"""
from __future__ import annotations


SHARED = ("ESD lamp", "Side lamp", "Cool strip")
# Aim around a nominal bench in the world frame. Neither the current fixture
# nor the task goal is available to the layout of lights.
AIM = {
    "typec": ((392, -8, 48), SHARED),
    "typea": ((402, 0, 53), SHARED),
    "icsp": ((400, 0, 46), SHARED),
    "m2": ((420, 38, 48), SHARED + ("Left strip", "Front fill")),
    "rail": ((437, 0, 68), SHARED),
    "terminal": ((372, 0, 61), SHARED + ("Linear task source", "Shallow Fresnel glint")),
    "spindle": ((429, 6, 71), SHARED + ("Measuring lamp", "Cool bank", "Ground land reflection")),
    "gland": ((423, 6, 62), ("Under shelf strip", "Small reflector", "Vertical strip")),
    "optics": ((400, 0, 70), ("Rectangular task light", "Asymmetric softbox", "Slit reflection", "Hairlight")),
    "wirepath": ((380, -5, 43), ("Ceiling diffuser", "Bench work light", "Strip return")),
    "microstage": ((373, 16, 80), ("Long softbox", "Right return", "Side line")),
    "datumplate": ((369, 8, 75), ("Ceiling", "North strip", "Back strip", "Diffuse reflection", "Spindle reflection")),
}

# Principled stock hypotheses. Signed roughness offsets retain the authored
# grain and machining marks. The clear layer is a dielectric over the painted,
# lacquered or oily substrate. These are not measurements of BRDF or colour.
# Name, metallic, roughness increment, clear layer weight and roughness.
STOCK = {
    "rj45": (("Clear polycarbonate", 0., .028, .12, .12),
             ("EMC enamel", 0., -.035, .23, .31),
             ("Extruded Cat 6 UTP PVC", 0., .045, .14, .28)),
    "typec": (("Drawn nickel", .96, .045, 0., 0.),
              ("Soldermask", 0., -.035, .32, .23)),
    "typea": (("Brushed nickel", .96, .032, 0., 0.),
              ("Screen filter", 0., -.041, .46, .105),
              ("Powder coated zinc", .015, .047, .12, .33)),
    "icsp": (("Tinned copper", .94, .075, 0., 0.),
             ("Fibreglass edge", 0., .067, 0., 0.),
             ("Insulation", 0., .038, .075, .27)),
    "m2": (("Night blue solder resist", 0., -.041, .345, .22),
           ("Transfer mould compound", 0., .073, 0., 0.),
           ("Spring phosphor bronze", .97, .027, 0., 0.)),
    "rail": (("Grey PA6 with glass load", 0., .072, 0., 0.),
             ("Relay encapsulation", 0., -.062, .175, .19),
             ("Zinc coated strip steel", .885, .065, 0., 0.)),
    "terminal": (("PT natural grey mould", 0., .052, 0., 0.),
                 ("Orange PBT plunger", 0., -.033, .16, .26),
                 ("Tinned crimp face", .93, .062, 0., 0.)),
    "spindle": (("C75 phosphate", .365, .105, .18, .26),
                ("Machined tooling plate", .86, .046, .07, .34),
                ("Bearing ball", .97, .012, .16, .096)),
    "gland": (("Carbon black NBR 70", 0., .082, 0., 0.),
              ("Natural acetal register", 0., -.04, .13, .27),
              ("Brushed 304L", .95, .052, 0., 0.)),
    "optics": (("Optical table stainless", .91, .059, 0., 0.),
               ("Black flocked light trap", 0., .095, 0., 0.),
               ("PTFE seats", 0., .066, 0., 0.)),
    "wirepath": (("Light nylon 6.6", 0., .065, 0., 0.),
                 ("Printed jacket RAL 7021", 0., -.024, .16, .28),
                 ("Vermilion elastomer", 0., .083, 0., 0.)),
    "microstage": (("Frosted field", 0., .094, 0., 0.),
                   ("Alumina strip", 0., -.021, .115, .23),
                   ("Aged white enamel", 0., .035, .28, .315)),
    "datumplate": (("Oiled iron", .81, -.01, .315, .15),
                   ("Worn sea green lacquer", .035, .062, .27, .23),
                   ("Stone gray", 0., .073, 0., 0.)),
}


def set_surface(mat, metal, delta, coat, coat_rough):
    tree = mat.node_tree
    bs = tree.nodes["Principled BSDF"].inputs
    rough = bs["Roughness"]
    if rough.is_linked:
        add = tree.nodes.new("ShaderNodeMath")
        add.operation = "ADD"
        add.use_clamp = True
        add.inputs[1].default_value = delta
        tree.links.new(rough.links[0].from_socket, add.inputs[0])
        tree.links.new(add.outputs[0], rough)
    else:
        rough.default_value = min(1., max(.015, rough.default_value + delta))
    # Leave the stock's existing wear map intact if metallicity is textured.
    if not bs["Metallic"].is_linked:
        bs["Metallic"].default_value = metal
    bs["Coat Weight"].default_value = coat
    bs["Coat Roughness"].default_value = coat_rough


def enhance(g, task):
    from visual_profile import reference_pass
    current = reference_pass()
    if not current or task not in STOCK:
        return
    if task in AIM:
        from mathutils import Vector
        target, names = AIM[task]
        for obj in g["s"].objects:
            if obj.type == "LIGHT" and obj.data.name in names:
                obj.rotation_euler = (Vector(target) - obj.location).to_track_quat("-Z", "Y").to_euler()
    recipes = {row[0]: row[1:] for row in STOCK[task]}
    for mat in g["b"].data.materials:
        # Blender appends .001 etc. to duplicate library materials.
        name, _, suffix = mat.name.rpartition(".")
        key = name if len(suffix) == 3 and suffix.isdigit() else mat.name
        if mat.users and mat.use_nodes and key in recipes:
            set_surface(mat, *recipes[key])
