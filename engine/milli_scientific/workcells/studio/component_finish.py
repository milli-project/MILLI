"""Object-local finishes for the optical, gauging, electrical and test stands."""

from .atelier import mat
from .component_specs import PARTS
from .finishing import relief

# Base colour, metallic fraction, roughness, bump distance in micrometres,
# lateral noise frequency per cm and anisotropy of the process. Surface
# quantities describe plausible alternatives, not measured vendor BRDFs.
RECIPES = {
    "optical": ("1C2022", 0.39, 0.49, 4.0, 18.0, 0.0),
    "hardcoat": ("282E31", 0.69, 0.36, 6.0, 23.0, 0.11),
    "gunmetal": ("3D474F", 0.73, 0.32, 5.0, 13.0, 0.20),
    "satin": ("AFB2AF", 0.88, 0.35, 3.0, 17.0, 0.31),
    "chrome": ("C1C4C5", 0.95, 0.19, 1.4, 21.0, 0.17),
    "ground": ("A7AAAB", 0.9, 0.26, 2.1, 19.0, 0.39),
    "copper": ("CD865D", 0.91, 0.295, 1.8, 14.0, 0.21),
    "shell": ("D9D8CD", 0.01, 0.37, 9.0, 36.0, 0.0),
    "gauge": ("344C64", 0.19, 0.32, 13.0, 13.0, 0.0),
    "enamel": ("E5E2D6", 0.08, 0.31, 12.0, 9.0, 0.0),
    "teal": ("256664", 0.22, 0.36, 10.0, 14.0, 0.0),
    "rubber": ("25272A", 0.0, 0.62, 22.0, 26.0, 0.0),
    "boot": ("EFAA19", 0.0, 0.54, 18.0, 29.0, 0.0),
    "resin": ("353C40", 0.0, 0.435, 9.0, 28.0, 0.0),
    "phenolic": ("27201D", 0.04, 0.27, 4.0, 20.0, 0.0),
    "fused": ("237272", 0.01, 0.46, 28.0, 3.4, 0.0),
}


def finish_material(kind, cut):
    color, metal, rough, microns, noise, direction = RECIPES[kind]
    out = mat("Test stand / " + kind + " / " + cut, color, metal, rough)
    bs = out.node_tree.nodes["Principled BSDF"]
    if kind in ("gauge", "enamel", "teal"):
        bs.inputs["Coat Weight"].default_value = 0.23
        bs.inputs["Coat Roughness"].default_value = 0.25
    bs.inputs["Anisotropic"].default_value = direction
    if kind == "fused":
        stretch = (0.18, 0.21, 12.0)
    elif direction:
        stretch = {
            "turned": (0.21, 0.21, 6.3),
            "long": (0.08, 3.3, 3.3),
            "cross": (3.3, 0.08, 3.3),
            "cad": (1.0, 1.0, 1.0),
        }[cut]
    else:
        stretch = (1.0, 1.0, 1.0)
    relief(out, noise, microns / 10000.0, 0.035 if direction else 0.055, stretch)
    return out


def apply(rig):
    cache = {}
    inserts = {}
    recessed = {
        "turn": "gunmetal",
        "edge": "satin",
        "joint": "rubber",
        "rib": "phenolic",
    }
    for part in PARTS[rig.key]:
        for name in part.names.split():
            owner = rig.byname[name]
            info = rig.catalog[str(rig.ids[rig.nodes[name][0]])]
            if info["robot"] or owner.hide_render:
                raise ValueError(f"{rig.key}: invalid instrument surface {name}")
            typ = info["type"]
            along = "long" if info["size"][0] >= info["size"][1] else "cross"
            cut = {5: "turned", 6: along}.get(typ, "cad")
            key = (part.finish, cut)
            if key not in cache:
                cache[key] = finish_material(*key)
            owner.data.materials[0] = cache[key]
            owner["milli_surface"] = part.finish
            if part.operation and rig.ep["visual_profile"] == "science-reference-v2":
                op = part.operation
                if op not in inserts:
                    inserts[op] = finish_material(
                        recessed[op], "turned" if op == "turn" else "cad"
                    )
                machine_in_place(owner, info, part, inserts[op])


def machine_in_place(owner, info, part, insert):
    from .atelier import b
    from .component_shape import machine

    prior = owner.data
    edge = next(
        (mod.width * 10 for mod in owner.modifiers if mod.type == "BEVEL"), 0.08
    )
    points, faces, indices = machine(info["type"], info["size"], edge, part)
    surface = b.data.meshes.new(info["name"] + " / " + part.operation)
    surface.from_pydata([(x * 0.1, y * 0.1, z * 0.1) for x, y, z in points], [], faces)
    surface.materials.append(prior.materials[0])
    surface.materials.append(insert)
    for i, poly in enumerate(surface.polygons):
        poly.material_index = indices[i]
        poly.use_smooth = 0 < i < len(indices) - 1
    surface.update()
    surface.set_sharp_from_angle(angle=0.47)
    # Keep the original object, its registered transform, parent, animation
    # and every child. Replace only the local milled primitive.
    owner.modifiers.clear()
    owner.data = surface
    owner["milli_operation"] = part.operation
    if not prior.users:
        b.data.meshes.remove(prior)
