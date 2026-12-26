"""Cycles tabletop finishes. Distances in the sampled plan are in metres."""
import bpy

from .blender import _image


def build_surface(name, settings, *, units_per_meter=1.):
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    tree = material.node_tree
    new, link = tree.nodes.new, tree.links.new
    shader = tree.nodes["Principled BSDF"].inputs
    style = settings["preset"]
    color = settings["color"]
    rough = settings["roughness"]
    shader["Metallic"].default_value = settings["metallic"]
    shader["Roughness"].default_value = rough
    shader["Base Color"].default_value = (*color, 1)

    # Object space keeps grain attached through pose changes. All native
    # worktops use baked dimensions, in mm, cm or m depending on the studio.
    coords = new("ShaderNodeTexCoord")
    mapping = new("ShaderNodeVectorMath")
    mapping.operation = "MULTIPLY"
    rate = 1 / (settings["tile_size"] * units_per_meter)
    stretch = .021 if style == "brushed_steel" else 1.
    mapping.inputs[1].default_value = (rate * stretch, rate, rate)
    link(coords.outputs["Object"], mapping.inputs[0])
    uvw = mapping.outputs[0]

    def texture(key):
        image = new("ShaderNodeTexImage")
        image.image = _image(settings[key])
        image.projection = "BOX"
        image.projection_blend = .15
        if key != "texture":
            image.image.colorspace_settings.name = "Non-Color"
        link(uvw, image.inputs["Vector"])
        return image.outputs["Color"]

    def noise(scale):
        source = new("ShaderNodeTexNoise")
        source.inputs["Scale"].default_value = scale
        source.inputs["Detail"].default_value = 4.
        source.inputs["Roughness"].default_value = .62
        link(uvw, source.inputs["Vector"])
        return source.outputs["Fac"]

    def remap(value, low, high, start=.2, end=.8):
        node = new("ShaderNodeMapRange")
        node.inputs["From Min"].default_value = start
        node.inputs["From Max"].default_value = end
        node.inputs["To Min"].default_value = low
        node.inputs["To Max"].default_value = high
        link(value, node.inputs[0])
        return node.outputs[0]

    def tint(value, rgb):
        node = new("ShaderNodeMixRGB")
        node.blend_type = "MULTIPLY"
        node.inputs[0].default_value = 1.
        node.inputs[1].default_value = (*rgb, 1)
        link(value, node.inputs[2])
        return node.outputs[0]

    depth_mm = .046
    middle, span = .5, .3
    if "texture" in settings:
        # Normalize the measured linear mean before applying the requested
        # albedo. The source wood is dark red and needs a substantial lift.
        gain = [c / mean for c, mean in zip(color, settings["texture_mean"])]
        albedo = tint(texture("texture"), gain)
        if style in ("honey_oak", "walnut"):
            # A tinted finish softens the raw timber's very dark open pores.
            stain = new("ShaderNodeMixRGB")
            stain.inputs[0].default_value = .48
            stain.inputs[1].default_value = (*color, 1)
            link(albedo, stain.inputs[2])
            albedo = stain.outputs[0]
        grain = texture("roughness_map")
        middle, span = settings.get("roughness_mean", .5), .15
        # Tops lie in the XY plane without UV tangents. Fade the object-
        # space normal map out on bevels and vertical sides.
        normal = new("ShaderNodeNormalMap")
        normal.space = "OBJECT"
        link(texture("normal_map"), normal.inputs["Color"])
        face = new("ShaderNodeSeparateXYZ")
        link(new("ShaderNodeNewGeometry").outputs["Normal"], face.inputs[0])
        power = {"cognac_leather": 1.65, "honey_oak": .36, "walnut": .42}.get(style, .85)
        link(remap(face.outputs["Z"], 0., power, .7, .995), normal.inputs["Strength"])
        link(normal.outputs["Normal"], shader["Normal"])
        if style == "denim":
            shader["Sheen Weight"].default_value = .26
        elif style == "cognac_leather":
            relief = new("ShaderNodeMixRGB")
            relief.blend_type = "MULTIPLY"
            relief.inputs[0].default_value = 1.
            link(albedo, relief.inputs[1])
            link(remap(grain, 1.28, .72, middle - .08, middle + .08), relief.inputs[2])
            albedo = relief.outputs[0]
        else:
            shader["Coat Weight"].default_value = .12
    elif style in ("white_quartz", "terrazzo"):
        cells = new("ShaderNodeTexVoronoi")
        cells.inputs["Scale"].default_value = 1.
        link(uvw, cells.inputs["Vector"])
        grain = height = noise(3.)
        depth_mm = .012
        if style == "white_quartz":
            # Sparse mineral grains in a polished, cool white binder.
            flecks = remap(cells.outputs["Distance"], .38, 1., .075, .22)
            albedo = tint(flecks, color)
        else:
            # Shrink each stone by its distance from the cell boundary.
            edges = new("ShaderNodeTexVoronoi")
            edges.feature = "DISTANCE_TO_EDGE"
            edges.inputs["Scale"].default_value = 1.
            link(uvw, edges.inputs["Vector"])
            chips = new("ShaderNodeValToRGB")
            chips.color_ramp.interpolation = "CONSTANT"
            colors = chips.color_ramp.elements
            colors[0].color = (.075, .09, .11, 1)
            colors.new(.4).color = (.85, .8, .71, 1)
            colors.new(.57).color = (.42, .18, .095, 1)
            colors.new(.7).color = (.12, .23, .24, 1)
            link(cells.outputs["Color"], chips.inputs["Fac"])
            mix = new("ShaderNodeMixRGB")
            mix.inputs[1].default_value = (*color, 1)
            link(remap(edges.outputs["Distance"], 0., 1., .102, .122), mix.inputs[0])
            link(chips.outputs[0], mix.inputs[2])
            albedo = mix.outputs[0]
    else:
        grain = noise(1.)
        height = grain
        variation = .21 if style == "brushed_steel" else .47
        albedo = tint(remap(grain, 1 - variation, 1 + variation, .29, .71), color)
        if style == "slate":
            height = noise(26.)
            depth_mm = .25
        if style == "brushed_steel":
            shader["Anisotropic"].default_value = .48
            depth_mm = .01
            span = .54

    link(albedo, shader["Base Color"])
    link(remap(grain, max(0., rough - .115), min(1., rough + .115),
               middle - span, middle + span), shader["Roughness"])
    if "texture" not in settings:
        bump = new("ShaderNodeBump")
        bump.inputs["Distance"].default_value = depth_mm * .001 * units_per_meter
        bump.inputs["Strength"].default_value = .54
        link(height, bump.inputs["Height"])
        link(bump.outputs["Normal"], shader["Normal"])
    return material
