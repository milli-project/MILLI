"""Fine finishes applied to the original registered mesh surfaces.

Imperfections are in object space so they remain fixed to the physical body. All
dimensions are centimetres. These nodes never displace contact or silhouette geometry.
"""

from .atelier import steel, al, deck, coal, black
from .equipment import (
    shell,
    shellbase,
    steel2,
    brass,
    bluegreen,
    baywhite,
    armpaint,
    arminset,
    paint,
    pan,
    navy,
)


def relief(m, scale, ridge, delta, stretch):
    nt = m.node_tree
    ld = nt.nodes.new
    link = nt.links.new
    bs = nt.nodes.get("Principled BSDF")
    coords = ld("ShaderNodeTexCoord")
    mult = ld("ShaderNodeVectorMath")
    mult.operation = "MULTIPLY"
    mult.inputs[1].default_value = stretch
    link(coords.outputs["Object"], mult.inputs[0])
    noise = ld("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 4.25
    noise.inputs["Roughness"].default_value = 0.58
    link(mult.outputs[0], noise.inputs["Vector"])
    normals = bs.inputs["Normal"]
    bump = ld("ShaderNodeBump")
    bump.inputs["Strength"].default_value = 0.22
    bump.inputs["Distance"].default_value = ridge
    link(noise.outputs[0], bump.inputs["Height"])
    if normals.is_linked:
        link(normals.links[0].from_socket, bump.inputs["Normal"])
    link(bump.outputs[0], normals)
    rough = bs.inputs["Roughness"]
    broad = ld("ShaderNodeTexNoise")
    broad.inputs["Scale"].default_value = 0.73
    broad.inputs["Detail"].default_value = 4.6
    link(coords.outputs["Object"], broad.inputs["Vector"])
    mix = ld("ShaderNodeMapRange")
    link(broad.outputs[0], mix.inputs[0])
    mix.inputs[1].default_value = 0.23
    mix.inputs[2].default_value = 0.78
    mix.inputs[3].default_value = -delta
    mix.inputs[4].default_value = delta
    add = ld("ShaderNodeMath")
    add.operation = "ADD"
    add.use_clamp = True
    link(mix.outputs[0], add.inputs[0])
    if rough.is_linked:
        link(rough.links[0].from_socket, add.inputs[1])
    else:
        add.inputs[1].default_value = rough.default_value
    link(add.outputs[0], rough)


def soften(m, radius):
    # A shader fillet avoids chamfering or remeshing thin CAD triangles.
    nt = m.node_tree
    normal = nt.nodes.get("Principled BSDF").inputs["Normal"]
    fillet = nt.nodes.new("ShaderNodeBevel")
    fillet.samples = 3
    fillet.inputs["Radius"].default_value = radius
    if normal.is_linked:
        nt.links.new(normal.links[0].from_socket, fillet.inputs["Normal"])
    nt.links.new(fillet.outputs[0], normal)


def finish_scene():
    for m in [steel, steel2, al, brass]:
        for node in m.node_tree.nodes:
            if node.type == "BUMP":
                node.inputs["Strength"].default_value = 0.106
        relief(m, 5.4, 0.00074, 0.053, (0.69, 0.38, 8.7))
        bs = m.node_tree.nodes.get("Principled BSDF")
        bs.inputs["Anisotropic"].default_value = 0.113
    relief(deck, 12.7, 0.00157, 0.073, (0.053, 3.64, 0.79))
    relief(armpaint, 3.3, 0.00191, 0.057, (1.0, 1.0, 1.0))
    relief(arminset, 14.86, 0.00378, 0.044, (2.0, 1.0, 1.0))
    relief(bluegreen, 8.0, 0.00091, 0.082, (0.069, 0.079, 6.71))
    relief(shell, 3.2, 0.00361, 0.071, (0.06, 0.06, 14.0))
    relief(pan, 4.0, 0.00142, 0.061, (13.0, 0.54, 0.57))
    relief(black, 4.73, 0.00087, 0.069, (0.165, 1.0, 1.6))
    for m, radius in (
        (baywhite, 0.027),
        (armpaint, 0.019),
        (paint, 0.031),
        (arminset, 0.009),
        (black, 0.012),
        (coal, 0.008),
        (navy, 0.014),
        (bluegreen, 0.009),
        (shell, 0.026),
        (shellbase, 0.023),
        (pan, 0.016),
    ):
        soften(m, radius)
