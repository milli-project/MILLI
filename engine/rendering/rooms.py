"""Build the already sampled room as render-only Cycles geometry."""
import math

import bmesh
import bpy
from mathutils import Euler, Vector


def _finish(name, color, finish, scale):
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    tree = material.node_tree
    new, link = tree.nodes.new, tree.links.new
    shader = tree.nodes["Principled BSDF"].inputs
    shader["Base Color"].default_value = (*color, 1.)
    shader["Roughness"].default_value = {
        "metal": .29, "ceramic": .21, "wood": .43, "fabric": .77, "plaster": .85,
        "leaf": .36, "screen": .24,
    }.get(finish, .52)
    emission = {"window": 2.6, "diffuser": 1.45, "screen": .47, "lamp": 1.8}.get(finish)
    if emission:
        shader["Emission Color"].default_value = (*color, 1.)
        shader["Emission Strength"].default_value = emission
    if finish == "metal":
        shader["Metallic"].default_value = .72
    if finish == "ceramic":
        shader["Coat Weight"].default_value = .27
    if finish == "fabric":
        shader["Sheen Weight"].default_value = .21
    if finish not in ("fabric", "concrete", "plaster", "stone", "wood", "pegboard"):
        return material

    def vector(operation, source, value=None):
        node = new("ShaderNodeVectorMath")
        node.operation = operation
        link(source, node.inputs[0])
        if value is not None:
            node.inputs[1].default_value = value
        return node

    # World coordinates keep the grain continuous across adjacent boards.
    xyz = new("ShaderNodeNewGeometry").outputs["Position"]
    size = {"fabric": 300, "plaster": 92, "concrete": 6, "wood": 28,
            "stone": 90, "pegboard": 23}[finish]
    k = size / scale
    coords = vector("MULTIPLY", xyz, (0 if finish == "pegboard" else k,
                                     k*.08 if finish == "wood" else k, k)).outputs[0]
    if finish == "pegboard":
        uv = vector("FRACTION", coords).outputs[0]
        centre = vector("SUBTRACT", uv, (0., .5, .5)).outputs[0]
        radius = vector("LENGTH", centre).outputs["Value"]
        cut = new("ShaderNodeMath")
        cut.operation = "GREATER_THAN"
        link(radius, cut.inputs[0])
        cut.inputs[1].default_value = .142
        tone = cut.outputs[0]
        shadow, highlight = .065, 1.
    else:
        noise = new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = 1.
        noise.inputs["Detail"].default_value = 4.
        noise.inputs["Roughness"].default_value = .66
        link(coords, noise.inputs["Vector"])
        tone = noise.outputs["Fac"]
        shadow, highlight = (.39, 1.55) if finish in ("wood", "fabric") else (.75, 1.15)
    mix = new("ShaderNodeMixRGB")
    for i, gain in enumerate((shadow, highlight), 1):
        mix.inputs[i].default_value = (*[v*gain for v in color], 1.)
    link(tone, mix.inputs[0])
    link(mix.outputs[0], shader["Base Color"])
    bump = new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = .29
    bump.inputs["Distance"].default_value = scale*(.005 if finish == "pegboard" else .00045)
    link(tone, bump.inputs["Height"])
    link(bump.outputs["Normal"], shader["Normal"])
    return material


def _mesh(name, shape, size):
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    if shape == "box":
        bmesh.ops.create_cube(bm, size=1)
    elif shape in ("pot", "shade", "cylinder"):
        taper = {"pot": (.36, .50), "shade": (.50, .35), "cylinder": (.5, .5)}
        r1, r2 = taper[shape]
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32,
                              radius1=r1, radius2=r2, depth=1)
        for face in bm.faces:
            face.smooth = len(face.verts) == 4
    elif shape == "ring":
        # Hollow spanners, with a hexagonal bore.
        loops = []
        for r, z in ((.5,-.5), (.5,.5), (.31,.5), (.31,-.5)):
            points = []
            for i in range(24):
                t = i*math.pi/12
                radius = r if r == .5 else r / math.cos(t % (math.pi/3) - math.pi/6)
                points.append(bm.verts.new((radius*math.cos(t), radius*math.sin(t), z)))
            loops.append(points)
        for a, b in zip(loops, loops[1:]+loops[:1]):
            for i in range(24):
                bm.faces.new((a[i-1], a[i], b[i], b[i-1]))
    elif shape in ("leaf", "pillow"):
        bmesh.ops.create_uvsphere(bm, u_segments=24, v_segments=16, radius=.5)
        for v in bm.verts:
            if shape == "pillow":
                v.co = [math.copysign(abs(c*2.)**.55, c)*.5 for c in v.co]
            else:
                x, y, z = v.co
                v.co = (.092*x + .93*z*z - .54*abs(y), y*(1-2.8*z*z), z)
        for face in bm.faces:
            face.smooth = True
    else:
        bm.free()
        raise ValueError(f"Unknown room primitive {shape!r}")
    bmesh.ops.scale(bm, vec=Vector(size), verts=bm.verts[:])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    return mesh


def build_room(scene, plan, basis, scale, offset=0.):
    """One collection per set. Meshes and shaders are shared within the set."""
    collection = bpy.data.collections.new("MILLI room / " + plan["category"])
    scene.collection.children.link(collection)
    materials, meshes = {}, {}
    for i, part in enumerate(plan["props"]):
        if offset > 0 and part.get("role") == "floor":
            # A floor-level task already supplies its calibrated ground surface.
            continue
        name = "_milli_decor_" + str(i)
        finish = part["finish"]
        mat_key = (finish, tuple(part["color"]))
        if mat_key not in materials:
            materials[mat_key] = _finish(name + "_" + finish, part["color"], finish, scale)
        size = tuple(d * scale for d in part["size"])
        shape = part.get("shape", "box")
        mesh_key = shape, size, mat_key
        if mesh_key not in meshes:
            mesh = _mesh(name, shape, size)
            mesh.materials.append(materials[mat_key])
            meshes[mesh_key] = mesh
        obj = bpy.data.objects.new(name, meshes[mesh_key])
        collection.objects.link(obj)
        obj.location = basis @ (Vector(part["position"]) + Vector((0,0,offset))) * scale
        rotation = Euler(tuple(math.radians(d) for d in part.get("rotation", (0,0,0))))
        obj.rotation_euler = (basis @ rotation.to_matrix()).to_euler()
        edge = min(part.get("bevel", 0.) * scale, .47*min(size))
        if edge and shape not in ("leaf", "pillow"):
            bevel = obj.modifiers.new("Rounded edges", "BEVEL")
            bevel.width = edge
            bevel.segments = 5 if edge > .02*scale else 3
            bevel.harden_normals = True
            if shape == "box":
                obj.modifiers.new("Face normals", "WEIGHTED_NORMAL")
