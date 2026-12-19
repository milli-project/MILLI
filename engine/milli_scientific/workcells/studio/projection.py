"""A lossless instrument stream on an emissive photographic surface.
The packed atlas has independent UV offsets at 50 Hz. It never drives the mechanism.
"""

from hashlib import sha256
import json
import numpy as np
from .atelier import b, mat, rgb, s
from .machining import regular


def signal(rig, p, name, x, y, z, w, h, gain=1.29, tint="FFFFFF", base="101716", tone=None):
    if getattr(rig, "geometry_audit", False):
        # Excluded zero-thickness emissive layer. All housings remain fitted.
        return
    source = rig.root / "ports" / name
    img = source.with_suffix(".png")
    q = json.loads(source.with_suffix(".json").read_text())
    assert q["state"] == rig.ep["state"] and q["image"] == sha256(img.read_bytes()).hexdigest()
    nx, ny = q["atlas"]
    visible = mat("Instrument / " + name, base, 0.01, 0.327)
    nt = visible.node_tree
    bs = nt.nodes.get("Principled BSDF")
    new = nt.nodes.new
    link = nt.links.new
    tex = new("ShaderNodeTexImage")
    tex.image = b.data.images.load(str(img), check_existing=True)
    tex.image.name = name + " · registered instrument output"
    tex.image.colorspace_settings.name = "sRGB"
    tex.image.pack()
    tex.image.filepath = "//streams/" + name + ".png"
    tex.interpolation = "Linear"
    tex.extension = "EXTEND"
    tex.image["milli_file"] = q["image"]
    src = new("ShaderNodeTexCoord")
    add = new("ShaderNodeVectorMath")
    add.operation = "ADD"
    add.name = "Measurement phase"
    link(src.outputs["UV"], add.inputs[0])
    link(add.outputs[0], tex.inputs["Vector"])
    offsets = []
    for t in rig.ticks:
        f = q["frame"][int(t)]
        offsets.append(((f % nx) / nx, 1 - (1 + f // nx) / ny, 0.0))
    socket = add.inputs[1]
    socket.default_value = offsets[0]
    if not hasattr(rig, "sockets"):
        rig.sockets = []
    rig.sockets.append((socket, offsets))
    nt["milli_port"] = name
    nt["milli_atlas"] = [nx, ny]
    nt["milli_frames"] = len(offsets)
    if tone:
        # Display phosphor, including the dark grid and the bright trace.
        remap = new("ShaderNodeValToRGB")
        ramp = remap.color_ramp
        ramp.elements[0].color = rgb(tone[0][1])
        ramp.elements[0].position = tone[0][0]
        ramp.elements[1].color = rgb(tone[-1][1])
        ramp.elements[1].position = tone[-1][0]
        for u, c in tone[1:-1]:
            ramp.elements.new(u).color = rgb(c)
        link(tex.outputs[0], remap.inputs[0])
        out = remap.outputs[0]
    else:
        color = new("ShaderNodeVectorMath")
        color.operation = "MULTIPLY"
        color.inputs[1].default_value = rgb(tint)[:3]
        link(tex.outputs[0], color.inputs[0])
        out = color.outputs[0]
    link(out, bs.inputs["Emission Color"])
    bs.inputs["Emission Strength"].default_value = gain
    bs.inputs["Specular IOR Level"].default_value = 0.112
    v = [
        (0.1 * (x + w * i * 0.5), 0.1 * (y + h * j * 0.5), 0.1 * z)
        for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))
    ]
    o = regular("Optical image", v, [(0, 1, 2, 3)], visible)
    uv = o.data.uv_layers.new(name="Instrument")
    uv.data.foreach_set(
        "uv",
        np.array(
            [(u / (244 * nx), v / (244 * ny)) for u, v in ((2, 2), (242, 2), (242, 242), (2, 242))],
            dtype="f",
        ).ravel(),
    )
    o["instrument_stream"] = name
    o["assembly"] = "light"
    return p.attach(o, "Optical image / " + name)
