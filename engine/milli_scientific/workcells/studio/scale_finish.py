"""S26 optional polymer finishes based on Hubbard & Pearce (2020), figure 7.

Colour and texture are visual hypotheses. No change to the original load
surface, screw recess, target locations, segment geometry or measurement.
"""
from .atelier import mat
from .finishing import relief, soften


def turned_weight(rig):
    """Machine two non-gripping lands of the moving test weight in local space."""
    from .component_finish import machine_in_place
    from .component_specs import Part

    # Shallow visual tool relief at the shoulders. Leave the underside, grip
    # flats, texture strips, contact model and load cell exactly as registered.
    # Keep the original metrology target on the crown in v4. Retain the
    # grooved v3 crown only for replay of the optical sensitivity experiment.
    upper = ("crown", "brass", 0.42) if rig.ep["visual_profile"] == "s26-print-v3" else ("neck", "steel", 0.42)
    for section, metal, z in (("shoulder", "chrome", -0.39), upper):
        name = f"weight/{section}/visible"
        owner = rig.byname[name]
        info = rig.catalog[str(rig.ids[rig.nodes[name][0]])]
        if info["material"] != metal:
            raise ValueError(f"Unexpected material for {name}")
        cut = owner.data.materials[0].copy()
        cut.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = .36
        machine_in_place(owner, info, Part(name, metal, "turn", (z,)), cut)


def printed_scale(profile):
    # Object-space relief follows the tray while it deflects. Studio units are
    # centimetres. The bump graph does not displace the contact mesh.
    first = profile == "s26-print-v1"
    tray = mat("Printed yellow pan", "F4BB18" if first else "ECAA04", 0.0, 0.53, 35)
    housing = mat("Grey printed cover", "85858B" if first else "626268", 0.0, 0.39, 27)
    base = mat("Black printed case", "17191C", 0.0, 0.32, 33)
    for material, radius in ((tray, 0.016), (housing, 0.026), (base, 0.023)):
        relief(material, 3.2, 0.003, 0.076, (0.09, 0.09, 14.0))
        soften(material, radius)
    if not first:
        # Keep the LCD readable under the task lights and reduce veiling
        # highlights on the tray. No emissive paint or camera-space overlay.
        bs = tray.node_tree.nodes["Principled BSDF"]
        bs.inputs["Specular IOR Level"].default_value = 0.24
        relief(housing, 1.7, 0.002, 0.085, (8.0, 0.34, 0.82))
    return {
        "bed/visual": tray,
        "Top/visual": housing,
        "Base/visual": base,
        "display/window": mat("Green LCD polarizer", "6A9661" if first else "46783F",
                              0.0, 0.28, 0, 0.14 if first else 0.0),
    }
