"""Fixed work surfaces for the final reference pass only (dimensions in mm).

Do not dress the support with props lacking a collision mesh. Refinish the
existing top, including split panels around the mast. Keep its exact height,
outline, edge roll and attachment to the legs. Back shelves, walls, furniture
and movable components must keep their own finishes even if also made of oak.
"""

# Work area, texture, linear tint, roughness, tile side, relief, grain aspect.
SURFACES = {
    "desk": ("plywood", (1.05, .92, .81), .44, 895, .022, 1.1),
    "stapler": ("wood_table_001", (.73, .60, .50), .49, 1340, .036, .86),
    "wardrobe": ("plywood", (.82, .81, .75), .47, 1170, .022, 1.2),
    "photo": ("leather_white", (.47, .32, .21), .55, 347, .065, 1.),
    "buds": ("wood_table_001", (.91, .68, .50), .38, 1220, .033, .97),
    "pods": ("plywood", (.63, .55, .45), .48, 1280, .031, 1.09),
    "cabinet": ("wood_table_001", (.68, .52, .38), .53, 1660, .052, 1.21),
    "chest": ("plywood", (1., .95, .88), .46, 1120, .028, .84),
    "shirt": ("plywood", (1.09, 1.08, 1.04), .51, 891, .033, 1.04),
    "ear_tip": ("wood_table_001", (.66, .54, .49), .40, 1520, .031, .95),
    "remote": ("wood_table_001", (.88, .73, .62), .46, 1230, .037, 1.16),
    "lockbox": ("plywood", (.86, .74, .66), .52, 935, .042, 1.21),
    "refill": ("plywood", (1.08, 1.04, .95), .48, 1200, .031, .89),
    "jotter": ("wood_table_001", (.85, .66, .50), .43, 1020, .027, .96),
    "laptop_usbc": ("plywood", (.84, .80, .72), .50, 910, .026, 1.05),
    "laptop_power": ("plywood", (1.04, .99, .85), .46, 1170, .031, .96),
    "mac-mag": ("wood_table_001", (.78, .64, .53), .41, 1420, .029, 1.03),
    "mac-usb": ("wood_table_001", (.78, .64, .53), .41, 1420, .029, 1.03),
    "p52": ("plywood", (.95, .88, .72), .44, 1060, .022, .93),
    "x230": ("wood_table_001", (.86, .72, .63), .49, 1190, .034, 1.06),
}


def worktop(category):
    from artkit import SCENE, MATS, paint

    if category in SURFACES:
        texture, tint, rough, scale, relief, ratio = SURFACES[category]
        finish = paint("Work surface", tint, rough, grain=relief, scale=scale,
                       texture=texture, stretch=(1., ratio, 1.))
        old = ("oat",) if category == "photo" else ("ash", "maple", "smoke wood", "oak")
    elif category == "laundry":
        old = ("quarry",)
        finish = paint("Honed worktop", "b1aeaa", .51, grain=.024, scale=1.19)
    elif category in ("bottle", "zip_bag", "door_key", "yellow_leaf"):
        # A polished countertop, satin indoor tile and matte exterior tile
        # retain the existing spatially coherent mineral textures.
        old = ("balcony/stone",)
        finish = MATS[old[0]].copy()
        shader = finish.node_tree.nodes.get("Principled BSDF")
        weight, rough = {
            "bottle": (.39, .17), "zip_bag": (.23, .28),
            "door_key": (.18, .32), "yellow_leaf": (.05, .54),
        }[category]
        shader.inputs["Coat Weight"].default_value = weight
        shader.inputs["Coat Roughness"].default_value = rough
    else:
        raise ValueError(f"Missing reference worktop for {category}")
    candidates = [MATS[k] for k in old if k in MATS]
    for obj in SCENE.objects:
        if obj.parent and not obj.parent.name.startswith("Station panel"):
            continue
        if obj.active_material in candidates and -.02 <= obj.location.z < 0:
            obj.active_material = finish


def structure(cfg):
    """Close measured support gaps below the existing working surfaces."""
    from artkit import SCENE, MATS, slab
    c = cfg["category"]
    if c in ("door_key", "yellow_leaf", "laundry"):
        return
    floor = -732.5
    if "product" not in cfg and "objects" not in cfg["layout"]:
        # Original studios end at two walls. Anchor the desk to a floor,
        # retaining the 2.8 mm mat recess in the camera kit.
        bottom = -34.8 if c == "photo" else -32.
        slab(None, "room", (-630, 55, floor-20.), (2904, 1874, 40))
        for x in (-104., 744.):
            for y in (-691., 691.):
                slab(None, "ash", (x, y, (floor+bottom)/2), (61, 61, bottom-floor), 4., 1.)
        for y in (-691., 691.):
            slab(None, "ash", (320., y, bottom-34.), (787., 23., 68.), 1., 1.)
        return
    lounge = c in ("ear_tip", "remote")
    bottom = -34. if lounge or c in ("bottle", "zip_bag") else -32.
    # Original legs ended 11 mm above the floor and protruded 11.5 mm into
    # the top on the 32 mm desks. In the lounge move the rug to the floor.
    for obj in SCENE.objects:
        if obj.parent:
            continue
        if obj.active_material == MATS["oak"] and abs(obj.location.z+.371) < 1e-6:
            foot = floor + (17. if lounge else 0.)
            obj.location.z = (foot+bottom)*.0005
            obj.scale.z *= (bottom-foot)/701.
        elif lounge and obj.active_material == MATS["rug"]:
            obj.location.z = (floor+8.5)*.001
        elif lounge and obj.active_material == MATS["linen sofa"]:
            # Rest the seat on 76 mm feet fixed to the sofa base.
            obj.location.z -= .302
    if lounge:
        for x in (1160., 1770.):
            for y in (-931., 931.):
                slab(None, "oak", (x, y, -677.5), (62., 62., 76.), 8., 1.2)
        for obj in SCENE.objects:
            if not obj.parent and obj.active_material in (MATS["linen seam"], MATS["oat"], MATS["den"]):
                obj.location.z -= .302
