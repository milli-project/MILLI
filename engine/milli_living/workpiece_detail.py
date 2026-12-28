"""Part-frame detailing for Everyday reference captures, millimetres.

Follow the solved rigid frames, including the separate spring, latch, tip
and insert bodies. Fine tooling marks are visual only. Never reshape the
active bore, helix, keyway or mating land to make an operation easier.
"""
from math import pi

from artkit import ROOTS, bead, paint, slab, tube, wire

AX = (0., 90., 0.)


def _annulus(body, material, at, r0, r1, thickness=.022):
    tube(ROOTS[body], material, (at, 0, 0), r0, r1, thickness, .004, AX, n=64)


def _turn(body, material, at, radius, depth):
    bead(ROOTS[body], material, (at, 0, 0), radius, depth, AX, n=72)


def _furniture(category):
    # Concentric tool tracks on the rim outside the key entry ramp. The
    # two cylinder mouths differ by 1.1 mm in OD. Do not span the key slot.
    cabinet = category == "cabinet"
    r = 5.05 if cabinet else 5.62
    for delta in (-.23, -.09, .11, .24):
        _annulus("rotor", "milli/lock_metal", 0., r + delta, r + delta + .032)
    if "journal" in ROOTS:
        # Continue the eight page signatures around the fore-edge, clear
        # of the cloth covers and of the loose bookmark.
        for i in range(1, 7):
            z = 18.1*(i/7. - .5)
            slab(ROOTS["journal"], "milli/paper_fibre", (75.4, 0., z), (.049, 206., .12), .01)
    if "bangle" in ROOTS:
        # A brushed strip between polished edge bands of the free bracelet.
        tube(ROOTS["bangle"], "milli/brushed", (0, 0, 0), 33.16, 33.216, .67, .009)


def _pen(category):
    if category == "jotter":
        # Rolled seam near the lobe insert. The ink and the return spring
        # remain where the mechanical model puts them.
        for root in ("cartridge", "spent"):
            if root in ROOTS:
                for x in (84.88, 85.49):
                    _turn(root, "milli/nickel", x, 2.885, .035)
        for x in (48.91, 49.1):
            _turn("button_half", "milli/brushed", x, 4.066, .022)
        return
    for root in ("cartridge", "spent"):
        if root in ROOTS:
            # Drawn brass swage at ballpoint. Keep moving ferrules free.
            for x in (66.04, 66.29, 68.51):
                _turn(root, "pen tip", x, 1.137, .028)
            _turn(root, "pen ferrule", 64.64, 1.976, .039)


def _lead(category):
    if category == "laptop_power":
        # The mould split follows the actual DC barrel grip taper. Draw
        # both parting lines, stopping at the connector's insulated heel.
        for s in (-1, 1):
            wire(ROOTS["lead"], "r2 rubber",
                 [(-9.98, s*4.981, 0), (-.35, s*4.02, 0)], .041, soft=False)
        _turn("lead", "r2 nickel", 8.65, 2.739, .014)
    elif category == "laptop_usbc":
        # Cuff compression bead at the interface to the cable jacket.
        for x in (-20.16, -22.95):
            _turn("lead", "pd cuff", x, 2.875, .046)
    elif category in ("mac-mag", "mac-usb"):
        # TPE termination ferrule before the braid. Use the radius local
        # to the tight end of each strain-relief taper.
        if category == "mac-mag":
            _turn("plug", "milli/white_tpe", -31.69, 1.94, .042)
            for s in (-1, 1):
                bead(ROOTS["plug"], "milli/apple_cut", (-8.7, 0, s*2.73), .755, .021)
        else:
            _turn("plug", "milli/white_tpe", -33.51, 1.92, .036)
            _turn("plug", "milli/white_tpe", -24.96, 2.107, .047)
    elif category == "p52":
        # Two shallow pressed crimp rims on the broad faces of the Slim Tip.
        for s in (-1, 1):
            ring = bead(ROOTS["plug"], "milli/tungsten", (-6.71, 0., s*2.253), .685, .018)
            ring.scale.y = 1.38
    elif category == "x230":
        # Machined annular edge just behind the yellow insulator.
        _annulus("plug", "milli/brushed", -.78, 3.906, 3.938, .014)
        _turn("plug", "milli/usb_steel", -10.09, 3.937, .021)


def _lockbox():
    # The reference chest is a printed kit. Keep the scanned STL, remove
    # the photographic plywood overlay and model fused layers in build Z.
    from artkit import MATS
    for key, colour in (("box enamel", "ab6139"), ("box straps", "47382e"),
                        ("bow brass", "bb894a"), ("box spring", "342d29")):
        original = MATS[key]
        mat = paint("FDM " + key, colour, .46, grain=.003, scale=.22)
        nt = mat.node_tree
        uv = nt.nodes.new("ShaderNodeTexCoord")
        wave = nt.nodes.new("ShaderNodeTexWave")
        wave.bands_direction = "Z"
        # Cycles Bands uses sin(20 * scale * z). Assume a 0.20 mm layer.
        wave.inputs["Scale"].default_value = 2*pi/(20*.0002)
        nt.links.new(uv.outputs["Object"], wave.inputs["Vector"])
        bump = nt.nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value = .44
        bump.inputs["Distance"].default_value = .000019
        nt.links.new(wave.outputs[0], bump.inputs["Height"])
        nt.links.new(bump.outputs[0], nt.nodes["Principled BSDF"].inputs["Normal"])
        original.user_remap(mat)


def _buds(category):
    if category == "ear_tip":
        # The separate skirt links are below 1.98 mm. Keep the mould
        # witness above these surfaces, at the constant-radius shoulder.
        bead(ROOTS["sleeve"], "ear rubber", (0., 0., 4.33), 4.702, .024)
    elif category == "buds":
        # Mark the two ends of each rotating hinge barrel, not the case.
        for side in (-1, 1):
            for y in (8.62, 12.44):
                bead(ROOTS["lid"], "case seam", (0., side*y, 0.), 1.217, .027, (90., 0., 0.))
    elif category == "pods":
        # A compressed oval edge, matching the acoustic filter's aspect.
        ring = bead(ROOTS["tip"], "milli/ear_collar", (.658, 0, 0), 2.856, .039, AX)
        ring.scale.x = 2.31/2.85


def _panes():
    # The legacy Sky rectangle cuts across the 32 mm window bars. Put the
    # emitters outside the four openings in rooms_art.daylight, normal to
    # the window. Retain total lamp power. The sun and HDR stay in place.
    from artkit import SCENE
    from interior import area
    sky = SCENE.objects.get("Sky")
    if sky is None:
        return  # Balcony and original six studios have different apertures.
    side = 1 if sky.location.y > 0 else -1
    sky.hide_render = True
    for x, share in ((332.5, .66), (683.5, .34)):
        for z, fraction in ((271., .32), (877.5, .68)):
            area("Daylight pane", (x, 873.*side, z), (x, 0., z),
                 sky.data.energy * share * fraction, 309., 530. if z < 557. else 594.,
                 tuple(sky.data.color))


def details(cfg):
    from workpiece_context import worktop, structure
    worktop(cfg["category"])
    structure(cfg)
    c = cfg["category"]
    if c != "yellow_leaf" and ("product" in cfg or "objects" in cfg["layout"]):
        _panes()
    if c in ("cabinet", "chest"):
        _furniture(c)
    elif c in ("jotter", "refill"):
        _pen(c)
    elif c in ("laptop_power", "laptop_usbc", "mac-mag", "mac-usb", "p52", "x230"):
        _lead(c)
    elif c in ("buds", "pods", "ear_tip"):
        _buds(c)
    elif c == "desk":
        # The die-punched stock has an uncoated cut edge. Follow the
        # registered 44-sided holes. Never reduce their inner radius.
        layout = cfg["layout"]
        r = layout["bore"]
        for x in layout["centers"]:
            tube(ROOTS["punched"], "pulp", (x, 0, 0), r, r+.103, .807,
                 n=layout["bore_sides"])
    elif c == "bottle":
        # Circular die witness on the cap roof, inside the outer rim.
        for r in (1.17, 11.98, 12.21):
            bead(ROOTS["cap"], "bottle cap", (0., 0., 1.986), r, .048, n=96)
    elif c == "door_key":
        from cabinet_drawing import BOW, BOW_HOLE, THICK
        # Rolled brightwork close to the punched bow, away from the teeth.
        for s in (-1, 1):
            bead(ROOTS["key"], "entry bronze", (0., BOW, s*THICK/2), BOW_HOLE+.39, .038)
    elif c == "photo":
        # The front retaining ring has circular tool tracks, not straight
        # brushing. Keep the glass and the index witness uncovered.
        for r in (23.14, 23.29, 26.69):
            bead(ROOTS["lens"], "anodized", (0., 0., 44.98), r, .036, n=160)
    elif c == "lockbox":
        _lockbox()
    elif c == "remote":
        for root in ("aa1", "aa2"):
            # Heat-shrink label lap with fine crimp lines at the ends.
            for x, material in ((-24.36, "aa ink"), (23.08, "aa amber")):
                _turn(root, material, x, 7.135, .047)
            wire(ROOTS[root], "aa ink", [(-24., 7.14, 0), (14.58, 7.14, 0)], .035, soft=False)
    elif c == "shirt":
        # The four holes occupy the central 3 mm. Add a spun pearlescent
        # rim with no change to the physical disc diameter or sew-through.
        for root in ROOTS.values():
            for obj in root.children:
                if obj.name.startswith("Sewn button"):
                    for r in (4.54, 4.98):
                        bead(obj, "Pearlescent button", (0, 0, .982), r, .081, n=72)
    elif c == "stapler":
        # Bond the 56 wire crowns with two very thin adhesive tracks.
        paint("Staple adhesive", "c59450", .35, glass=.49)
        for x in (-3.82, 3.82):
            slab(ROOTS["staples"], "Staple adhesive", (x, 0, 6.419),
                 (.38, 33.43, .037), .075, .008)
    elif c == "yellow_leaf":
        from plant_pot import outer
        # Clay throwing rings above the flutes and below the rolled lip.
        for h in (103.4, 104.2, 114.38):
            bead(ROOTS["sapling/soil"], "pot fired clay", (0., 0., h),
                 outer(h)-.044, .097, n=192)
    elif c == "zip_bag":
        # The seam is part of the moving sheet; _sheet updates the same
        # station weights as the outer skin when the bag flexes.
        import numpy as np
        from zip_art import _sheet, LENGTH, WIDTH
        for side in (-1, 1):
            x = side*(WIDTH/2.-1.39)
            for offset in (-.64, .64):
                _sheet(ROOTS["pouch"], "zip weld", x+offset+np.linspace(-.095, .095, 3),
                       np.linspace(-LENGTH/2, LENGTH/2, 229), .055)
    elif c == "wardrobe":
        # A stamped border on the moving brass pull. Both piercings remain
        # unobstructed throughout the swing.
        for x in (-3.36, 3.36):
            wire(ROOTS["pendant"], "aged", [(x, 2.3, .956), (x, 24., .956)], .046, soft=False)
    elif c != "laundry":
        raise ValueError(f"No detailed reference for {c}")
