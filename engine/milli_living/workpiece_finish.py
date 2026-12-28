"""Finish hypotheses for the reference captures, in part-local coordinates.

The photographs identify material families and relative finishes. The ranges
below are deliberately *not* treated as measured BRDFs, friction or stiffness.
Keep adjoining parts distinct even when they use similar base pigments.
"""

# (roughness bounds, texture pitch mm, relief microns, stretch, shader parameters).
# The existing substrate's colour and normal maps are retained.
F = {
    'paper': ((.64, .85), .26, 9., (1., 3.5, 1.), dict(Sheen_Weight=.09)),
    'board': ((.49, .68), .34, 14., (1., 2.4, 1.), dict(Sheen_Weight=.14)),
    'twist': ((.55, .84), .18, 13., (1., 1., 2.), dict(Sheen_Weight=.49)),
    'suede': ((.70, .87), .43, 24., (1., 1.4, 2.), dict(Sheen_Weight=.58)),
    'oxford': ((.59, .82), .26, 21., (1., 2.1, 1.), dict(Sheen_Weight=.36)),
    'coat': ((.24, .40), .47, 3., (1., 1., 1.), dict(Coat_Weight=.38, Coat_Roughness=.19)),
    'cast': ((.31, .49), .25, 4., (1., 1., 1.), dict(Coat_Weight=.07)),
    'rubber': ((.51, .68), .22, 5., (1.5, 1., 1.), dict(IOR=1.46, Metallic=.0)),
    'silicone': ((.41, .63), .14, 2., (1., 1., 1.), dict(IOR=1.42, Metallic=.0,
                  Subsurface_Weight=.11, Subsurface_Scale=.00018)),
    'ceramic': ((.146, .247), .59, 2., (1., 1., 1.), dict(Coat_Weight=.54, Coat_Roughness=.125)),
    'resin': ((.17, .28), .36, 1.1, (1., 1., 1.), dict(Coat_Weight=.46, Coat_Roughness=.13)),
    'machined': ((.17, .34), .082, 1.5, (1., 13., 1.), dict(Anisotropic=.44)),
    'chrome': ((.12, .24), .086, .8, (6., 1., 1.), dict(Anisotropic=.27, Metallic=.95)),
    'rolled': ((.22, .39), .095, 2.8, (17., 1., 1.), dict(Anisotropic=.54)),
    'oxidized': ((.29, .54), .25, 5., (1., 3., 1.), dict(Metallic=.78)),
    'blasted': ((.29, .42), .112, 1.8, (1., 1., 1.), dict(Metallic=.83)),
    'milled': ((.12, .28), .09, 1.3, (1., 10., 1.), dict(Metallic=.92, Anisotropic=.38)),
    'printed': ((.42, .59), .18, 14., (9., 9., 1.), dict(Metallic=0., Coat_Weight=.06)),
    'leather': ((.43, .64), .63, 28., (1., 1., 1.), dict(Sheen_Weight=.13)),
    'clay': ((.64, .86), .37, 27., (1., 1., 1.), dict(Sheen_Weight=.05)),
    'leaf': ((.25, .51), .48, 7., (1., 2.5, 1.), dict(Coat_Weight=.16, Coat_Roughness=.26)),
    'oiled': ((.34, .53), .54, 12., (1., 8., 1.), dict(Coat_Weight=.21, Coat_Roughness=.28)),
    'varnish': ((.23, .37), .47, 6., (9., 1., 1.), dict(Coat_Weight=.36, Coat_Roughness=.18)),
    'film': ((.14, .28), .34, 1.5, (5., 1., 1.), dict(Coat_Weight=.36, Coat_Roughness=.15)),
}

# Only optically observed parts. No branch on a target, insertion depth, pose or score.
PARTS = {
    "desk": {"paper": "paper", "pulp": "board", "cover": "leather", "bail": "chrome"},
    "bottle": {"bottle cap": "cast", "aqua ink": "film", "bottle PET": "resin"},
    "cabinet": {"milli/white_oak": "oiled", "milli/lock_metal": "machined", "Burnished brass": "rolled"},
    "chest": {"milli/walnut": "varnish", "Chamois lining": "suede", "milli/rim_steel": "milled"},
    "door_key": {"oiled oak": "oiled", "entry bronze": "oxidized", "entry key": "machined"},
    "ear_tip": {"ear white": "resin", "ear rubber": "silicone", "filter thread": "rolled"},
    "buds": {"china inner": "resin", "station": "cast", "rail": "machined", "soft": "silicone"},
    "jotter": {"milli/brushed": "rolled", "milli/carbon": "coat", "milli/refill_steel": "machined"},
    "laptop_power": {"r2 alloy": "blasted", "r2 rubber": "rubber", "r2 nickel": "chrome", "r2 ball": "resin"},
    "laptop_usbc": {"r2 alloy": "blasted", "pd ceramic": "cast", "pd cuff": "rubber", "r2 nickel": "rolled"},
    "photo": {"nappa": "leather", "rubber": "rubber", "anodized": "blasted", "nickel": "milled"},
    "laundry": {"ABS white": "resin", "plate": "rolled", "door": "cast", "lint": "twist"},
    "lockbox": {"box enamel": "printed", "box spring": "cast", "bow brass": "printed"},
    "mac-mag": {"milli/apple_alloy": "blasted", "milli/apple_cut": "milled", "milli/white_tpe": "rubber",
                "milli/woven": "twist", "milli/usb_gold": "machined"},
    "mac-usb": {"milli/apple_alloy": "blasted", "milli/white_abs": "resin", "milli/usb_steel": "rolled",
                "milli/woven": "twist", "milli/usb_tongue": "cast"},
    "p52": {"milli/tp_shell": "cast", "milli/black_tpe": "rubber", "milli/yellow_pbt": "cast",
            "milli/usb_steel": "rolled"},
    "x230": {"milli/tp_lid": "rubber", "milli/tp_shell": "cast", "milli/black_tpe": "rubber",
             "milli/brushed": "machined"},
    "pods": {"milli/porcelain": "resin", "milli/ear_silicone": "silicone", "milli/filter": "rolled"},
    "refill": {"pen resin": "printed", "pen ferrule": "cast", "pen tip": "machined", "pen tube": "film"},
    "remote": {"remote body": "cast", "remote pad": "rubber", "aa cream": "film", "aa nickel": "chrome"},
    "shirt": {"Oxford cotton": "oxford", "Oxford reverse": "oxford", "Cotton button thread": "twist",
              "Pearlescent button": "resin"},
    "stapler": {"bordeaux": "coat", "wire steel": "rolled", "milled steel": "machined"},
    "yellow_leaf": {"pot fired clay": "clay", "vine": "leaf", "sheath": "leaf"},
    "zip_bag": {"zip film": "film", "zip weld": "cast", "zip teal": "resin", "zip mineral": "resin"},
    "wardrobe": {"bronze": "oxidized", "hem": "oxford", "topstitch": "twist", "brass": "machined"},
}


def finishes(category):
    from artkit import ROOTS, MATS
    from realism import _finish, _set

    parts = PARTS[category].copy()
    if category == 'cabinet' and 'journal' in ROOTS:
        parts.update({'Copper glaze': 'ceramic', 'Rice glaze': 'ceramic', 'milli/page_stock': 'paper'})
    if category == 'chest' and 'bangle' in ROOTS:
        parts.update({'milli/silver_band': 'chrome', 'milli/warm_trim': 'machined'})
    if category == 'jotter' and 'spent' in ROOTS:
        parts['milli/spring_steel'] = 'chrome'
    if category == 'refill' and 'spent' in ROOTS:
        parts['pen ball'] = 'chrome'
    if category == 'yellow_leaf':
        parts.update({k: 'leaf' for k in MATS if k.startswith('pothos ') and k[7:].isdecimal()})
    for key, kind in parts.items():
        rough, period, height, stretch, parameters = F[kind]
        _set(key, **parameters)
        _finish(key, rough, period, height, brush=stretch)
