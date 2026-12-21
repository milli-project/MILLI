"""Opt-in fit experiments on seeded Industrial layouts. No changes to scoring."""
from dataclasses import dataclass

LEVELS = ("easy", "nominal", "hard")


@dataclass(frozen=True)
class Fit:
    name: str
    easy: str
    hard: str

    def variant(self, level):
        return {"easy": self.easy, "nominal": "nominal", "hard": self.hard}[level]


GUIDE = Fit("m3_guide", "bore_150", "bore_030")
SOCKET = Fit("m3_socket", "socket_262", "socket_253")
BEARING = Fit("bearing_journal", "easy", "tight")
LENS = Fit("lens_pilot", "wide", "close")
RIBBON = Fit("ffc_guide", "wide_guide", "tight_guide")
EDGE = Fit("m2_key", "relaxed_key", "snug_key")
RAIL = Fit("din_latch", "soft", "hard")
TERMINAL = Fit("terminal_collar", "wide", "tight")
SEAL = Fit("seal_groove", "wide", "narrow")
WIRE = Fit("wire_clip", "light_press", "narrow")
SLIDE = Fit("slide_gripper", "wide_cradle", "tight_cradle")
GAUGE = Fit("gauge_pin", "broad", "tight")

FITS = {
    4: GUIDE, 5: GUIDE, 6: SOCKET, 8: GUIDE,
    10: RIBBON, 11: EDGE, 12: RAIL, 13: TERMINAL, 14: TERMINAL,
    15: BEARING, 16: BEARING, 17: BEARING, 18: SEAL, 21: LENS, 22: LENS,
    23: WIRE, 24: WIRE, 25: WIRE, 26: SLIDE, 27: SLIDE, 28: SLIDE, 29: SLIDE,
    30: GAUGE, 32: GAUGE, 33: GAUGE,
}


def variant(number, level):
    if level not in LEVELS:
        raise ValueError(f"expected difficulty in {LEVELS}")
    if level == "nominal":
        return "nominal"
    if number not in FITS:
        raise ValueError(f"task {number} has no fit variants, supported tasks: {tuple(FITS)}")
    return FITS[number].variant(level)


def describe(number, level, env):
    """Record design dimensions on the evaluator side, in millimetres and micrometres."""
    fit = FITS[number]
    if env.variant != fit.variant(level):
        raise RuntimeError("unexpected physical variant")
    meta = dict(version="industrial-fit/1", level=level, fit=fit.name, variant=env.variant)
    if fit == GUIDE:
        from fastener.guide import ALLOW
        gap = ALLOW[env.variant]
        dims = dict(guide_diameter_mm=round(3 + 2 * gap / 1000, 3), pitch_mm=0.5)
    elif fit == SOCKET:
        from fastener.guide import SOCKET_MM
        af = SOCKET_MM[env.variant]
        gap = (af - 2.50) * 500
        dims = dict(socket_af_mm=af, key_af_mm=2.50, guide_diameter_mm=3.14)
    elif fit == BEARING:
        c = env.c
        gap = (c.radius_b - c.shaft) * 1000
        dims = dict(bore_diameter_mm=2 * c.radius_b, shaft_diameter_mm=2 * c.shaft)
    elif fit == LENS:
        c = env.c
        gap = c.pilot * 1000
        dims = dict(lens_diameter_mm=2 * c.radius, housing_diameter_mm=2 * c.housing)
    elif fit == RAIL:
        # Damping scales with sqrt(k) to keep the damping ratio fixed.
        return dict(meta, spring_N_per_mm=env.c.rate)
    elif fit == WIRE:
        c = env.c
        # Both lips must yield. A negative free clearance is intentional here.
        return dict(meta, throat_mm=c.throat, cable_diameter_mm=c.diameter,
                    interference_per_side_um=round(500 * (c.diameter - c.throat), 6))
    else:
        c = env.c
        if fit == RIBBON:
            dims = dict(throat_mm=c.throat, ribbon_width_mm=c.width)
        elif fit == EDGE:
            dims = dict(keyway_mm=c.opening, peg_mm=c.peg_w)
        elif fit == TERMINAL:
            dims = dict(inlet_mm=c.socket, jacket_mm=c.jacket)
        elif fit == SEAL:
            dims = dict(groove_width_mm=c.width, cross_section_mm=c.diameter)
        elif fit == SLIDE:
            dims = dict(tunnel_mm=c.tunnel, glass_thickness_mm=c.thick)
        elif fit == GAUGE:
            dims = dict(bore_mm=c.bore, pin_mm=c.diameter)
        else:
            raise ValueError(f"missing fit measurement for {fit.name}")
        opening, part = dims.values()
        gap = (opening - part) * 500
    if gap <= 0:
        raise ValueError(f"invalid clearance for {fit.name}")
    return dict(meta, clearance_per_side_um=round(gap, 6), **dims)
