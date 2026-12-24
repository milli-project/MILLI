"""Mechanical assemblies beyond the initial four. Registry entries are code, not scorecard IDs."""

from pathlib import Path
import json

DESIGN = {
    f"S{x['id']:02d}": x
    for x in json.loads((Path(__file__).resolve().parents[2] / "tasks.json").read_text())
}
MODULES = {
    "S02": "carriers",
    "S03": "post",
    "S04": "polarizer",
    "S06": "rail",
    "S07": "turret",
    "S08": "reticle",
    "S09": "centering",
    "S10": "kohler",
    "S12": "micrometer",
    "S13": "thickness",
    "S14": "coating",
    "S15": "height",
    "S16": "multimeter",
    "S17": "hook",
    "S18": "kelvin",
    "S19": "bridge",
    "S20": "compensation",
    "S21": "bending",
    "S22": "tensile",
    "S23": "scanner",
    "S24": "incline",
    "S25": "spring",
    "S27": "riders",
    "S28": "pendulum",
    "S29": "rotor",
    "S30": "level",
}


def hardware(k):
    if DESIGN[k]["arms"] == 2:
        return "dual_piper"
    return "piper" if k in {"S14", "S19", "S21", "S23", "S24", "S25", "S30"} else "panda"


def registered():
    return {
        k: ("expanded." + m, "Instrument")
        for k, m in MODULES.items()
        if Path(__file__).with_name(m + ".py").is_file()
    }
