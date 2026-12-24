"""Append inspection-only prep furniture and additional cameras to a registered copy."""

from .bay import Bay
from .sidecare import lamp, rack_card, logbook, bench_trim
from .sideforce import tensile, dynamics
from .sidemeter import comparator, supply
from .sideoptics import collimation, microscope
from .sidetray import prepare


def install(scene, k):
    a = Bay(scene, k)
    lamp(a)
    rack_card(a)
    logbook(a)
    bench_trim(a)
    prepare(a)
    (collimation, microscope, comparator, supply, tensile, dynamics)[a.family](a)
    return a.collection
