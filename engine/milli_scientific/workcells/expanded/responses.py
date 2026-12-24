"""Idealized, uncalibrated bench readouts. Mechanics and acceptance stay independent."""

import math


def film(row, steel_top_mm):
    """Apparent axial lift-off relative to the bare substrate. Reject partial seating."""
    valid = (
        row["count"] == 4
        and row["angle"] <= 2.0
        and row["axis_deg"] <= 2.0
        and min(row["foil_N"], row["steel_N"]) <= 1e-6
    )
    if not valid:
        return None
    gap = max(0.0, row["pz"] - steel_top_mm)
    return round(1000.0 * gap / math.cos(math.radians(row["angle"])), 1)


def constriction(force, reference_ohm):
    """A simulation convention for clean contacts. Positive force in newtons."""
    return reference_ohm * math.sqrt(0.30 / force)


def two_wire(row):
    """Fixed 3.8 milliohm coupon and leads plus two load-dependent junctions."""
    forces = [row["correct0"], row["correct1"]]
    if min(forces) <= 0.06:
        return dict(beep=False, resistance_ohm=None)
    value = 0.0038 + sum(constriction(f, 0.0001) for f in forces)
    # The four-place RGB panel rounds ohms to three decimal places.
    return dict(beep=True, resistance_ohm=round(value, 7))


def four_wire(row, tags, insulator):
    """Two source and two sense lands. Order is high source/sense then low source/sense."""
    paths = [
        bool(row[t] > 0.025 and row[t + "/fault"] <= 0.005 and t != insulator)
        for t in tags
    ]
    if not all(paths):
        return dict(paths=paths, resistance_mohm=None, source_mv=None, sense_mv=None)
    contacts = [constriction(row[t], 0.005) for t in tags]
    source = contacts[0] + contacts[2]
    sense = contacts[1] + contacts[3]
    drive_a, shunt, input_ohm = 0.1, 0.010, 1e6
    v_ab = drive_a / (1.0 / shunt + 1.0 / (input_ohm + sense))
    v_meter = v_ab * input_ohm / (input_ohm + sense)
    return dict(
        paths=paths,
        resistance_mohm=round(1000.0 * v_meter / drive_a, 6),
        source_mv=round(1000.0 * (v_ab + drive_a * source), 6),
        sense_mv=round(1000.0 * v_meter, 6),
    )


def scan(row, centers, radius, defect_index, contrast):
    """Dimensionless spatial response of a simulated differential probe."""
    if min(row["left"], row["right"]) <= 0.03:
        return dict(signal_valid=False, in_phase=None, quadrature=None)
    x = (row["lx"] + row["rx"]) / 2.0
    height = max(0.0, row["lz"]) + max(0.0, row["rz"])
    coupling = (
        math.exp(-height / radius - 0.5 * (x / radius) ** 2)
        * math.cos(math.radians(row["tilt"])) ** 2
    )
    reference = quadrature = 0.0
    for index, center in enumerate(centers):
        dy = (row["y"] - center) / radius
        envelope = math.exp(-0.5 * dy * dy)
        anomaly = contrast if index == defect_index else 0.0
        reference += (1.0 - anomaly) * envelope
        quadrature += anomaly * dy * envelope
    return dict(
        signal_valid=True,
        in_phase=round(coupling * reference, 7),
        quadrature=round(coupling * quadrature, 7),
    )
