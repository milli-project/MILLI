"""Body-fixed actuator trim, in mm. Optical parts only, independent of lift angle."""
from math import atan

import numpy as np


def roof(solid, x, half_span):
    """Height and Y rotation on the upper face of an exported convex XZ prism."""
    matrix = np.asarray(solid["coord"])
    vertices = np.asarray(solid["v"]) @ matrix[:3, :3].T + matrix[:3, 3]
    # The diagonal of a strip must not cross a chamfer or the hood seam.
    candidates = []
    for a in vertices:
        for b in vertices:
            if not a[0] < x - half_span < x + half_span < b[0]:
                continue
            slope = (b[2] - a[2]) / (b[0] - a[0])
            if np.max(vertices[:, 2] - a[2] - (vertices[:, 0] - a[0]) * slope) < 1.e-5:
                candidates.append((a[2] + slope * (x - a[0]), -atan(slope)))
    if not candidates:
        raise ValueError(f"FFC strip has no supporting face at {x} mm")
    return max(candidates)


def trim(solids):
    """Yield name, centre, size, bevel and pitch for each attached moulding."""
    parts = {s["n"]: s for s in solids if s["part"] == "lever"}
    # Centre the ribs on the actual plastic surface. Half the thickness
    # embeds in the host, the other half forms the shallow raised grip.
    z, pitch = roof(parts["top"], -1.19, .37)
    for i in range(12):
        yield "Mould rib", (-1.19, .5*i-2.75, z), (.72, .146, .036), .013, pitch
    for x in (-2.80, -2.593, -2.418, -2.243):
        z, pitch = roof(parts["handle"], x, .04)
        # Keep the central pressing surface at the actual contact height.
        # Full-width cosmetic bars previously passed through the closing tool.
        for side in (-1., 1.):
            yield "Thumb surface", (x, side*2.99, z), (.068, .40, .031), .011, pitch
    # Keep the bridges in the side cheeks. The journal is a Y-axis capsule.
    # Extend into the solid shank at both ends rather than touching at a point.
    for i in range(2):
        cheek, pin = parts[f"rib{i}"], parts[f"journal{i}"]
        cx = cheek["coord"][0][3] + cheek["half"][0]
        px, py, pz = (row[3] for row in pin["coord"][:3])
        left, right = cx - .085, px - .5 * pin["half"][0]
        if right <= left:
            raise ValueError("FFC pivot support geometry is inconsistent")
        yield "Journal web", ((left+right)/2, py, pz), (right-left, .44, .19), .025, 0.
        # Join the cheek across the small clearance between collision primitives.
        yield "Cheek web", (-2.02, (-1 if i == 0 else 1)*3.30, .0), (.55, .16, .38), .02, 0.
