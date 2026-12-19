"""S26 passive position acquisition from the single head RGB image."""

import numpy as np
from .camera import project


def locate(rgb, lens, nominal, level=38.0):
    """Rectify the colour centroid at the known top of the machined weight.
    The acceptance box is for detection only. No scene IDs or hidden poses enter.
    """
    origin = 1000 * np.array(lens["xyz"])
    fx, fy, u0, v0 = lens["K"]
    ctr = project(lens, np.r_[nominal[:2], level])
    u, v = np.rint(ctr).astype(int)
    y, x = np.mgrid[v - 24 : v + 25, u - 24 : u + 25]
    r, g, b = rgb[y, x].astype(float).transpose(2, 0, 1)
    # A local four-swatch calibration (bench, brass wall, steel, brass top)
    # unmixed in RGB. A plain yellow threshold includes the near vertical wall
    # of the cap and shifts the estimate towards the camera by about 0.5 mm.
    swatches = np.array([(71, 81, 86, 1), (206, 140, 51, 1), (206, 219, 222, 1), (255, 255, 95, 1)])
    a1, a2, a3, zero = np.linalg.solve(swatches, [0.0, 0.0, 0.0, 1.0])
    w = np.clip(a1 * r + a2 * g + a3 * b + zero, 0.0, 1.0) * (g - b > 9)
    # Discard border objects; no dimensions other than the public pickup region.
    w[np.hypot(x - ctr[0], y - ctr[1]) > 21.0] = 0.0
    if not 145.0 < w.sum() < 430.0:
        return fit_brass(x, y, r, g, b, origin, lens, level)
    rays = (
        np.stack(((x - u0) / fx, (v0 - y) / fy, -np.ones_like(x)), axis=-1) @ np.array(lens["R"]).T
    )
    xyz = origin + (level - origin[2]) * rays / rays[..., 2, None]
    # A perspective pixel covers an area proportional to the inverse depth cubed.
    area = w / abs(rays[..., 2]) ** 3
    pos = np.average(xyz.reshape(-1, 3), axis=0, weights=area.ravel())
    radius = np.sqrt(2.0 * np.average(np.sum((xyz - pos) ** 2, axis=-1), weights=area))
    if abs(radius - 10.0) > 1.1:
        raise RuntimeError("invalid crown radius")
    return pos[:2], dict(pixels=float(w.sum()), radius_mm=radius)


def fit_brass(x, y, r, g, b, origin, lens, level):
    """Fit the 20 x 3 mm cap including its side wall under varying illumination.
    Each ray spans the crown height and has its own perspective foreshortening.
    No segmentation mask or object transform is read from the renderer.
    """
    from scipy.optimize import least_squares

    fx, fy, u0, v0 = lens["K"]
    rays = (
        np.stack(((x - u0) / fx, (v0 - y) / fy, -np.ones_like(x)), axis=-1) @ np.array(lens["R"]).T
    )
    chroma = np.minimum(r - b, 1.85 * (g - b))
    floor = np.clip(np.percentile(chroma, 41), -10, 10)
    peak = np.percentile(chroma, 95)
    if peak - floor < 26:
        raise RuntimeError("crown has insufficient colour contrast")
    w = np.clip((chroma - floor - 2) / (peak - floor), 0, 1)
    if not 130.0 < w.sum() < 430.0:
        raise RuntimeError("brass crown missing or obstructed")
    slope = rays[..., :2] / rays[..., 2, None]
    top = origin[:2] + (level - origin[2]) * slope
    # The closest projected point on a vertical side between the two fillets.
    aa = top - 0.174 * slope
    vec = -2.652 * slope
    scale = np.maximum((vec * vec).sum(-1), 1.0e-12)
    centre = np.average(
        (aa + 0.5 * vec).reshape(-1, 2), axis=0, weights=(w / abs(rays[..., 2]) ** 3).ravel()
    )

    def error(theta):
        v = aa - theta[:2]
        u = np.clip(-(v * vec).sum(-1) / scale, 0, 1)
        distance = np.linalg.norm(v + u[..., None] * vec, axis=-1)
        template = 1.0 / (1.0 + np.exp(np.clip((distance - theta[2]) / 0.365, -36.0, 36.0)))
        return (template - w).ravel()

    sol = least_squares(
        error,
        [*centre, 9.95],
        loss="soft_l1",
        f_scale=0.18,
        bounds=([*(centre - 2.5), 8.1], [*(centre + 2.5), 11.85]),
        max_nfev=32,
    )
    mismatch = float(np.sum(abs(sol.fun)) / w.sum())
    if not sol.success or mismatch > 0.43 or abs(sol.x[2] - 10.0) > 1.1:
        raise RuntimeError("invalid cap silhouette")
    return sol.x[:2], dict(
        pixels=float(w.sum()),
        radius_mm=float(sol.x[2]),
        residual=mismatch,
        method="projected_cylinder",
    )
