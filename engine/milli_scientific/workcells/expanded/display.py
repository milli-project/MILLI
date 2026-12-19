"""Physical horizontal seven-segment panel and its calibrated onboard RGB decoder."""

import numpy as np
from .platform import box, body, EX, EY, EZ, I
from ..camera import project

# a b c d e f g
DIGITS = ("abcdef", "bc", "abged", "abgcd", "fgbc", "afgcd", "afgecd", "abc", "abcdefg", "abcdfg")
SEGS = dict(
    a=(10.0, 0.0),
    b=(5.0, -5.8),
    c=(-5.0, -5.8),
    d=(-10.0, 0.0),
    e=(-5.0, 5.8),
    f=(5.0, 5.8),
    g=(0.0, 0.0),
)


def names(code, tag="meter"):
    return {
        f"segment/{tag}/{i}{s}" for i, k in enumerate(code) if k.isdigit() for s in DIGITS[int(k)]
    }


def centers(count, dec, step=18.0):
    u = np.arange(count, dtype=float) * step
    if dec:
        u[dec:] += 3.6
    return 0.5 * (u[-1] + u[0]) - u


def hardware(w, p, count, dec, *, tag="meter", scale=1.0, Q=I):
    t = body(w, "display/" + tag, p, Q)
    width = (count * 18 + 8) * scale
    box(t, tag + "/case", [0, 0, -11.5], [53 * scale, width + 14, 20], "abs")
    box(t, tag + "/window", [0, 0, -0.855], [30 * scale, width, 1.25], "lcd")
    for i, y in enumerate(centers(count, dec)):
        for ch, (dx, dy) in SEGS.items():
            dims = [2.9, 10.5] if ch in "adg" else [8.3, 2.9]
            box(
                t,
                f"segment/{tag}/{i}{ch}",
                np.array([dx, y + dy, 0.0]) * scale,
                [dims[0] * scale, dims[1] * scale, 0.22],
                "ink",
                mask=0,
            )
        if i + 1 == dec:
            box(
                t,
                tag + "/decimal",
                np.array([-10, y - 10.47, 0]) * scale,
                [3.0 * scale, 3.0 * scale, 0.22],
                "ink",
                mask=0,
            )


def decode(rgb, lens, p, count, dec, scale=1.0, Q=I):
    import cv2

    coords = []
    for y in centers(count, dec):
        for s, (dx, dy) in SEGS.items():
            axis = np.array([0.0, 1.0, 0.0]) if s in "adg" else np.array([1.0, 0.0, 0.0])
            for z in (-2, -1, 0, 1, 2):
                coords.append(p + scale * Q @ (np.array([dx, dy + y, 0.0]) + z * axis))
    pixels = project(lens, np.asarray(coords)).astype("float32")
    if np.any(pixels.min(0) < 2.0) or np.any(pixels.max(0) > [637.0, 477.0]):
        raise ValueError("outside sensor")
    sampled = cv2.remap(rgb, pixels.reshape(-1, 1, 2), None, cv2.INTER_LINEAR)
    values = sampled.astype(float).mean(axis=2).reshape(count, 7, 5).mean(axis=2)
    # The top and bottom outer corners are always beyond the liquid crystal bars.
    off = np.percentile(values, 91)
    on = np.percentile(values, 10)
    if off - on < 23.0:
        raise ValueError(("panel not illuminated", values.round(0).tolist()))
    threshold = (off + on) / 2.0
    bits = values < threshold
    patterns = np.array([[q in c for q in "abcdefg"] for c in DIGITS])
    match = (bits[:, None, :] == patterns[None, :, :]).all(2)
    if (match.sum(1) != 1).any():
        raise ValueError(("unreadable display", threshold, values.round(1).tolist()))
    code = "".join(str(t) for t in np.argmax(match, axis=1))
    return code, dict(contrast=float(off - on), confidence=float(abs(values - threshold).min()))
