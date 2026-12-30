"""Depth units and camera rays shared by the reference and cached projections."""

from functools import lru_cache

import numpy as np


def metric(raw, mm_per_count):
    """Convert native depth to float32 metres, marking missing and saturated pixels."""
    if raw.ndim != 2 or raw.dtype.kind != "u" or raw.dtype.itemsize != 2:
        raise ValueError("expected a native 16-bit depth image")
    if mm_per_count is None or not np.isfinite(mm_per_count) or mm_per_count <= 0:
        return None
    depth = (raw.astype(np.float64) * mm_per_count / 1000.0).astype(np.float32)
    depth[(raw == 0) | (raw == 65535)] = np.nan
    return depth


def project_unit(x, y, coeff):
    """Apply Brown-Conrady distortion in normalized optical coordinates."""
    k1, k2, p1, p2, k3, k4, k5, k6 = coeff
    r2 = x*x + y*y
    numerator = 1 + r2 * (k1 + r2 * (k2 + r2*k3))
    denominator = 1 + r2 * (k4 + r2 * (k5 + r2*k6))
    factor = numerator / denominator
    xd = x * factor + 2*p1*x*y + p2*(r2 + 2*x*x)
    yd = y * factor + p1*(r2 + 2*y*y) + 2*p2*x*y
    return xd, yd


def validate_lens(width, height, fx, fy, cx, cy, model, coeff):
    if model not in ("NONE", "BROWN_CONRADY", "BROWN_CONRADY_K6"):
        raise ValueError("unsupported_distortion_" + str(model))
    if (type(width) is not int or type(height) is not int or min(width, height) <= 0
            or not np.isfinite([fx, fy, cx, cy, *coeff]).all() or min(fx, fy) <= 0
            or (model != "NONE" and len(coeff) != 8)):
        raise ValueError("invalid_camera_intrinsics")


@lru_cache(maxsize=2)
def rays(width, height, fx, fy, cx, cy, model, coeff):
    """Return immutable unit-Z rays. Reject inverse fits outside 0.02 pixels."""
    validate_lens(width, height, fx, fy, cx, cy, model, coeff)
    rows, cols = np.indices((height, width), dtype=np.float64)
    u, v = (cols - cx) / fx, (rows - cy) / fy
    x, y = u, v
    if model != "NONE" and any(coeff):
        with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
            for _ in range(18):
                dx, dy = project_unit(x, y, coeff)
                x, y = x + (u - dx), y + (v - dy)
            dx, dy = project_unit(x, y, coeff)
            residual = np.hypot((dx - u) * fx, (dy - v) * fy)
        reject = ~(residual < 0.02)
        x[reject] = y[reject] = np.nan
    unit = np.stack((x, y, np.ones_like(x)), axis=2).astype(np.float32)
    unit.setflags(write=False)
    return unit
