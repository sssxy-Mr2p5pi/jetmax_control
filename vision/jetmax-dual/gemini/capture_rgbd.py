"""Project provided native depth into an RGB image. No live capture or file I/O."""

import numpy as np

from .geometry import metric, project_unit, rays, validate_lens


def _lens(cal):
    return (cal["width"], cal["height"], cal["fx"], cal["fy"], cal["cx"], cal["cy"],
            cal["model"], tuple(cal["coeff"]))


def factory_align(raw, scale, depth_cal, color_cal, rotation, translation_mm):
    """Use the supplied depth-to-color transform and retain the nearest positive Z."""
    d, c = depth_cal, color_cal
    if raw.shape != (d["height"], d["width"]):
        raise ValueError("native depth dimensions differ from calibration")
    z = metric(raw, scale)
    if z is None:
        raise ValueError("missing depth scale")
    rot = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    offset = np.asarray(translation_mm, dtype=np.float64).reshape(3) / 1000
    if (not np.isfinite(rot).all() or not np.isfinite(offset).all()
            or not np.allclose(rot.T @ rot, np.eye(3), atol=1e-4)
            or not np.isclose(np.linalg.det(rot), 1, atol=1e-4)):
        raise ValueError("invalid factory D-to-C transform")
    validate_lens(*_lens(c))
    unit = rays(*_lens(d))
    usable = np.isfinite(z) & np.isfinite(unit).all(axis=2)
    # Match the float32 points used by the cached projection before the transform.
    xyz = (unit[usable] * z[usable, None]) @ rot.T + offset
    xyz = xyz[xyz[:, 2] > 0]
    x, y = (xyz[:, :2] / xyz[:, 2:]).T
    if c["model"] != "NONE":
        with np.errstate(invalid="ignore", divide="ignore", over="ignore"):
            x, y = project_unit(x, y, c["coeff"])
    cols = np.rint(c["fx"] * x + c["cx"])
    rows = np.rint(c["fy"] * y + c["cy"])
    valid = (cols >= 0) & (cols < c["width"]) & (rows >= 0) & (rows < c["height"])
    out = np.full((c["height"], c["width"]), np.inf, dtype=np.float32)
    indices = rows[valid].astype(np.intp), cols[valid].astype(np.intp)
    np.minimum.at(out, indices, xyz[valid, 2])
    out[~np.isfinite(out)] = np.nan
    return out
