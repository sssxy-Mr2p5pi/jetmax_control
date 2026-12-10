"""Synthetic geometry checks for frozen RGB-D captures."""

from types import SimpleNamespace

import numpy as np

from capture_rgbd import factory_align, preview, progressing


def intrinsics(width, height):
    return dict(
        width=width,
        height=height,
        fx=10.0,
        fy=10.0,
        cx=0.0,
        cy=0.0,
        model="NONE",
        coeff=[0.0] * 8,
    )


def test_native_to_color_uses_color_axial_depth_and_z_buffer():
    ds, cs = intrinsics(5, 1), intrinsics(6, 1)
    raw = np.array([[1000, 0, 500, 65535, 2000]], np.uint16)
    xyz = factory_align(raw, 1.0, ds, cs, np.eye(3), [0.0, 0.0, 1000.0])
    assert np.isfinite(xyz).sum() == 3
    assert np.isclose(xyz[0, 0], 2.0)
    assert np.isclose(xyz[0, 1], 1.5)
    assert np.isclose(xyz[0, 3], 3.0)
    raw = np.array([[1000, 500]], np.uint16)
    z = factory_align(raw, 1.0, intrinsics(2, 1), cs, np.eye(3), [-100.0, 0.0, 0.0])
    assert np.isnan(z).all()
    raw = np.array([[500, 1000]], np.uint16)
    z = factory_align(raw, 1.0, intrinsics(2, 1), cs, np.eye(3), [100.0, 0.0, 0.0])
    assert np.isclose(z[0, 2], 0.5)


def test_zero_clock_and_depth_discontinuity():
    frames = [SimpleNamespace(get_timestamp_us=lambda v=v: v) for v in (0, 0, 0)]
    assert not progressing(frames)
    frames = [SimpleNamespace(get_timestamp_us=lambda v=v: v) for v in (1, 2, 3)]
    assert progressing(frames)
    source = np.full((1, 4, 3), 100, dtype="u1")
    z = np.array([[np.nan, 0.1, 0.1, 0.2]])
    edge = preview(source, z)
    assert edge[0, 2].tolist() == [255, 0, 255]
    assert (edge[0, 0] == 100).all()
