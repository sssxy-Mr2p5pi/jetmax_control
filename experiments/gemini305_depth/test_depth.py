import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from geometry import geometry, metric, project_unit
from PIL import Image


def intrinsics(w, h):
    return dict(
        width=w,
        height=h,
        fx=185.0,
        fy=181.0,
        cx=w / 2,
        cy=h / 2,
        model="BROWN_CONRADY",
        coeff=[0.18, -0.07, 0.002, -0.001, 0.02, 0.0, 0.0, 0.0],
    )


def test_scale_saturation_and_working_bounds():
    raw = np.array([[0, 78, 80, 2000, 2002, 65535]], np.uint16)
    z = metric(raw, 0.5)
    assert np.isnan(z[0, [0, 5]]).all()
    np.testing.assert_allclose(z[0, 1:5], [0.039, 0.04, 1.0, 1.001])
    valid, xyz, reason = geometry(z, intrinsics(6, 1))
    assert reason is None
    assert valid.tolist() == [[False, False, True, True, False, False]]
    assert np.isnan(xyz[~valid]).all()
    np.testing.assert_array_equal(xyz[:, :, 2][valid], z[valid])


def test_scale_and_intrinsics_are_independent():
    r = np.ones((2, 4), np.uint16)
    for scale in (None, 0, float("nan")):
        assert metric(r, scale) is None
    z = metric(r, 100)
    for cal, reason in [
        (None, "missing_depth_intrinsics"),
        (intrinsics(3, 1), "intrinsics_resolution_mismatch"),
        (dict(intrinsics(4, 2), model="UNKNOWN"), "unsupported_distortion_UNKNOWN"),
    ]:
        good, xyz, why = geometry(z, cal)
        assert good.all() and xyz is None and why == reason


def test_distorted_round_trip_and_axes():
    z = np.full((80, 120), 0.4, np.float32)
    k = intrinsics(120, 80)
    _, pts, _ = geometry(z, k)
    x, y = project_unit(pts[:, :, 0] / z, pts[:, :, 1] / z, k["coeff"])
    v, u = np.indices(z.shape)
    np.testing.assert_allclose(x * k["fx"] + k["cx"], u, atol=1e-4)
    np.testing.assert_allclose(y * k["fy"] + k["cy"], v, atol=1e-4)
    assert pts[0, 0, 0] < 0 and pts[0, 0, 1] < 0 and pts[-1, -1, 1] > 0


def test_raw_archive_cannot_inherit_other_calibration(tmp_path):
    r = np.full((4, 3), 230, np.uint16)
    png = tmp_path / "raw.png"
    Image.fromarray(r).save(png)
    cmd = [sys.executable, "-B", str(Path(__file__).with_name("geometry.py")), str(png)]
    out = tmp_path / "old"
    subprocess.run(cmd + [str(out)], check=True)
    assert set(p.name for p in out.iterdir()) == {"depth16.png", "capture.json"}
    manifest = tmp_path / "other.json"
    manifest.write_text(
        json.dumps(
            {
                "raw_sha256": hashlib.sha256(b"different").hexdigest(),
                "mm_per_count": 1.0,
            }
        )
    )
    bad = tmp_path / "mismatched"
    result = subprocess.run(
        cmd + [str(bad), "--metadata", str(manifest)], capture_output=True
    )
    assert result.returncode and not bad.exists()
    # Unbound metadata cannot lend a scale. A raw-only record is itself replayable.
    legacy = tmp_path / "legacy.json"
    legacy.write_text(json.dumps({"width": 3, "height": 4, "mm_per_count": 1.0}))
    for name, metadata in [("unbound", legacy), ("again", out / "capture.json")]:
        dest = tmp_path / name
        subprocess.run(cmd + [str(dest), "--metadata", str(metadata)], check=True)
        assert set(p.name for p in dest.iterdir()) == {"depth16.png", "capture.json"}
        record = json.loads((dest / "capture.json").read_text())
        assert (record["width"], record["height"]) == (3, 4)
        assert record["geometry_reason"] == "missing_frame_scale"


def test_ros_wire_roundtrip():
    pytest.importorskip("rclpy")
    from messages import products
    from rclpy.serialization import serialize_message
    from relay import decode, encode

    z = np.full((5, 8), 0.25, np.float32)
    z[0, 0] = np.nan
    k = intrinsics(8, 5)
    msgs = products(1234567890, z, k, geometry(z, k)[1])
    for projected in (True, False):
        if not projected:
            msgs["points"].data[75] ^= 1
        result = decode(encode(msgs, 1.0 if projected else None))
        assert {k: serialize_message(v) for k, v in result.items()} == {
            k: serialize_message(v) for k, v in msgs.items()
        }
