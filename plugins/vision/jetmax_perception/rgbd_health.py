"""Read-only diagnostics for the native, registered camera frame."""
import base64
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .validation import matrix


# Two independent 10 Hz streams can be out of phase. A match is only a
# candidate until both timestamps pass pose, session and gripper checks.
RGB_DEPTH_PAIR_NS = 90_000_000


def assess(frame, depth):
    jpeg = base64.b64decode(frame["jpeg"], validate=True)
    if hashlib.sha256(jpeg).hexdigest() != frame["sha256"]:
        raise ValueError("capture_mismatch")
    bgr = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None or bgr.shape[:2] != depth.shape:
        raise ValueError("rgb_depth_resolution_mismatch")
    luma = cv2.cvtColor(bgr[::4, ::4], cv2.COLOR_BGR2GRAY)
    low, high = map(float, np.percentile(luma, [5, 95]))
    support = float(np.mean(np.isfinite(depth) & (depth >= .04) & (depth <= 1.)))
    reasons = []
    # Global black frame / flat field, never a test of an individual object's color.
    if high <= 32 and high - low <= 20:
        reasons.append("rgb_underexposed")
    if support < .02:
        reasons.append("workspace_depth_missing")
    return bgr, dict(luma_p05=low, luma_p95=high, depth_fraction=round(support, 5)), reasons


def preview_profile(p, frame):
    """Keep provisional extrinsics out of commissioned and timing-qualified observations."""
    if (p.get("mode") != "observe" or p.get("capture_timing_verified") is not False
            or frame.get("validated_exposure") is not False):
        return p
    path = Path(__file__).with_name("preview_mount.json")
    if not path.is_file():
        return p
    mount = json.loads(path.read_bytes())
    if (mount["mode"] != "observe" or p["camera_serial"] != mount["serial"]
            or frame["device"] != mount["serial"]):
        raise ValueError("preview_camera_mismatch")
    matrix(mount["T_turntable_rgb"])
    plane = np.asarray(mount["table_plane"], dtype=float)
    if plane.shape != (4,) or not np.all(np.isfinite(plane)) or not np.isclose(np.linalg.norm(plane[:3]), 1):
        raise ValueError("preview_table_invalid")
    return dict(p, T_turntable_rgb=mount["T_turntable_rgb"], table_plane=mount["table_plane"],
                preview_evidence=mount["evidence_sha256"])


def task_camera_inverted(p):
    """The task-specific weights expect gravity down in image coordinates."""
    if not p.get("T_turntable_rgb"):
        return False
    effective = preview_profile(p, dict(device=p["camera_serial"], validated_exposure=False))
    rotation = matrix(effective["T_turntable_rgb"])[:3, :3]
    return bool(rotation[2, 1] > .9)


def feedback_pair(capture, frame, profile):
    """Check both source timestamps. ROS publication time alone is not exposure proof."""
    rgb, depth = frame.get("rgb_wall_ns"), frame.get("depth_wall_ns")
    if (type(rgb) is not int or type(depth) is not int or min(rgb, depth) <= 0
            or abs(rgb - depth) > RGB_DEPTH_PAIR_NS):
        return False
    samples = []
    for t in (rgb, depth):
        raw, session = capture.pose(t)
        if raw is None or not session or session != frame.get("driver"):
            return False
        pwm = capture.exposure_pwm(t, session)
        if pwm == (None, False):
            return False
        samples.append((raw, pwm))
    # Equal PWM values alone miss repeated writes of the same command. Use
    # the original capture's bracketing history when available on the Nano.
    history = getattr(capture, "gripper", None)
    if history is not None:
        writes = set()
        for stamp in (rgb, depth):
            sample = next((s for s in reversed(history) if s[0] <= stamp), None)
            if sample is None or sample[1] != frame["driver"]:
                return False
            writes.add(sample[3])
        if len(writes) != 1:
            return False
    (first, before), (second, after) = samples
    return bool(before == after and len(first) == len(second) == 3
                and np.max(np.abs(np.subtract(first, second))) <= profile["settle_raw"])
