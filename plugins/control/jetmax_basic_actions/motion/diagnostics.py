"""Read-only diagnostics. The catalog can add vetoes, never grant permissions."""
import json
import math
import time

from . import digest, frame_age_ms
from .bridge import boot_id

IMAGE_REASONS = ("rgb_underexposed", "workspace_depth_missing")


def camera_blockers(source, profile):
    if not source or profile.get("target_geometry") != "rgbd":
        return []
    try:
        row = json.loads((source.directory / "camera1.json").read_bytes())
        now = time.monotonic_ns()
        if (row["boot"] != boot_id() or row["identity"]["camera_id"] != "camera1"
                or row["profile_hash"] != digest(profile)
                or not row["captured_ns"] <= row["received_ns"] <= now):
            return ["camera_binding_changed"]
        if now - row["captured_ns"] > frame_age_ms(profile) * 1_000_000:
            return ["camera_frame_stale"]
        blocks = [r for r in IMAGE_REASONS if r in row.get("reasons", [])]
        if (row.get("validated_exposure") is not True or row.get("observation_only")
                or row.get("preview_evidence") or not row.get("driver")):
            blocks.append("exposure_unavailable")
        raw, bounds = row["raw"], profile["transit_raw_box"]
        if len(raw) != 3 or len(bounds) != 3 or any(
                not math.isfinite(value) or not low <= value <= high
                for value, (low, high) in zip(raw, bounds)):
            blocks.append("pose_outside_surveyed_corridor")
        return blocks
    except (OSError, TypeError, KeyError, ValueError, OverflowError):
        return ["camera_observation_missing"]
