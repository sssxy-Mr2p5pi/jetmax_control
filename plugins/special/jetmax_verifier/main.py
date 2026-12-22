"""Physical effects require a post-terminal observation of the same target."""
from math import dist, isfinite


def _position(row):
    xyz = row.get("center_m")
    if isinstance(xyz, (tuple, list)) and len(xyz) == 3 and all(
            type(n) in (int, float) and isfinite(n) for n in xyz):
        return xyz


def _target(reading, ref):
    camera = reading.snapshot.get("cameras", {}).get(ref.get("camera_id"), {})
    if not all(ref.get(k) and camera.get(k) == ref[k] for k in ("source_epoch", "stream_id")):
        return None
    matches = [o for o in camera.get("objects", []) if ref.get("object_id")
               and o.get("target_ref", {}).get("object_id") == ref["object_id"]]
    return matches[0] if len(matches) == 1 else None


class Plugin:
    def __init__(self, context):
        self.context = context

    def evaluate_step(self, binding, reading, physical, original, profile):
        event = physical.get("event_id")
        checks = {}
        result = {"terminal_event_id": event, "checks": checks}
        fence = physical.get("recorded_ns")
        if (not event or (reading.after_terminal or {}).get("terminal_event_id") != event
                or type(fence) is not int or physical.get("status") != "succeeded"
                or (reading.session, reading.generation) != (original.session, original.generation)
                or any(reading.receipts.get(p, -1) <= fence for p in ("camera", "yolo_json"))):
            return result
        params = binding.get("params", {})
        ref = params.get("target_ref") or physical.get("details", {}).get("held_target_ref") or {}
        if ref.get("camera_id") != "camera1":
            return result
        after = _target(reading, ref)
        if not after or after.get("target_ref", {}).get("frame_id") in (None, ref.get("frame_id")):
            return result
        before = _target(original, ref)
        stage = binding["action_id"].split(".")[1]
        details = physical.get("details", {})
        if stage == "approach":
            checks["same_target_fresh"] = True
            if type(details.get("approach_pose_measured")) is bool:
                checks["approach_pose_measured"] = details["approach_pose_measured"]
        elif stage == "grasp" and before:
            a, b = _position(before), _position(after)
            threshold = (profile.get("grasp") or {}).get("lift_threshold")
            if a and b and type(threshold) in (float, int) and isfinite(threshold) and threshold > 0:
                checks["object_lift_measured"] = b[2] - a[2] >= threshold
            if type(after.get("pad_contact")) is bool:
                checks["same_target_held"] = after["pad_contact"]
        elif stage == "place":
            goal = _position({"center_m": details.get("return_point_m")})
            measured = _position(after)
            tol = (profile.get("place") or {}).get("region_tolerance")
            if goal and measured and type(tol) in (float, int) and isfinite(tol) and tol > 0:
                checks["target_in_destination"] = dist(goal, measured) <= tol
            if type(after.get("pad_contact")) is bool:
                checks["same_target_released"] = not after["pad_contact"]
        return result
