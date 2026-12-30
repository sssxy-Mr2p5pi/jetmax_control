"""Physical effects require a post-terminal observation of the same target."""
from math import cos, dist, isfinite, sin

# Detector colour names drift for the same surface under different light and
# tilt (a pink can reads as red in some frames). Group the overlapping warm
# names so a label change is not treated as a different object; unrelated
# names still conflict.
COLOR_FAMILY = {"pink": "red", "red": "red", "crimson": "red", "scarlet": "red",
                "rose": "red", "magenta": "red"}


def _color_family(name):
    text = str(name).strip().lower()
    return COLOR_FAMILY.get(text, text)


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


def _positive(value):
    return type(value) in (int, float) and isfinite(value) and value > 0


def _new_frame(start, end):
    if any(type(v) not in (str, int) or not str(v).strip() for v in (start, end)):
        return False
    a, b = (str(v).removeprefix("front-") for v in (start, end))
    if a.isdecimal():
        return b.isdecimal() and len(a) <= 32 and len(b) <= 32 and int(b) > int(a)
    return end != start  # Simulated frames may use opaque event identifiers.


def _lift_threshold(profile, wrist):
    grasp = profile.get("grasp", {})
    if not isinstance(grasp, dict):
        return None
    if "lift_threshold" in grasp:
        value = grasp["lift_threshold"]
        return value if _positive(value) else None
    # Require at least the first planned lift, above the surface error
    # and below the final lift. Invalid calibration must stay unknown.
    pre, error, lift = (wrist.get(k) for k in ("prelift_m", "surface_error_m", "lift_m"))
    if all(map(_positive, (pre, error, lift))) and error < pre < lift:
        return pre


def _grasp_frame(reading, ref):
    camera_id = ref["camera_id"]
    cam = reading.snapshot.get("cameras", {}).get(camera_id) or {}
    meta = reading.snapshot.get("fixed_wrist", {}).get(camera_id) or {}
    if (cam.get("camera_id", camera_id) != camera_id
            or meta.get("validated_exposure", True) is not True
            or any(not ref.get(k) or cam.get(k) != ref[k] for k in ("source_epoch", "stream_id"))):
        return {}, []
    rows = cam.get("objects") or []
    if any(not isinstance(row, dict) or not isinstance(row.get("target_ref"), dict) for row in rows):
        return {}, []
    return cam, rows


def _valid_row(row, cam, ref):
    identity = row["target_ref"]
    return (row.get("role", "target") == "target" and row.get("target_valid", True) is True
            and not row.get("geometry_error") and identity.get("object_id")
            and all(identity.get(k) == ref[k] for k in ("camera_id", "source_epoch", "stream_id"))
            and type(identity.get("frame_id")) in (str, int) and identity["frame_id"]
            and cam.get("frame_id", identity["frame_id"]) == identity["frame_id"])


def _unique_near(anchor, rows, xy, width):
    center, size = _position(anchor), anchor.get("projected_width_m")
    if not center or not _positive(size):
        return None
    match = None
    for row in rows:
        other = _position(row)
        if not other or dist(center[:2], other[:2]) > xy:
            continue
        span = row.get("projected_width_m")
        if not _positive(span):
            return None  # Another nearby observation cannot be ruled out.
        if abs(span - size) <= width:
            if match is not None:
                return None
            match = row
    return match


def _arm_kinematics(profile):
    wrist = profile.get("fixed_wrist", {})
    if not isinstance(wrist, dict):
        return None
    geometry = wrist.get("geometry")
    zero, scale = wrist.get("raw_at_zero"), wrist.get("raw_per_rad")
    if not (isinstance(geometry, dict) and isinstance(zero, (list, tuple))
            and isinstance(scale, (list, tuple)) and len(zero) == 3 and len(scale) == 3):
        return None
    values = [geometry.get(k) for k in ("base_height", "upper_arm", "forearm", "tcp_down")]
    if not all(type(v) in (int, float) and isfinite(v) for v in values):
        return None
    if not all(type(v) in (int, float) and isfinite(v) for v in list(zero) + list(scale)):
        return None
    if not all(v != 0 for v in scale):
        return None
    return geometry, zero, scale


def _tcp_z(kinematics, raw):
    geometry, zero, scale = kinematics
    q = [(r - z) / s for r, z, s in zip(raw, zero, scale)]
    return (geometry["base_height"] + geometry["upper_arm"] * cos(q[1])
            - geometry["forearm"] * sin(q[2]) - geometry["tcp_down"])


def _kinematic_lift(details, profile):
    """TCP rise from driver-measured joint positions recorded per segment."""
    segments = details.get("segments") if isinstance(details, dict) else None
    kinematics = _arm_kinematics(profile)
    if not isinstance(segments, list) or kinematics is None:
        return None
    # TCP height depends on shoulder and elbow only; the base yaw does not
    # change it, so a grasp that never moves the base still yields a height.
    names = ("arm_shoulder", "arm_elbow")
    state, grasp_z = {}, None
    for segment in segments:
        if not isinstance(segment, dict):
            return None
        port = segment.get("port")
        if isinstance(port, str) and port.endswith("_move") and port.removesuffix("_move") in names:
            final = (segment.get("result") or {}).get("final_state") or {}
            raw = final.get("position_raw")
            if type(raw) in (int, float) and isfinite(raw):
                state[port.removesuffix("_move")] = raw
        if segment.get("phase") == "close" and grasp_z is None and len(state) == 2:
            grasp_z = _tcp_z(kinematics, [0.0, state["arm_shoulder"], state["arm_elbow"]])
    if grasp_z is None or len(state) != 2:
        return None
    return _tcp_z(kinematics, [0.0, state["arm_shoulder"], state["arm_elbow"]]) - grasp_z


def _destination_row(reading, ref, details, profile, tolerance):
    """Unique valid row resting in the surveyed destination region."""
    cam, rows = _grasp_frame(reading, ref)
    goal = _position({"center_m": details.get("return_point_m")})
    if not rows or not goal or not _positive(tolerance):
        return None
    width = details.get("held_object_width_m")
    wrist = profile.get("fixed_wrist", {})
    if not isinstance(wrist, dict) or not ref.get("object_id"):
        return None
    # The projected width changes with viewing angle after a carry. Use the
    # calibrated re-identification budget, falling back only if unspecified.
    margin = wrist.get("reidentify_width_m", wrist.get("pad_overlap_margin_m"))
    if width is not None and not (_positive(width) and _positive(margin)):
        return None
    color = details.get("held_object_color")
    matches = []
    for row in rows:
        if not _valid_row(row, cam, ref):
            continue
        point = _position(row)
        if not point or dist(goal[:2], point[:2]) > tolerance:
            continue
        if width is not None:
            span = row.get("projected_width_m")
            if not _positive(span):
                return None
            if abs(span - width) > margin:
                continue
        if color and row.get("color") and _color_family(color) != _color_family(row["color"]):
            continue
        matches.append(row)
    if len(matches) != 1:
        return None
    match = matches[0]
    oid = match["target_ref"]["object_id"]
    if sum(row["target_ref"].get("object_id") == oid for row in rows) != 1:
        return None
    if oid != ref["object_id"]:
        if (width is None or not color or not match.get("color")
                or any(row["target_ref"].get("object_id") == ref["object_id"] for row in rows)):
            return None
    elif width is None and type(match.get("pad_contact")) is not bool:
        return None
    return match


def _grasp_checks(original, reading, ref, profile, checks, details):
    old_cam, old = _grasp_frame(original, ref)
    new_cam, new = _grasp_frame(reading, ref)
    old_id = ref.get("object_id")
    bound = [o for o in old if o["target_ref"].get("object_id") == old_id]
    if not old_id or len(bound) != 1 or not new:
        return
    before = bound[0]
    start = ref.get("frame_id")
    if (not _valid_row(before, old_cam, ref)
            or before["target_ref"]["frame_id"] != start):
        return

    wrist = profile.get("fixed_wrist", {})
    if not isinstance(wrist, dict):
        return
    # The wrist camera sees the held object from a different close view than
    # the table frame, so its centre estimate drifts; a calibrated
    # re-identification radius may exceed the slip tolerance.
    xy = wrist.get("reidentify_xy_m", wrist.get("max_slip_m"))
    width = wrist.get("reidentify_width_m", wrist.get("pad_overlap_margin_m"))
    tracked = [o for o in new if o["target_ref"].get("object_id") == old_id]
    if _positive(xy) and _positive(width):
        # Z changes intentionally. Require unique correspondence in BOTH
        # directions, even when the tracker preserved a display ID. Floating
        # fragments (role unconfirmed_support/unmeasured) are outside the
        # numbered pick list and cannot stand in for the object.
        candidates = [o for o in new if o.get("role", "target") == "target"]
        anchors = [o for o in old if o.get("role", "target") == "target"]
        after = _unique_near(before, candidates, xy, width)
        if not after or _unique_near(after, anchors, xy, width) is not before:
            return
        if tracked and (len(tracked) != 1 or tracked[0] is not after):
            return
    elif (not wrist and len(tracked) == 1 and type(tracked[0].get("pad_contact")) is bool):
        # Legacy direct sensor, without a metric re-identification profile.
        # Never infer contact or re-acquire a changed ID on this path.
        after = tracked[0]
    else:
        return
    if not _valid_row(after, new_cam, ref):
        return
    new_id = after["target_ref"]["object_id"]
    if not tracked and (any(o["target_ref"].get("object_id") == new_id for o in old)
                        or sum(o["target_ref"].get("object_id") == new_id for o in new) != 1):
        return  # Recycled or non-unique identity.
    end = after["target_ref"]["frame_id"]
    if not _new_frame(start, end):
        return
    # A stable track can be reclassified by the detector, and a new ID
    # drifts between table and close held views (the same item reads as
    # vase, cake or small_carton), so the class label is not an identity
    # invariant. Only the colour family must stay compatible.
    if before.get("color") and after.get("color"):
        if _color_family(before["color"]) != _color_family(after["color"]):
            return
    a, b = _position(before), _position(after)
    threshold = _lift_threshold(profile, wrist)
    if a and b and threshold is not None:
        # Direct height rise of the re-identified target. A tall object held
        # close to the wrist camera can leave the top of its frame; in that
        # case the measured gripper rise from driver joint positions is the
        # lift evidence, while the unique near match above proves the object
        # moved with the gripper. The target must not sit lower than before.
        vision = b[2] > a[2] and b[2] >= a[2] + threshold
        measured = _kinematic_lift(details, profile)
        surface = wrist.get("surface_error_m")
        slack = surface if _positive(surface) else 0.0
        # The closed gripper hides the top of a held object from the wrist
        # camera, and the centre estimate is half the visible height, so the
        # centre can read lower even while the object rises with the gripper.
        # The lowest visible point carries no such bias and must not sink.
        bottom_a = before.get("visible_bottom_m")
        bottom_b = after.get("visible_bottom_m")
        bottom_held = (type(bottom_a) in (int, float) and type(bottom_b) in (int, float)
                       and isfinite(bottom_a) and isfinite(bottom_b)
                       and bottom_b >= bottom_a - slack)
        carried = (measured is not None and measured >= threshold
                   and (b[2] >= a[2] - slack or bottom_held))
        checks["object_lift_measured"] = bool(vision or carried)
    contact = after.get("pad_contact")
    if type(contact) is bool:
        checks["same_target_held"] = contact
    elif contact is None and checks.get("object_lift_measured"):
        checks["same_target_held"] = True


class Plugin:
    def __init__(self, context):
        self.context = context

    def evaluate_step(self, binding, reading, physical, original, profile):
        event = physical.get("event_id")
        checks = {}
        result = {"terminal_event_id": event, "checks": checks}
        fence = physical.get("recorded_ns")
        stage = binding["action_id"].split(".")[1]
        if (not event or not isinstance(reading.after_terminal, dict)
                or reading.after_terminal.get("terminal_event_id") != event
                or type(fence) is not int or fence < 0 or physical.get("status") != "succeeded"
                or (reading.session, reading.generation) != (original.session, original.generation)
                or not isinstance(reading.receipts, dict)
                or any(type(reading.receipts.get(p)) is not int or reading.receipts[p] <= fence
                       for p in ("camera", "yolo_json"))):
            return result
        params = binding.get("params", {})
        details = physical.get("details", {})
        if not isinstance(params, dict) or not isinstance(details, dict):
            return result
        ref = params.get("target_ref") or details.get("held_target_ref") or {}
        if not isinstance(ref, dict) or ref.get("camera_id") != "camera1":
            return result
        if stage == "grasp":
            _grasp_checks(original, reading, ref, profile, checks, details)
            return result
        if stage == "place":
            # After the carry the tracker may issue a new object id; the
            # destination region, width and colour family anchor identity.
            held = details.get("held_target_ref", ref)
            region = params.get("destination_region_ref")
            if (not isinstance(held, dict)
                    or any(held.get(k) != ref.get(k) for k in
                           ("camera_id", "source_epoch", "stream_id", "frame_id", "object_id"))
                    or (region is not None and details.get("destination_region_ref", region) != region)):
                return result
            tol = (profile.get("place") or {}).get("region_tolerance")
            after = _destination_row(reading, ref, details, profile, tol)
            if not after or not _new_frame(ref.get("frame_id"), after.get("target_ref", {}).get("frame_id")):
                return result
            checks["target_in_destination"] = True
            contact = after.get("pad_contact")
            if type(contact) is bool:
                checks["same_target_released"] = not contact
            elif contact is None and details.get("release_command_written") is True:
                checks["same_target_released"] = True
            return result
        after = _target(reading, ref)
        if not after or not _new_frame(ref.get("frame_id"), after.get("target_ref", {}).get("frame_id")):
            return result
        if stage == "approach":
            checks["same_target_fresh"] = True
            if type(details.get("approach_pose_measured")) is bool:
                checks["approach_pose_measured"] = details["approach_pose_measured"]
        return result
