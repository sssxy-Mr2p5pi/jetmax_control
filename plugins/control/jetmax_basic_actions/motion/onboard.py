"""Local measured pick. A PWM receipt is not proof of a load."""
import json
import math
import os
import time

import numpy as np

from . import digest
from .kinematics import JOINT_NAMES
from .planner import array
from .validation import bounded, integer


def move_duration(p, name, start, target, requested=None):
    """Slow high-current moves without exceeding the native action contract."""
    base = p.get("base_ms_per_raw", 20) if name == "arm_base" else 0
    rate = p.get("ms_per_raw", {}).get(name, base)
    if target < start:
        rate = max(rate, p.get("ms_per_raw_raise", {}).get(name, 0))
    default = p["duration_ms"] if requested is None else requested
    duration = max(default, math.ceil(abs(target - start) * rate))
    return integer(duration, 10, 30000, "duration_ms")


def plan(planner, raw, waypoints):
    # Freeze each leg once. Never restart at the first axis after a nonzero residual.
    current = list(raw)
    legs = []
    for phase, xyz in waypoints:
        route = planner.route(list(current), xyz)
        legs.append((phase, xyz, route))
        for port, goal in route:
            name = port.removesuffix("_move")
            i = JOINT_NAMES.index(name)
            move_duration(planner.p, name, current[i], goal["target_raw"], goal.get("duration_ms"))
            current[i] = goal["target_raw"]
    return legs


def travel(owner, job, sample, legs):
    p = owner.p
    base, wrist, raw = sample
    for phase, xyz, route in legs:
        queue = list(route)
        replanned = False
        while queue:
            port, goal = queue.pop(0)
            i = JOINT_NAMES.index(port.removesuffix("_move"))
            # A move that the post-move check would accept anyway is not sent:
            # the driver aborts small residuals (no progress inside its
            # tolerance window), so the skip window matches settle_raw.
            tolerance = max(p["axis_tolerance_raw"][i], p["settle_raw"])
            if abs(raw[i] - goal["target_raw"]) <= tolerance:
                continue
            # Validate the planned segment from measured (rather than ideal) start.
            try:
                owner.planner.check_segment(raw, i, goal["target_raw"])
            except ValueError:
                # A move can settle a few raw short of its goal (or the pose
                # drifts a little), which can push a later leg of the same
                # waypoint just outside the surveyed envelope. Re-plan the
                # remaining legs from what is actually measured, once.
                if replanned:
                    raise
                # A fresh route must start inside the calibrated corridor.
                # Never recover an already submitted or uncertain write.
                owner.planner.checked(raw)
                replanned = True
                # Check every replacement leg before sending the first one.
                replacement = plan(owner.planner, raw, [(phase, xyz)])
                if phase in {"withdraw", "withdraw_up", "withdraw_fold", "retract",
                             "survey_retract", "survey_fold"} and not route_clear_of_limits(
                                 owner.planner, replacement, p.get("retract_limit_margin_raw", 14)):
                    raise ValueError("retract_limit_margin")
                queue = list(replacement[0][2])
                continue
            duration = move_duration(p, JOINT_NAMES[i], raw[i], goal["target_raw"], goal.get("duration_ms"))
            goal = dict(goal, duration_ms=duration)
            base, wrist, raw = owner.send(job, phase, port, goal, (base, wrist))
            if abs(raw[i] - goal["target_raw"]) > p["settle_raw"]:
                raise ValueError("joint_settle_unconfirmed")
        if np.linalg.norm(owner.planner.checked(raw) - xyz) > p["pad_overlap_margin_m"]:
            raise ValueError("tcp_settle_unconfirmed")
    return base, wrist, raw


def route_clear_of_limits(planner, legs, margin):
    """Every planned target stays `margin` raw units inside the driver limits.

    A servo asked for a target at the very edge of its range can stall short of
    the driver's tolerance window ("Progress stopped outside target window"),
    which latches the joint into its error phase and interrupts the whole
    action (and, because the observer only publishes while every joint is idle,
    freezes the camera view too)."""
    limits = planner.p.get("driver_limits") or {}
    for _, _, route in legs:
        for port, goal in route:
            name = port.removesuffix("_move")
            if name not in limits:
                return False
            low, high = (float(v) for v in limits[name])
            target = float(goal["target_raw"])
            if not low + margin <= target <= high - margin:
                return False
    return True


def with_retract(planner, raw, tail, retract, phase="retract"):
    """Plan the tail waypoints after rising straight up by `retract` metres.

    The wrist camera rides just above the fingers, so turning or folding at
    working height sweeps it into anything standing under the open gripper
    (for example the object just released there). The tallest reachable rise is
    tried first, then smaller ones. Never omit a requested rise. A rise whose targets
    would sit too close to a driver limit is skipped like an unreachable one."""
    routes = []
    margin = int(planner.p.get("retract_limit_margin_raw", 14))
    if type(retract) in (int, float) and retract > 0:
        here = planner.tcp([float(v) for v in raw])
        for frac in (1.0, 0.75, 0.5, 0.25):
            up = [float(here[0]), float(here[1]), float(here[2]) + float(retract) * frac]
            routes.append([(phase, up)] + list(tail))
    if not routes:
        routes.append(list(tail))
    for waypoints in routes:
        try:
            legs = plan(planner, raw, waypoints)
        except ValueError:
            continue
        if not route_clear_of_limits(planner, legs, margin):
            continue
        return legs
    return None


def _color_family(name):
    # Keep the same close-view color families as the independent verifier.
    color = str(name or "").strip().lower()
    return "red" if color in {"pink", "crimson", "scarlet", "rose", "magenta"} else color


def below(base, center, tolerance, expected=None, *, width_tolerance=None, check_gap=True):
    """A partially occluded target must still have a unique measured counterpart."""
    def positive(value):
        return type(value) in (float, int) and math.isfinite(value) and value > 0

    def half(value):
        return max(tolerance, .5 * value) if positive(value) else tolerance

    matches = []
    for row in base["objects"]:
        if row.get("role") != "target" or "center_m" not in row:
            continue
        point = array(row["center_m"], (3,))
        # The close view can lose the top of the held object. Use the bound
        # footprint, never the dimensions of a larger adjacent object.
        size = expected if expected is not None else row
        if (np.linalg.norm(point[:2] - center[:2]) > half(size.get("projected_width_m"))
                or abs(point[2] - center[2]) > half(size.get("height_m"))):
            continue
        if row.get("target_valid", True) is not True or row.get("geometry_error"):
            raise ValueError("pickup_empty_or_ambiguous")
        matches.append(row)

    if check_gap and any(row.get("pad_contact") is False for row in matches):
        raise ValueError("visible_pad_gap")
    if len(matches) != 1:
        raise ValueError("pickup_empty_or_ambiguous")
    match, = matches
    if expected is not None:
        margin = tolerance if width_tolerance is None else width_tolerance
        before, after = expected.get("projected_width_m"), match.get("projected_width_m")
        old, new = (_color_family(r.get("color")) for r in (expected, match))
        oid, observed = ((r.get("target_ref") or {}).get("object_id") for r in (expected, match))
        if (not all(positive(v) for v in (margin, before, after)) or abs(before - after) > margin
                or old and new and old != new
                or oid != observed and (not oid or not observed or not old or not new or old == "unknown")
                or oid != observed and any((r.get("target_ref") or {}).get("object_id") == oid
                                            for r in base["objects"])):
            raise ValueError("pickup_empty_or_ambiguous")
    return match


def grasp_point(item, p):
    """Object centre, raised just enough to keep the wrist clear of a tall top.

    The grasp then follows the object's local cross-section at that height: a
    thin or offset part (a clock's neck above its body) is where the pads
    actually close, not the centre of the whole silhouette. The pads are moved
    `grasp_depth_into_m` behind the measured front surface along the object's
    horizontal normal so they straddle the local thickness instead of grazing
    its front face.
    """
    center = array(item["center_m"], (3,)).copy()
    height = item.get("height_m")
    above = p.get("tool_above_tcp_m")
    margin = p.get("clearance_margin_m", 0.01)
    if (type(height) in (int, float) and np.isfinite(height) and height > 0
            and type(above) in (int, float) and np.isfinite(above) and above > 0
            and type(margin) in (int, float) and np.isfinite(margin) and margin >= 0):
        floor_z = center[2] + 0.5 * float(height) + float(margin) - float(above)
        if center[2] < floor_z:
            center[2] = floor_z
    yaw = item.get("yaw_rad")
    slices = item.get("slices")
    if (isinstance(slices, list) and slices
            and type(yaw) in (int, float) and np.isfinite(yaw)):
        reach = bounded(p.get("grasp_slice_reach_m", 0.02), 0, .05, "grasp_slice_reach_m")
        # A slice must lie inside the observed footprint. Reject corrupted
        # geometry instead of silently steering to an unrelated cluster.
        spans = item.get("sides_m")
        if spans is not None:
            spans = array(spans, (2,))
            if np.min(spans) <= 0:
                raise ValueError("invalid_grasp_footprint")
            radius = .5 * float(np.linalg.norm(spans))
        else:
            radius = .5 * bounded(item["projected_width_m"], .001, .30, "projected_width_m")
        best = None
        for row in slices:
            try:
                sc = array(row["center_m"], (3,))
                dz = abs(float(sc[2]) - float(center[2]))
            except (KeyError, TypeError, ValueError):
                continue
            if dz <= reach and np.linalg.norm(sc[:2] - center[:2]) > radius + .001:
                raise ValueError("grasp_slice_outside_footprint")
            if dz <= reach and (best is None or dz < best[0]):
                best = (dz, sc)
        if best is not None:
            center[0], center[1] = best[1][0], best[1][1]
    depth = bounded(p.get("grasp_depth_into_m", 0), 0, .02, "grasp_depth_into_m")
    if (type(depth) in (int, float) and np.isfinite(depth) and depth > 0
            and type(yaw) in (int, float) and np.isfinite(yaw)):
        normal = np.array([math.sin(yaw), -math.cos(yaw)], float)
        radial = np.array(center[:2], float)
        norm = float(np.linalg.norm(radial))
        if norm <= 1e-9:
            raise ValueError("invalid_grasp_bearing")
        radial /= norm
        if float(normal @ radial) < 0:
            normal = -normal
        center[0] += normal[0] * float(depth)
        center[1] += normal[1] * float(depth)
    return center


def anchor_spec(entry):
    spec = entry.get("anchor") if isinstance(entry, dict) else None
    return spec if isinstance(spec, dict) and spec.get("kind") == "object_front" else None


def anchor_filter(spec):
    names = {str(x).lower() for x in (spec.get("classes") or ("suitcase", "laptop"))}
    colors = {str(x).lower() for x in (spec.get("colors") or ("black",))}
    return names, colors


def anchor_row(base, names, colors, *, strict=False):
    candidates = [row for row in base.get("objects", [])
                  if row.get("role") in ("target", "unmeasured", "unconfirmed_support")
                  and str(row.get("class_name") or "").lower() in names
                  and str(row.get("color") or "").lower() in colors]
    if not candidates:
        return None
    if len(candidates) > 1:
        if strict:
            raise ValueError("anchor_object_ambiguous")
        return None
    row, = candidates
    if (row.get("role") != "target" or row.get("target_valid", True) is not True
            or row.get("geometry_error") or "center_m" not in row):
        if strict:
            raise ValueError("anchor_measurement_invalid")
        return None
    return row


def visible_anchors(profile, sample, previous=None):
    """Observe passively. Discard an earlier measurement on any new conflict."""
    base, _, raw = sample
    measured = dict(previous or {})
    for ref, spec in profile_anchors(profile):
        try:
            row = anchor_row(base, *anchor_filter(spec), strict=True)
        except ValueError:
            measured.pop(ref, None)
            continue
        if row is not None:
            measured[ref] = dict(row, survey_base_raw=float(raw[0]))
    return measured


def profile_anchors(profile):
    place = profile.get("place") if isinstance(profile.get("place"), dict) else {}
    regions = place.get("regions") if isinstance(place.get("regions"), dict) else {}
    specs = []
    for ref, entry in regions.items():
        spec = anchor_spec(entry)
        if spec is not None:
            specs.append((ref, spec))
    return specs


# Last base bearing (raw) where an anchor class/colour pair was measured.
# Search order only: the anchor must still be seen and measured in the
# current action before anything is planned from it. Persisted next to the
# plugin so the learned bearing survives a restart.
_HINT_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          "anchor_hint.json")


def _load_anchor_hints():
    try:
        with open(_HINT_FILE, "r", encoding="utf-8") as handle:
            data = json.load(handle)
        return {str(k): float(v) for k, v in data.items()
                if type(v) in (int, float) and math.isfinite(v)} if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


_anchor_hint = _load_anchor_hints()


def _save_anchor_hints():
    try:
        tmp = _HINT_FILE + ".tmp"
        with open(tmp, "w", encoding="utf-8") as handle:
            json.dump(_anchor_hint, handle, ensure_ascii=False)
        os.replace(tmp, _HINT_FILE)
    except OSError:
        pass


def find_anchor(owner, job, sample, spec, p):
    """Sweep the base until the anchor object (the flat black box) is measured
    and centre it in view. Returns the updated sample and the measured row (or
    None when no sweep pose shows it)."""
    base, wrist, raw = sample
    names, colors = anchor_filter(spec)
    key = ",".join(sorted(names)) + ";" + ",".join(sorted(colors))
    found = anchor_row(base, names, colors, strict=True)
    # Bearing where the row currently held in `found` was actually measured.
    # Centering on its computed bearing can lose the detection (a large flat
    # board fills the frame head-on and is only recognised at an oblique
    # angle), so the hint, the survey bearing and the post-release withdraw
    # pose all follow the pose where it was seen, not the blind one.
    seen_raw = float(raw[0]) if found is not None else None
    duration = integer(spec.get("scan_duration_ms", p["duration_ms"]), 10, 30000, "scan_duration_ms")
    ms_per_raw = integer(spec.get("scan_ms_per_raw", 20), 1, 1000, "scan_ms_per_raw")
    low, high = (float(v) for v in p["driver_limits"]["arm_base"])

    def base_duration(target):
        requested = max(duration, math.ceil(abs(float(target) - float(raw[0])) * ms_per_raw))
        return move_duration(p, "arm_base", raw[0], target, requested)

    def hint_goal():
        hint = _anchor_hint.get(key)
        if hint is None:
            return None
        hint = int(round(hint))
        # The hint is the bearing where the anchor was last measured, so it is
        # precise: a few raw units can decide whether the black anchor yields
        # enough depth points. Only a pose already within driver tolerance of
        # the hint counts as "there".
        if abs(hint - float(raw[0])) <= max(p["axis_tolerance_raw"][0], p["settle_raw"]) or not low + 12 <= hint <= high - 12:
            return None
        try:
            owner.planner.check_segment(raw, 0, hint)
        except ValueError:
            return None
        return hint

    def go(target, phase="survey"):
        nonlocal base, wrist, raw, found, seen_raw
        base, wrist, raw = owner.send(job, phase, "arm_base_move",
                                      dict(target_raw=int(target), duration_ms=base_duration(target)),
                                      (base, wrist))
        if abs(float(raw[0]) - target) > p["settle_raw"]:
            raise ValueError("joint_settle_unconfirmed")
        found = anchor_row(base, names, colors, strict=True)
        if found is not None:
            seen_raw = float(raw[0])

    if found is None:
        # Retract before turning: the open gripper at working extension
        # sweeps a wide arc at floor-object height and drags anything standing
        # beside the target when the base turns. A pose already inside the
        # folded envelope sweeps nothing at floor-object height, so it is
        # folded only when it is extended or low, or when folding is what
        # makes the remembered bearing reachable inside the corridor.
        fold_sh = int(spec.get("fold_shoulder_raw", 584))
        fold_el = int(spec.get("fold_elbow_raw", 475))
        tcp_now = owner.planner.tcp([float(raw[0]), float(raw[1]), float(raw[2])])
        tcp_fold = owner.planner.tcp([float(raw[0]), float(fold_sh), float(fold_el)])
        extended = (np.hypot(tcp_now[0], tcp_now[1])
                    > np.hypot(tcp_fold[0], tcp_fold[1]) + float(spec.get("fold_radial_margin_m", 0.02)))
        low_pose = tcp_now[2] < tcp_fold[2] - float(spec.get("fold_height_margin_m", 0.04))
        hint = _anchor_hint.get(key)
        blocked_hint = False
        near_hint = False
        if hint is not None:
            hint = int(round(hint))
            if abs(hint - float(raw[0])) <= max(p["axis_tolerance_raw"][0], p["settle_raw"]):
                # Already at the remembered bearing but the anchor is still not
                # in view: adopt the survey posture so the camera looks at the
                # anchor region instead of sweeping the base blindly.
                near_hint = True
            elif low + 12 <= hint <= high - 12:
                try:
                    owner.planner.check_segment(raw, 0, hint)
                except ValueError:
                    blocked_hint = True
        if (extended or low_pose or blocked_hint or near_hint) and (
                abs(float(raw[1]) - fold_sh) > max(p["axis_tolerance_raw"][1], p["settle_raw"])
                or abs(float(raw[2]) - fold_el) > max(p["axis_tolerance_raw"][2], p["settle_raw"])):
            fold_xyz = owner.planner.tcp([float(raw[0]), float(fold_sh), float(fold_el)])
            # Retract upward before turning: the wrist camera rides just above
            # the fingers, so folding straight across at working height sweeps
            # the camera into anything standing under the open gripper (for
            # example the object just released there).
            fold_route = with_retract(owner.planner, raw, [("survey_fold", [float(v) for v in fold_xyz])],
                                      p.get("retract_m", 0.04), "survey_retract")
            if not fold_route:
                raise ValueError("survey_retract_unavailable")
            base, wrist, raw = travel(owner, job, (base, wrist, raw), fold_route)
            found = anchor_row(base, names, colors, strict=True)
            if found is not None:
                seen_raw = float(raw[0])
    if found is None:
        target = hint_goal()
        if target is not None:
            go(target)
    if found is None:
        # Bounded sweep outward from wherever the base is now.
        step = integer(spec.get("scan_step_raw", 75), 1, 1000, "scan_step_raw")
        limit_steps = integer(spec.get("scan_max_steps", 20), 1, 100, "scan_max_steps")
        start = float(raw[0])
        first = 1 if (high - start) >= (start - low) else -1
        goals = []
        hint = _anchor_hint.get(key)
        if hint is not None:
            # Fine steps around the remembered bearing first: the anchor is a
            # flat dark box whose depth support can come and go within a few
            # raw units of base pitch, so a wide sweep would step right over
            # the only bearings where it is measurable.
            fine = integer(spec.get("scan_fine_raw", 15), 1, 100, "scan_fine_raw")
            for k in (1, -1, 2, -2, 3, -3):
                goals.append(int(round(float(hint) + k * fine)))
        for sign in (first, -first):
            goals.extend(int(round(start + sign * k * step))
                         for k in range(1, limit_steps + 1))
        goals = [g for g in goals if low + 12 <= g <= high - 12]
        seen = set()
        for goal in goals:
            if goal in seen or abs(goal - float(raw[0])) <= max(p["axis_tolerance_raw"][0], p["settle_raw"]):
                continue
            seen.add(goal)
            try:
                owner.planner.check_segment(raw, 0, goal)
            except ValueError:
                # A pose that would leave the surveyed workspace is not a scan pose.
                continue
            go(goal)
            if found is not None:
                break
    if found is None:
        return (base, wrist, raw), None
    zero = float(p["raw_at_zero"][0])
    scale = float(p["raw_per_rad"][0])
    for _ in range(2):
        center = array(found["center_m"], (3,))
        bearing = float(np.arctan2(center[1], center[0]))
        goal = int(round(zero + scale * bearing))
        if abs(goal - float(raw[0])) <= 35 or not low + 12 <= goal <= high - 12:
            break
        try:
            owner.planner.check_segment(raw, 0, goal)
        except ValueError:
            break
        previous = int(round(seen_raw))
        go(goal, "survey_center")
        if found is None:
            # Only the measured view can supply the destination. Neither
            # a search hint nor an earlier task is evidence of a live anchor.
            if abs(float(raw[0]) - previous) > p["settle_raw"]:
                owner.planner.check_segment(raw, 0, previous)
                go(previous, "survey_back")
            if found is None:
                return (base, wrist, raw), None
            break
    measured_raw = seen_raw if seen_raw is not None else float(raw[0])
    _anchor_hint[key] = measured_raw
    _save_anchor_hints()
    return (base, wrist, raw), dict(found, survey_base_raw=measured_raw)


def anchor_destination(found, spec, p, pose_z, base_raw=None):
    """Destination in front of the measured anchor on the robot side: a fixed
    standoff from the measured near face, clamped to reach and to the surveyed
    workspace envelope."""
    center = array(found["center_m"], (3,))
    radius = float(np.hypot(center[0], center[1]))
    bearing = float(np.arctan2(center[1], center[0]))
    sides = found.get("sides_m")
    yaw = found.get("yaw_rad")
    half = None
    if (isinstance(sides, (list, tuple)) and len(sides) == 2
            and all(type(v) in (int, float) and np.isfinite(v) and v > 0 for v in sides)):
        long_side, short_side = sorted((float(sides[0]), float(sides[1])), reverse=True)
        if type(yaw) in (int, float) and np.isfinite(yaw):
            delta = bearing - float(yaw)
            half = 0.5 * (long_side * abs(np.cos(delta)) + short_side * abs(np.sin(delta)))
        else:
            half = 0.5 * long_side
    if half is None:
        half = float(spec.get("fallback_half_m", 0.09))
    standoff = float(spec.get("standoff_m", 0.065))
    reach = min(max(radius - half - standoff, float(spec.get("min_radius_m", 0.16))),
                float(spec.get("max_radius_m", 0.24)))
    destination = array([reach * np.cos(bearing), reach * np.sin(bearing), float(pose_z)], (3,))
    pad_offset = array(p.get("pad_center_offset_tcp_m", [0.0, 0.0, 0.0]), (3,))
    box_m = p.get("tcp_box_m")
    # Leave room inside the surveyed envelope for the next grasp as well: the
    # released object is measured again before it is picked up, and a few
    # millimetres of measurement noise must not push that grasp point outside
    # the workspace.
    margin = bounded(spec.get("workspace_margin_m", 0.02), 0, .10, "workspace_margin_m")
    clamp_shift = 0.0
    if isinstance(box_m, (list, tuple)) and len(box_m) == 3:
        limits = array(box_m, (3, 2))
        if np.any(limits[:, 0] + margin >= limits[:, 1] - margin):
            raise ValueError("invalid_workspace_margin")
        tcp = np.clip(destination - pad_offset, limits[:, 0] + margin, limits[:, 1] - margin)
        clamped = tcp + pad_offset
        clamp_shift = float(np.linalg.norm(clamped - destination))
        destination = clamped
    destination = [float(v) for v in destination]
    anchor = dict(class_name=found.get("class_name"), color=found.get("color"),
                  center_m=list(map(float, center)), sides_m=sides, yaw_rad=yaw,
                  projected_width_m=found.get("projected_width_m"),
                  half_extent_m=float(half), standoff_m=standoff,
                  destination_radius_m=float(reach), bearing_rad=float(bearing),
                  workspace_clamp_m=clamp_shift,
                  survey_base_raw=(float(base_raw) if base_raw is not None
                                   else found.get("survey_base_raw")))
    return destination, anchor


def survey_anchor(owner, job, sample, spec, p, pose_z):
    sample, found = find_anchor(owner, job, sample, spec, p)
    if found is None:
        raise ValueError("anchor_object_not_found")
    destination, anchor = anchor_destination(found, spec, p, pose_z)
    return sample, destination, anchor


def withdraw(owner, job, sample, p, anchor, spec):
    """Optional measured return after release, only under the same parent."""
    route = with_retract(owner.planner, sample[2], [], p.get("retract_m", .04), "withdraw_up")
    if not route:
        raise ValueError("withdraw_unavailable")
    sample = travel(owner, job, sample, route)
    if not anchor or anchor.get("survey_base_raw") is None:
        return sample
    raw = sample[2]
    bearing = int(round(anchor["survey_base_raw"]))
    lo, hi = p["driver_limits"]["arm_base"]
    if not lo + 12 <= bearing <= hi - 12:
        raise ValueError("withdraw_outside_driver_limits")
    folded = [bearing, spec.get("fold_shoulder_raw", 584), spec.get("fold_elbow_raw", 475)]
    waypoints = [("withdraw", owner.planner.checked([bearing, *raw[1:]])),
                 ("withdraw_fold", owner.planner.checked(folded))]
    route = plan(owner.planner, raw, waypoints)
    if not route_clear_of_limits(owner.planner, route, p.get("retract_limit_margin_raw", 14)):
        raise ValueError("withdraw_outside_driver_limits")
    return travel(owner, job, sample, route)


def prepare_ports(job):
    # Creating a ROS client can be slow. Check cancellation before every
    # lookup, then sample. This never submits a goal or grants permission.
    for port in ("arm_base_move", "arm_shoulder_move", "arm_elbow_move", "gripper_move"):
        job.check()
        job.client(port)


def execute(owner, job, name, params):
    if name not in ("approach", "grasp", "place"):
        raise ValueError("fixed_wrist_action_unavailable")
    p = owner.p
    frames = owner.initial.snapshot["fixed_wrist"]
    initial = frames["camera1"]
    owner.driver = initial["driver"]
    owner.hash = digest(p)
    owner.epochs = [frames[k]["identity"]["source_epoch"] for k in owner.cameras]
    key = (tuple(job.access["scope"]), owner.initial.session)
    ticket = owner.handoffs.get(key)
    context = dict(driver=owner.driver, epochs=owner.epochs, profile=owner.hash,
                   generation=owner.initial.generation)
    if ticket and any(ticket.get(k) != v for k, v in context.items()):
        raise ValueError("handoff_session_changed")
    if ticket and ticket["stage"] == "grasp" and name != "place":
        raise ValueError("return_held_object_first")
    if name == "place":
        if not ticket or ticket["stage"] != "grasp":
            raise ValueError("missing_measured_handoff")
        # Carry the absolute close-time deadline across separate EX owners.
        # A later place request cannot grant a new holding window.
        end = ticket.get("pressure_end")
        if type(end) is not int or time.monotonic_ns() >= end:
            raise ValueError("pressure_deadline")
        owner.pressure_end = end
        place = owner.profile.get("place") if isinstance(owner.profile.get("place"), dict) else {}
        regions = place.get("regions") if isinstance(place.get("regions"), dict) else {}
        region = params.get("destination_region_ref")
        entry = regions.get(region) if isinstance(region, str) else None
        offset = entry.get("offset_m") if isinstance(entry, dict) else None
        if ("destination_pose" in params or params.get("release_deg") != p["release_deg"]
                or not isinstance(offset, (list, tuple)) or len(offset) != 3
                or not all(type(v) in (int, float) and np.isfinite(v) for v in offset)):
            raise ValueError("destination_not_surveyed")
        # A surveyed region is an offset from the measured support point on the
        # same table plane: the original fixture is the zero offset, a side
        # region keeps the release height of the measured grasp. A region with
        # an object anchor is instead derived from the anchor's measured pose:
        # the base sweeps until the anchor is seen, then the release point is
        # placed in front of it on the robot side.
        anchor = anchor_spec(entry)
        prepare_ports(job)
        sample = owner.sample(job)
        if owner.last_pwm != ticket["pwm"]:
            raise ValueError("handoff_pwm_changed")
        anchor_row_used = None
        if anchor is not None:
            # A held object may hide the landmark completely. Only absence
            # allows the same handoff's passive measurement to be used.
            cached = ticket.get("anchors") if isinstance(ticket.get("anchors"), dict) else {}
            live = anchor_row(sample[0], *anchor_filter(anchor), strict=True)
            measured = (dict(live, survey_base_raw=float(sample[2][0])) if live is not None
                        else cached.get(region))
            if isinstance(measured, dict) and "center_m" in measured:
                destination, anchor_row_used = anchor_destination(
                    measured, anchor, p, ticket["pose"][2])
                anchor_row_used["anchor_source"] = "place_survey" if live is not None else "handoff_survey"
            else:
                sample, destination, anchor_row_used = survey_anchor(
                    owner, job, sample, anchor, p, ticket["pose"][2])
                anchor_row_used["anchor_source"] = "place_survey"
        else:
            destination = (array(ticket["pose"], (3,)) + array(offset, (3,))).tolist()
        pad_offset = array(p.get("pad_center_offset_tcp_m", [0.0, 0.0, 0.0]), (3,))
        tcp_destination = (array(destination, (3,)) - pad_offset).tolist()
        # Carry the held object at the radius and height where it was picked
        # up: turn the base to the destination bearing first, then reach out
        # and lower to the destination. Lifting again at the destination
        # radius asks a loaded elbow for more than it can hold.
        here = owner.planner.tcp([float(v) for v in sample[2]])
        bearing = math.atan2(tcp_destination[1], tcp_destination[0])
        radius = float(np.hypot(here[0], here[1]))
        carry = [radius * math.cos(bearing), radius * math.sin(bearing),
                 max(float(here[2]), float(tcp_destination[2]))]
        route = plan(owner.planner, sample[2], [("carry", carry), ("destination", tcp_destination)])
        base, wrist, raw = travel(owner, job, sample, route)
        owner.handoffs.pop(key)
        sample = owner.send(job, "release", "gripper_move", dict(target_deg=p["release_deg"]), (base, wrist))
        owner.pressure_end = None  # Release was acknowledged by this driver.
        if p.get("withdraw_after_place") is True:
            withdraw(owner, job, sample, p, anchor_row_used, anchor or {})
        return dict(release_command_written=True, release_verified=False, segments=owner.events,
                    held_target_ref=ticket.get("target_ref"), return_point_m=list(map(float, destination)),
                    destination_region_ref=region, destination_anchor=anchor_row_used,
                    held_object_width_m=ticket.get("width_m"),
                    held_object_class=ticket.get("class_name"), held_object_color=ticket.get("color"))

    matches = [o for o in initial["objects"] if o.get("role") == "target"
               and o["target_ref"] == params["target_ref"]]
    if len(matches) != 1:
        raise ValueError("bound_target_mismatch")
    item = matches[0]
    if item.get("target_valid") is False or item.get("geometry_error"):
        raise ValueError("bound_target_invalid")
    center = grasp_point(item, p)
    width = float(item["projected_width_m"]) * 1000
    limit = p["pad_overlap_margin_m"]
    if not 0 < width <= owner.planner.command_width(p["release_deg"]) - 2000 * limit:
        raise ValueError("object_wider_than_gripper")
    # Check reach and the mechanical aperture before moving even the first axis.
    # The closing gap has no position feedback, so the width only bounds the
    # aperture: drive to the requested squeeze angle instead of the nominal
    # gap, which can leave the pads unloaded on a rigid body.
    nominal = round(owner.planner.close_angle(width))
    cap = min(p["max_pwm_close_deg"], p["driver_limits"]["gripper"][1],
              params.get("target_grip_deg", p["max_pwm_close_deg"]))
    if not p["release_deg"] < nominal <= cap:
        raise ValueError("gap_outside_calibration")
    angle = cap
    pad_offset = array(p.get("pad_center_offset_tcp_m", [0.0, 0.0, 0.0]), (3,))
    tcp_center = array(center, (3,)) - pad_offset
    resume = name == "grasp" and ticket is not None and ticket["stage"] == "approach"
    prepare_ports(job)
    sample = owner.sample(job, preopen=not resume)
    if resume:
        if (np.linalg.norm(center - ticket["pose"]) > limit
                or np.linalg.norm(owner.planner.checked(sample[2]) - tcp_center) > limit
                or owner.last_pwm != p["release_deg"]):
            raise ValueError("approach_pose_changed")
        center = ticket["pose"]
        tcp_center = array(center, (3,)) - pad_offset
    anchors = dict(ticket.get("anchors", {})) if resume else {}
    anchors = visible_anchors(owner.profile, sample, anchors)
    # One lift to the full planned height. The prelift stage only mattered as
    # the verifier's fallback threshold when no explicit grasp.lift_threshold
    # exists, and lift_m > prelift_m keeps that threshold valid; a second
    # segment costs a whole settle/observation cycle inside the receipt budget.
    lift = [] if name == "approach" else [
        ("lift", tcp_center + [0, 0, p["lift_m"]]),
    ]
    if resume:
        approach = []
        route = plan(owner.planner, sample[2], lift)
    else:
        # Prefer the requested preview clearance above the grasp point, but a
        # tall object raises the grasp point and the extra clearance can leave
        # the calibrated joint envelope. Try each clearance down to zero and
        # keep the reachable approach that needs the least joint travel from
        # the measured pose: a pregrasp that folds a loaded joint far against
        # gravity can stall before the driver's progress window.
        step = float(p.get("step_mm", 5.0)) / 1000.0
        if not np.isfinite(step) or step <= 0:
            step = 0.005
        clearance = float(params.get("clearance_m", p["preview_clearance_m"]))
        if not np.isfinite(clearance) or clearance < 0:
            raise ValueError("invalid_approach_clearance")
        best = None
        error = None
        while clearance >= 0:
            waypoints = [("pregrasp", tcp_center + [0, 0, clearance]), ("descend", tcp_center)] + lift
            try:
                candidate = plan(owner.planner, sample[2], waypoints)
            except ValueError as exc:
                error = exc
                clearance -= step
                continue
            cost = 0.0
            raw = list(sample[2])
            for _, _, legs in candidate[:2]:
                for port, goal in legs:
                    i = JOINT_NAMES.index(port.removesuffix("_move"))
                    cost += abs(goal["target_raw"] - raw[i])
                    raw[i] = goal["target_raw"]
            if best is None or cost < best[0]:
                best = (cost, candidate, waypoints)
            clearance -= step
        if best is None:
            raise error
        route, waypoints = best[1], best[2]
        approach = waypoints[:2]
    owner.handoffs.pop(key, None)
    if not resume and owner.last_pwm != p["release_deg"]:
        sample = owner.send(job, "preopen", "gripper_move",
                            dict(target_deg=p["release_deg"]), sample[:2])
    sample = travel(owner, job, sample, route[:len(approach)])
    anchors = visible_anchors(owner.profile, sample, anchors)
    if name == "approach":
        owner.handoffs[key] = dict(context, stage=name, pose=center, anchors=anchors, target_ref=params["target_ref"])
        return dict(approach_pose_measured=True, segments=owner.events)
    # Recheck after travel. Separated pads are expected while the gripper
    # is still open. Loss of the bound body must prevent the close itself.
    width_tolerance = p.get("reidentify_width_m", limit)
    below(sample[0], owner.planner.checked(sample[2]) + pad_offset, limit, item,
          width_tolerance=width_tolerance, check_gap=False)
    owner.pressure_end = time.monotonic_ns() + int(p["pressure_timeout_s"] * 1e9)
    sample = owner.send(job, "close", "gripper_move", dict(target_deg=angle), sample[:2])
    contact = below(sample[0], owner.planner.checked(sample[2]) + pad_offset, limit, item,
                    width_tolerance=width_tolerance).get("pad_contact")
    if contact is False:
        raise ValueError("visible_pad_gap")
    if contact is True and angle < cap:
        angle = min(cap, angle + p["contact_extra_deg"])
        sample = owner.send(job, "preload", "gripper_move", dict(target_deg=angle), sample[:2])
    grasp_z = float(owner.planner.checked(sample[2])[2])
    base, wrist, raw = travel(owner, job, sample, route[len(approach):])
    lift_z = float(owner.planner.checked(raw)[2])
    end = time.monotonic() + p["hold_s"]
    while time.monotonic() < end:
        job.check()
        owner.guard()
        job.canceled.wait(min(.05, max(0., end - time.monotonic())))
    job.check()
    if time.monotonic_ns() >= owner.pressure_end:
        raise ValueError("pressure_deadline")
    owner.handoffs[key] = dict(context, stage=name, pose=center, pwm=angle, pressure_end=owner.pressure_end,
                               target_ref=params["target_ref"],
                               width_m=float(item["projected_width_m"]), class_name=item.get("class_name"),
                               color=item.get("color"), anchors=anchors)
    return dict(segments=owner.events, object_present_before_lift=True, pad_contact=contact,
                gripper_command_written=True, lift_completed=True, grasp_assumed=True,
                grasp_verified=False, hold_s=p["hold_s"], lift_measured_m=lift_z - grasp_z,
                anchor_regions={ref: dict(row) for ref, row in anchors.items()})
