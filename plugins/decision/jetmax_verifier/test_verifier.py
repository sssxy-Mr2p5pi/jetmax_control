"""Offline regression tests. No device, plugin host, network or ROS imports."""
from copy import deepcopy
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest

spec = importlib.util.spec_from_file_location("verifier", Path(__file__).with_name("main.py"))
verifier = importlib.util.module_from_spec(spec)
spec.loader.exec_module(verifier)


def sample(frame, oid, z):
    source = dict(camera_id="camera1", source_epoch="boot", stream_id="rgb", frame_id=frame)
    obj = dict(target_ref=dict(source, object_id=oid), role="target", target_valid=True,
               center_m=[0.2, 0.0, z], projected_width_m=0.05, class_name="object", color="red")
    camera = dict(source, objects=[obj])
    reading = SimpleNamespace(snapshot={"cameras": {"camera1": camera}}, session="test",
                              generation=1, after_terminal={"terminal_event_id": "end"},
                              receipts={"camera": 101, "yolo_json": 102})
    return reading, camera, obj


class Verification(unittest.TestCase):
    def setUp(self):
        self.old, self.left, self.a = sample("1000", "first", 0.075)
        self.new, self.right, self.b = sample("1001", "second", 0.095)
        self.ref = dict(self.a["target_ref"], observation_id="stamp", track_session="local")
        self.event = dict(event_id="end", recorded_ns=100, status="succeeded", details={})
        self.wrist = dict(prelift_m=0.015, surface_error_m=0.008, lift_m=0.03,
                          pad_overlap_margin_m=0.012, max_slip_m=0.01)
        self.profile = {"fixed_wrist": self.wrist}

    def check(self, expected, stage="grasp"):
        cmd = dict(action_id=f"jetmax_basic_actions.{stage}.v1", params={"target_ref": self.ref})
        result = verifier.Plugin(None).evaluate_step(cmd, self.new, self.event, self.old, self.profile)
        self.assertEqual(result, dict(terminal_event_id=self.event["event_id"], checks=expected))
        self.assertTrue(all(type(v) is bool for v in result["checks"].values()))

    def test_reacquired_at_threshold_without_contact_sensor(self):
        self.b.update(pad_contact=None, center_m=[0.2, 0.01, 0.09])
        self.check(dict(object_lift_measured=True, same_target_held=True))

    def test_subthreshold_or_stationary_is_not_a_contact_measurement(self):
        for z in (0.074, 0.075, 0.08999):
            self.b["center_m"][2] = z
            self.check(dict(object_lift_measured=False))

    def test_explicit_threshold_has_priority(self):
        self.profile["grasp"] = dict(lift_threshold=0.021)
        self.check(dict(object_lift_measured=False))
        self.profile["grasp"]["lift_threshold"] = 0.019
        self.check(dict(object_lift_measured=True, same_target_held=True))

    def test_bad_explicit_threshold_is_not_replaced(self):
        for v in (None, 0, -1, True, "1", float("nan"), float("inf")):
            self.profile["grasp"] = dict(lift_threshold=v)
            self.check({})

    def test_invalid_profile_cannot_supply_evidence(self):
        for name, value in (("prelift_m", 0.008), ("lift_m", 0.015), ("surface_error_m", None),
                            ("max_slip_m", False), ("pad_overlap_margin_m", float("nan"))):
            self.profile["fixed_wrist"] = dict(self.wrist, **{name: value})
            self.check({})

    def test_contact_bool_has_priority_even_when_lift_disagrees(self):
        for contact in (False, True):
            for z, lifted in ((0.095, True), (0.075, False)):
                self.b["center_m"][2] = z
                self.b["pad_contact"] = contact
                self.check(dict(object_lift_measured=lifted, same_target_held=contact))

    def test_malformed_contact_does_not_become_true(self):
        self.b["pad_contact"] = 1
        self.check(dict(object_lift_measured=True))

    def test_legacy_direct_pad_without_width(self):
        self.b["target_ref"]["object_id"] = "first"
        self.profile = {"grasp": {"lift_threshold": 0.015}}
        for row in (self.a, self.b):
            row.pop("projected_width_m")
        for signal in (True, False):
            self.b["pad_contact"] = signal
            self.check(dict(object_lift_measured=True, same_target_held=signal))

    def test_missing_target(self):
        self.right["objects"] = []
        self.check({})

    def test_different_object_even_if_id_reused(self):
        self.b["target_ref"]["object_id"] = "first"
        self.b["center_m"][1] = 0.01001
        self.check({})
        self.b["center_m"][1] = 0
        self.b["projected_width_m"] = 0.0621
        self.check({})
        self.b.update(projected_width_m=0.05, color="other")
        self.check({})

    def test_class_jitter_on_stable_track(self):
        self.b["target_ref"]["object_id"] = "first"
        self.b["class_name"] = "alternative"
        self.check(dict(object_lift_measured=True, same_target_held=True))

    def test_ambiguity_in_either_frame(self):
        for camera, row in ((self.right, self.b), (self.left, self.a)):
            other = deepcopy(row)
            other["target_ref"]["object_id"] = "other"
            other["center_m"][1] += 0.003
            camera["objects"].append(other)
            self.check({})
            camera["objects"].pop()

    def test_unrelated_rows_do_not_mask_a_unique_match(self):
        other = deepcopy(self.b)
        other["target_ref"]["object_id"] = "far"
        other["center_m"][1] += 0.08
        self.right["objects"].append(other)
        self.check(dict(object_lift_measured=True, same_target_held=True))

    def test_invalid_or_incomplete_geometry(self):
        for key, value in (("role", "unconfirmed_support"), ("target_valid", False),
                           ("geometry_error", "no_depth"), ("center_m", [0, 0, float("inf")]),
                           ("center_m", [0, None]), ("projected_width_m", None),
                           ("projected_width_m", float("nan")), ("projected_width_m", True)):
            self.right["objects"] = [dict(self.b, **{key: value})]
            self.check({})

    def test_no_old_mixed_or_missing_frame(self):
        for frame in ("999", "1000", None, ""):
            self.right["frame_id"] = self.b["target_ref"]["frame_id"] = frame
            self.check({})
        self.right["frame_id"] = "1002"
        self.b["target_ref"]["frame_id"] = "1001"
        self.check({})
        self.right["frame_id"] = "1001"
        self.ref["frame_id"] = "998"
        self.check({})

    def test_disjoint_sources(self):
        for d in (self.left, self.right, self.a["target_ref"], self.b["target_ref"], self.ref):
            for key in ("camera_id", "stream_id", "source_epoch"):
                saved, d[key] = d[key], "different"
                self.check({})
                d[key] = saved

    def test_tracking_conflicts_and_duplicate_ids(self):
        for cam, row in ((self.right, self.a), (self.left, self.b), (self.right, self.b)):
            extra = deepcopy(row)
            extra["target_ref"]["frame_id"] = cam["frame_id"]
            extra["center_m"][0] += 0.07
            cam["objects"].append(extra)
            self.check({})
            cam["objects"].pop()

    def test_unvalidated_or_malformed_scene(self):
        self.new.snapshot["fixed_wrist"] = {"camera1": {"validated_exposure": False}}
        self.check({})
        self.new.snapshot.pop("fixed_wrist")
        self.right["objects"].append({"target_ref": None})
        self.check({})

    def test_new_id_changed_class_is_tolerated_but_color_is_not(self):
        # The detector reclassifies the same can between table and held views
        # (vase/cake/small_carton); colour family remains the stable attribute.
        self.b["class_name"] = "alternative"
        self.check(dict(object_lift_measured=True, same_target_held=True))
        self.b["color"] = "blue"
        self.check({})
        self.b["color"] = "pink"
        self.check(dict(object_lift_measured=True, same_target_held=True))

    def test_missing_receipt_or_negative_fence(self):
        self.event["recorded_ns"] = -1
        self.check({})
        self.event["recorded_ns"] = 100
        self.new.receipts.pop("camera")
        self.check({})

    def test_terminal_fences(self):
        for name in ("camera", "yolo_json"):
            for stamp in (99, 100, float("nan"), None):
                self.new.receipts[name] = stamp
                self.check({})
            self.new.receipts[name] = 101
        for field, value in (("recorded_ns", None), ("recorded_ns", True), ("status", "aborted"),
                             ("event_id", "unrelated"), ("event_id", None)):
            saved, self.event[field] = self.event[field], value
            self.check({})
            self.event[field] = saved
        for field, value in (("generation", 2), ("session", "old"), ("after_terminal", None)):
            saved = getattr(self.new, field)
            setattr(self.new, field, value)
            self.check({})
            setattr(self.new, field, saved)

    def test_approach_and_place_keep_their_id_contract(self):
        self.event["details"].update(approach_pose_measured=False, return_point_m=[0.2, 0, 0.095])
        self.profile["place"] = dict(region_tolerance=0.002)
        self.b["pad_contact"] = False
        # Approach still requires the original object id in the new frame.
        self.check({}, "approach")
        self.b["target_ref"]["object_id"] = "first"
        self.check(dict(same_target_fresh=True, approach_pose_measured=False), "approach")
        self.check(dict(target_in_destination=True, same_target_released=True), "place")
        self.b["pad_contact"] = True
        self.b["center_m"][1] = 0.03
        self.check({}, "place")
        self.b["center_m"][1] = 0.0
        self.check(dict(target_in_destination=True, same_target_released=False), "place")

    def test_place_anchors_new_id_at_destination_region(self):
        # After the carry the tracker may issue a new id; the region, width
        # and colour family anchor identity instead of the old id.
        self.event["details"].update(return_point_m=[0.2, 0, 0.09], held_object_width_m=0.05,
                                     held_object_color="pink", release_command_written=True)
        self.profile["place"] = dict(region_tolerance=0.02)
        self.b.update(pad_contact=None, center_m=[0.2, 0.005, 0.07], color="red")
        self.check(dict(target_in_destination=True, same_target_released=True), "place")
        self.b["center_m"][0] = 0.25
        self.check({}, "place")
        self.b["center_m"][0] = 0.2
        self.b["projected_width_m"] = 0.07
        self.check({}, "place")
        self.b["projected_width_m"] = 0.05
        self.b["color"] = "blue"
        self.check({}, "place")
        self.b["color"] = "red"
        self.b["pad_contact"] = True
        self.check(dict(target_in_destination=True, same_target_released=False), "place")
        self.b["pad_contact"] = None
        self.event["details"]["release_command_written"] = False
        self.check(dict(target_in_destination=True), "place")

    def placed_can(self):
        self.event["details"].update(return_point_m=[0.2, 0, 0.09], held_object_width_m=.05,
                                     held_object_color="pink", release_command_written=True)
        self.profile["place"] = dict(region_tolerance=.02)
        self.wrist["reidentify_width_m"] = .04
        self.b.update(projected_width_m=.079, color="red")
        return dict(target_in_destination=True, same_target_released=True)

    def test_place_calibrated_width_allows_pose_change_but_not_ambiguity(self):
        expected = self.placed_can()
        self.check(expected, "place")
        self.b["projected_width_m"] = .091
        self.check({}, "place")
        self.b["projected_width_m"] = .079
        other = deepcopy(self.b)
        other["target_ref"]["object_id"] = "other"
        other["projected_width_m"] = .05
        self.right["objects"].append(other)
        self.check({}, "place")
        other["center_m"][1] = .05
        self.check(expected, "place")
        for conflict in ("first", "second"):
            other["target_ref"]["object_id"] = conflict
            self.check({}, "place")

    def test_place_requires_valid_width_and_color_when_id_changes(self):
        self.placed_can()
        for container, key in ((self.wrist, "reidentify_width_m"),
                               (self.event["details"], "held_object_width_m"),
                               (self.b, "projected_width_m")):
            saved = container[key]
            for invalid in (None, True, -1, float("nan"), float("inf")):
                container[key] = invalid
                self.check({}, "place")
            container[key] = saved
        self.b.pop("color")
        self.check({}, "place")

    def test_place_requires_new_frame_and_matching_handoff(self):
        expected = self.placed_can()
        for frame in ("999", "1000", "front-999", "front-1000"):
            self.b["target_ref"]["frame_id"] = self.right["frame_id"] = frame
            self.check({}, "place")
        self.b["target_ref"]["frame_id"] = self.right["frame_id"] = "1001"
        self.event["details"]["held_target_ref"] = dict(self.ref, object_id="unrelated")
        self.check({}, "place")
        self.event["details"]["held_target_ref"] = self.ref
        self.check(expected, "place")
        self.event["details"]["destination_region_ref"] = "other"
        params = dict(destination_region_ref="origin")
        binding = dict(action_id="jetmax_basic_actions.place.v1", params=params)
        actual = verifier.Plugin(None).evaluate_step(binding, self.new, self.event, self.old, self.profile)
        self.assertEqual(actual, dict(terminal_event_id="end", checks={}))

    def test_place_rejects_old_or_malformed_receipts(self):
        self.placed_can()
        for key in ("camera", "yolo_json"):
            for bad in (100, 99, None, True, "101", float("nan")):
                self.new.receipts[key] = bad
                self.check({}, "place")
            self.new.receipts[key] = 101
        self.event["recorded_ns"] = -1
        self.check({}, "place")
        self.event["recorded_ns"] = 100
        for value in (None, {"terminal_event_id": "previous"}, "end"):
            self.new.after_terminal = value
            self.check({}, "place")

    def test_place_opaque_simulation_frame_ids_remain_supported(self):
        expected = self.placed_can()
        self.ref["frame_id"] = "initial"
        self.b["target_ref"]["frame_id"] = self.right["frame_id"] = "sim-end"
        self.check(expected, "place")

    def test_kinematic_lift_uses_measured_joint_rise(self):
        # Tall held objects leave the top of the wrist frame; the driver's
        # measured joint positions give the gripper rise for a near match.
        geometry = dict(base_height=0.0844, shoulder_radius=0.00814, upper_arm=0.1284,
                        forearm=0.138, tcp_radial=0.0157, tcp_down=0.0853)
        self.profile["fixed_wrist"] = dict(self.wrist, geometry=geometry,
                                           raw_at_zero=[0.0, 0.0, 0.0], raw_per_rad=[1.0, 1.0, 1.0])
        self.b["center_m"][2] = 0.076  # +1 mm only: below the vision threshold
        self.check(dict(object_lift_measured=False), "grasp")
        def segments(elbow):
            return [
                dict(phase="descend", port="arm_shoulder_move",
                     result=dict(final_state=dict(position_raw=0.0))),
                dict(phase="descend", port="arm_elbow_move",
                     result=dict(final_state=dict(position_raw=0.0))),
                dict(phase="close", port="gripper_move",
                     result=dict(final_state=dict(position_raw=0))),
                dict(phase="lift", port="arm_elbow_move",
                     result=dict(final_state=dict(position_raw=elbow))),
            ]
        self.event["details"]["segments"] = segments(-0.2)  # about +27 mm
        self.check(dict(object_lift_measured=True, same_target_held=True), "grasp")
        self.event["details"]["segments"] = segments(-0.05)  # about +7 mm
        self.check(dict(object_lift_measured=False), "grasp")
        self.b["center_m"][2] = 0.06  # target below its previous height
        self.event["details"]["segments"] = segments(-0.2)
        self.check(dict(object_lift_measured=False), "grasp")

    def test_reidentify_radius_extends_view_to_view_drift(self):
        self.b["center_m"][0] = 0.214  # 14 mm drift between table and held views
        self.check({})
        self.profile["fixed_wrist"]["reidentify_xy_m"] = 0.016
        self.check(dict(object_lift_measured=True, same_target_held=True))
        self.profile["fixed_wrist"]["reidentify_xy_m"] = 0.012
        self.check({})


    def test_reidentify_width_covers_held_close_view(self):
        # A held can seen close to the wrist camera projects 29 mm wider than
        # its table view; the dedicated width tolerance admits it, the pad
        # overlap margin alone does not.
        self.b["projected_width_m"] = 0.079
        self.check({})
        self.profile["fixed_wrist"]["reidentify_width_m"] = 0.04
        self.check(dict(object_lift_measured=True, same_target_held=True))

    def test_unconfirmed_fragment_does_not_create_ambiguity(self):
        # A depth fragment floating beside the held object is not a numbered
        # candidate and must not turn the correspondence ambiguous.
        self.profile["fixed_wrist"]["reidentify_xy_m"] = 0.045
        self.profile["fixed_wrist"]["reidentify_width_m"] = 0.04
        self.b["projected_width_m"] = 0.079
        fragment = deepcopy(self.b)
        fragment["target_ref"]["object_id"] = "fragment"
        fragment.update(role="unconfirmed_support", target_valid=False,
                        center_m=[0.2, 0.03, 0.09], projected_width_m=0.02)
        self.right["objects"].append(fragment)
        self.check(dict(object_lift_measured=True, same_target_held=True))
        fragment["role"] = "target"
        self.check({})


    def test_occluded_top_keeps_kinematic_lift_with_stable_bottom(self):
        # The closed gripper hides the upper can from the wrist camera: the
        # centre estimate (half the visible height) drops 23 mm while the
        # lowest visible point stays at its table contact and the driver
        # measured a real rise.
        self.profile["fixed_wrist"] = dict(
            self.wrist,
            geometry=dict(base_height=0.0844, shoulder_radius=0.00814, upper_arm=0.1284,
                          forearm=0.138, tcp_radial=0.0157, tcp_down=0.0853),
            raw_at_zero=[0.0, 0.0, 0.0], raw_per_rad=[1.0, 1.0, 1.0])
        self.a["visible_bottom_m"], self.b["visible_bottom_m"] = 0.0151, 0.0172
        self.b["center_m"][2] = 0.052
        self.event["details"]["segments"] = [
            dict(phase="descend", port="arm_shoulder_move",
                 result=dict(final_state=dict(position_raw=0.0))),
            dict(phase="descend", port="arm_elbow_move",
                 result=dict(final_state=dict(position_raw=0.0))),
            dict(phase="close", port="gripper_move",
                 result=dict(final_state=dict(position_raw=0))),
            dict(phase="lift", port="arm_elbow_move",
                 result=dict(final_state=dict(position_raw=-0.2))),
        ]
        self.check(dict(object_lift_measured=True, same_target_held=True))
        self.b["visible_bottom_m"] = 0.002  # lowest point sank below its contact
        self.check(dict(object_lift_measured=False))
        self.b.pop("visible_bottom_m")
        self.check(dict(object_lift_measured=False))


if __name__ == "__main__":
    unittest.main()
