"""Offline single-step binding and owner receipts. All observations and ports are fakes."""
from copy import deepcopy
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import time
import unittest

from plugins.control.jetmax_basic_actions.language import owners
from plugins.control.jetmax_basic_actions.language.live import LiveObservations
from plugins.control.jetmax_basic_actions.language.registry import DEFAULT_ROOT, Registry
from plugins.control.jetmax_basic_actions.language.step import JetMaxStep

GRASP = "jetmax_basic_actions.grasp.v1"
PLACE = "jetmax_basic_actions.place.v1"


def frame(number, y=0, width=.05, oid="can"):
    stamp = time.monotonic_ns()
    key = dict(camera_id="camera1", source_epoch="boot", stream_id="rgb", frame_id=str(number))
    obj = dict(role="target", number=1, target_valid=True, target_ref=dict(key, object_id=oid),
               model="general", class_name="office_bottle", center_m=[.2, y, .07],
               projected_width_m=width, camera_position_m=dict(x_m=.2, y_m=y, z_m=.07, valid=True))
    meta = dict(identity=key, driver="fixture", profile_hash="cal", models=["general"],
                captured_ns=stamp, validated_exposure=True, objects=[obj])
    source = dict(sensor_origin="real", status="ok", source_epoch="boot", fresh_limit_ms=1000)
    snapshot = dict(sources={"yolo_json": source}, cameras={"camera1": dict(key, objects=[obj])},
                    fixed_wrist={"camera1": meta})
    return dict(snapshot=snapshot, session="test", generation=1,
                received_monotonic_ns={"yolo_json": stamp}, images={})


def objects(raw):
    return raw["snapshot"]["cameras"]["camera1"]["objects"]


def another(raw, y=.003, oid="other"):
    other = deepcopy(objects(raw)[0])
    other["target_ref"]["object_id"] = oid
    other["center_m"][1] = y
    other["number"] = 2
    objects(raw).append(other)


class FrameRegistry:
    def snapshot(self, names):
        return getattr(self, "current", [])

    def ingest(self, name, data, **kwargs):
        self.current = [dict(data=data, health={"status": "ok"}, source_epoch=kwargs["source_epoch"],
                             observation_id="registered")]


class Binding(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry = Registry.load(manifests=[DEFAULT_ROOT / "manifests/jetmax_basic_actions.json"])

    def setUp(self):
        self.wrist = dict(target_geometry="rgbd", fixture_id="origin",
                          reidentify_xy_m=.045, reidentify_width_m=.04)
        self.profile = dict(sensor_origin="real", vision_annotations_ready=True,
                            calibrated_workspace=True, fixed_wrist=self.wrist,
                            lift_profiles={"fixture": {}}, place={"regions": {"origin": {}}},
                            action_defaults={GRASP: dict(target_grip_deg=35, lift_profile_ref="fixture",
                                                        timeout_ms=1000), PLACE: dict(release_deg=80)},
                            action_limits={GRASP: dict(target_grip_deg=[10, 83], timeout_ms=[1, 5000]),
                                           PLACE: dict(release_deg=[10, 83])})

    def bind(self, *frames, decision=None, policy=None, text="抓取前方易拉罐"):
        backend = NS(epoch=1, supports_instruction_input=lambda: True,
                     request_step_json=Mock(return_value=decision or dict(action="grasp", number=1)))
        source = LiveObservations(Mock(side_effect=frames))
        source.fixed_wrist_age_ms = 1000
        source.decision_frames = FrameRegistry()
        self.step = JetMaxStep.capture(self.registry.freeze(self.profile), backend, source, "C",
                                       policy=policy, text=text)
        return self.step.bind(text)

    def test_pick_can_and_recheck_use_frozen_drift_budget(self):
        first, second = frame(1), frame(2, .015, .066, "new")
        objects(second)[0]["number"] = 2
        binding = self.bind(first, second, frame(3, .030, .05), frame(4, .032, .05))
        self.assertEqual(binding["state"], "bound", binding.get("reason"))
        self.assertEqual(binding["action_id"], GRASP)
        ref = binding["params"]["target_ref"]
        self.assertEqual((ref["object_id"], ref["frame_id"], ref["observation_id"]), ("new", "2", "registered"))
        self.assertNotIn("destination_region_ref", binding["params"])
        self.assertIn("抓取前方易拉罐", str(self.step.backend.request_step_json.call_args))
        self.step.binder_recheck(binding)
        ref["frame_id"] = "old"
        with self.assertRaisesRegex(ValueError, "bound_step_changed"):
            self.step.binder_recheck(binding)

    def test_place_requires_separate_instruction(self):
        result = self.bind(frame(1), frame(2), frame(3), decision=dict(action="place", number=0),
                           text="放回原处")
        self.assertEqual(result["state"], "bound", result.get("reason"))
        self.assertEqual(result["action_id"], PLACE)
        self.assertEqual(result["params"], {"release_deg": 80, "destination_region_ref": "origin"})

    def test_policy_and_missing_calibration_cannot_expand_default(self):
        del self.wrist["reidentify_xy_m"]
        result = self.bind(frame(1), frame(2, .014), policy={"fixed_wrist": {"reidentify_xy_m": 1}})
        self.assertEqual(result["reason"], "target_moved_or_ambiguous")
        result = self.bind(frame(1), frame(2), frame(3, .014), policy={"fixed_wrist": {"reidentify_xy_m": 1}})
        self.assertEqual(result["reason"], "target_moved_or_ambiguous")

    def test_two_close_targets_in_either_frame_or_on_admission(self):
        for i in range(3):
            frames = [frame(j) for j in range(3)]
            another(frames[i])
            self.assertEqual(self.bind(*frames)["reason"], "target_moved_or_ambiguous")

    def test_no_id_reuse_or_cross_frame_evidence(self):
        for i, oid in ((0, "new"), (1, "can"), (1, "new")):
            frames = [frame(1), frame(2, oid="new")]
            another(frames[i], .12, oid)
            self.assertEqual(self.bind(*frames)["reason"], "target_moved_or_ambiguous")
        old, new = frame(1), frame(2)
        objects(new)[0]["target_ref"]["frame_id"] = "1"
        self.assertEqual(self.bind(old, new)["reason"], "target_moved_or_ambiguous")

    def test_frame_regression_or_inconsistent_source_is_rejected(self):
        self.assertEqual(self.bind(frame(2), frame(1))["reason"], "camera_or_session_changed")
        old, new = frame(1), frame(2)
        new["snapshot"]["sources"]["yolo_json"]["source_epoch"] = "older"
        self.assertEqual(self.bind(old, new)["reason"], "camera_or_session_changed")

    def test_cancel_and_multi_step_do_not_reach_the_model(self):
        for text in ("不要抓取前方易拉罐", "抓取前方易拉罐然后放回"):
            self.assertNotEqual(self.bind(frame(1), text=text)["state"], "bound")
            self.step.backend.request_step_json.assert_not_called()

    def test_invalid_depth_and_out_of_budget(self):
        for key, value in (("center_m", [0, 0, True]), ("center_m", [.2, 0, .116]),
                           ("projected_width_m", .091), ("projected_width_m", False),
                           ("target_valid", False), ("geometry_error", "bad")):
            old, new = frame(1), frame(2)
            objects(new)[0][key] = value
            self.assertEqual(self.bind(old, new)["state"], "wait_observation")

    def test_untrusted_model_cannot_set_action_arguments(self):
        for decision in (dict(action="grasp", number=True), dict(action="grasp", number=0),
                         dict(action="grasp", number=1, region="origin"), dict(action="place", number=1),
                         dict(action="grasp", number=1, target_grip_deg=90)):
            self.assertIn(self.bind(frame(1), decision=decision)["state"], ("rejected", "need_intent"))

    def test_bad_tolerance_stays_closed(self):
        for key in ("reidentify_xy_m", "reidentify_width_m"):
            for value in (None, False, 0, -1, ".05"):
                self.wrist[key] = value
                self.assertEqual(self.bind(frame(1), frame(2))["reason"], "invalid_reidentification_tolerance")
            self.wrist[key] = .04

    def test_version_epoch_session_and_freshness(self):
        self.assertEqual(self.bind(frame(1), policy={"versions": {}})["reason"], "reading_versions_mismatch")
        old, new = frame(1), frame(2)
        new["generation"] += 1
        self.assertEqual(self.bind(old, new)["reason"], "camera_or_session_changed")
        stale = frame(2)
        stale["received_monotonic_ns"]["yolo_json"] -= 2_000_000_000
        self.assertEqual(self.bind(old, stale)["reason"], "source_stale:yolo_json")
        new = frame(2)
        new["snapshot"]["sources"]["yolo_json"]["sensor_origin"] = "sim_mujoco"
        self.assertEqual(self.bind(old, new)["reason"], "real_source_unavailable:yolo_json")


class Receipts(unittest.TestCase):
    def setUp(self):
        self.now = 0
        timer = patch.object(owners, "time", NS(monotonic_ns=lambda: self.now))
        timer.start()
        self.addCleanup(timer.stop)
        self.context = NS(plugin_id="jetmax_basic_actions", config={}, actions=Mock(), ros=Mock())
        command = dict(command_id="command", lease_ms=30000, params={})
        self.job = owners.Job(self.context, command, dict(catalog=NS(profile={}), observations=Mock()))
        self.job.canceled.wait = self.advance
        self.job.execute = Mock(return_value={"segments": []})
        self.owner = owners.ActionOwner(self.context)
        self.owner.job = self.job
        self.state = dict(state="succeeded", goal_id="goal", accepted=True, submitted=True, result_status=4,
                          durable_outcome="succeeded")
        self.ref = Mock(goal_id="goal")
        self.ref.snapshot.return_value = self.state
        sender = patch.object(owners, "send_segment", return_value=self.ref)
        self.send = sender.start()
        self.addCleanup(sender.stop)

    def advance(self, seconds):
        self.assertLessEqual(seconds, .025)
        self.now += round(seconds * 1e9)

    def segment_fails(self, reason):
        with self.assertRaisesRegex(ValueError, reason):
            self.job.segment("arm_base_move", {})
        self.send.assert_called_once()
        self.ref.cancel.assert_called_once()
        self.assertTrue(self.job.canceled.is_set())
        self.assertIsNone(self.job.inflight)

    def test_delayed_commit_waits_for_durable_outcome_and_real_result(self):
        def snapshot():
            return dict(self.state, durable_outcome="succeeded" if self.now >= 3_000_000_000 else None)
        self.ref.snapshot.side_effect = snapshot
        result = self.job.segment("arm_base_move", {})
        self.assertIs(result, self.ref.result.return_value)
        self.assertEqual(self.job.last_segment_goal_id, "goal")
        self.assertEqual(self.now, 3_000_000_000)
        self.ref.result.assert_called_once()
        self.send.assert_called_once()
        self.ref.cancel.assert_not_called()

    def test_succeeded_without_durable_record_times_out(self):
        self.state["durable_outcome"] = None
        self.segment_fails("segment_receipt_timeout")
        self.assertEqual(self.now, 10_000_000_000)

    def test_no_fallback_to_joint_feedback(self):
        self.ref.result.return_value = None
        self.segment_fails("segment_receipt_timeout")
        self.job.observations.read.assert_not_called()

    def test_lease_bounds_wait(self):
        self.job.deadline = 80_000_000
        self.state["durable_outcome"] = None
        self.segment_fails("deadline_exceeded")
        self.assertEqual(self.now, self.job.deadline)

    def test_expired_unsubmitted_goal_is_not_replayed(self):
        self.state.update(state="expired", submitted=False, accepted=False, durable_outcome=None)
        self.segment_fails("segment_failed")
        self.assertEqual(self.now, 0)

    def test_wrong_goal_id_stops(self):
        self.state.update(goal_id="unrelated")
        self.segment_fails("segment_receipt_conflict")

    def test_contradictory_ros_status_stops(self):
        self.state.update(result_status=6)
        self.segment_fails("segment_receipt_conflict")

    def test_contradictory_durable_result_stops(self):
        self.state.update(durable_outcome="canceled")
        self.segment_fails("segment_receipt_conflict")

    def test_cancel_during_commit_wait(self):
        self.state["durable_outcome"] = None
        self.job.canceled.wait = lambda seconds: self.job.cancel()
        self.segment_fails("canceled")

    def run_owner(self, *, delay_ns=0, reject=(), wrong_command=False, wrong_status=False):
        reports = []

        def report(cid, status, **kwargs):
            reports.append(status)
            self.assertNotIn("stop_evidence", kwargs)
            if status in reject:
                raise ValueError("rejected")
            reply = NS(command_id="other" if wrong_command and status == "running" else cid,
                       status="rejected" if wrong_status and status == "running" else status)

            def result(timeout):
                self.assertEqual(timeout, 10)
                return reply
            return NS(done=lambda: self.now >= delay_ns, result=result)

        self.context.actions.report.side_effect = report
        self.owner.run(self.job)
        self.assertIsNone(self.owner.job)
        self.assertIsNone(self.owner.thread)
        return reports

    def test_slow_admission_only_executes_once_after_report(self):
        self.assertEqual(self.run_owner(delay_ns=2_500_000_000), ["running", "succeeded"])
        self.assertEqual(self.now, 2_500_000_000)
        self.job.execute.assert_called_once()

    def test_missing_admission_blocks_execution(self):
        self.assertEqual(self.run_owner(delay_ns=12_000_000_000), ["running", "unknown"])
        self.assertEqual(self.now, 10_000_000_000)
        self.job.execute.assert_not_called()

    def test_rejected_running_and_rejected_interruption(self):
        with self.assertLogs(owners.__name__, level="WARNING"):
            self.assertEqual(self.run_owner(reject=("running", "unknown")), ["running", "unknown"])
        self.job.execute.assert_not_called()

    def test_rejected_terminal_is_never_replayed(self):
        self.assertEqual(self.run_owner(reject=("succeeded",)), ["running", "succeeded", "unknown"])
        self.job.execute.assert_called_once()
        self.assertTrue(self.job.canceled.is_set())

    def test_wrong_command_cannot_authorize(self):
        self.assertEqual(self.run_owner(wrong_command=True), ["running", "unknown"])
        self.job.execute.assert_not_called()

    def test_wrong_status_cannot_authorize(self):
        self.assertEqual(self.run_owner(wrong_status=True), ["running", "unknown"])
        self.job.execute.assert_not_called()

    def test_cancel_during_admission(self):
        self.job.canceled.wait = lambda seconds: self.job.cancel()
        self.assertEqual(self.run_owner(delay_ns=2_000_000_000), ["running", "unknown"])
        self.job.execute.assert_not_called()


if __name__ == "__main__":
    unittest.main()
