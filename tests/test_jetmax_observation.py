"""Independent-receipt and invalid-state boundaries; no ROS or device access."""
from dataclasses import replace
import json
import unittest

from plugins.control.jetmax_joint.jetmax_observation import (
    StopWindowObserver, StopWindowPolicy, normalize_joint_state, unloaded_acceptance_policy,
)


START = 10_000_000_000


def state(t_ms=0, raw=500, **changes):
    stamp = 1_700_000_000_000_000_000 + round(t_ms * 1_000_000)
    result = {
        "joint": "arm_base", "backend": "fake", "phase": "idle", "goal_id": "a1",
        "received_at": {"sec": stamp // 1_000_000_000, "nanosec": stamp % 1_000_000_000},
        "feedback_valid": True, "position_raw": raw, "receipt_age_ms": 0.0,
        "query_duration_ms": 7.5, "last_written_deg": float("nan"),
        "target_deg": float("nan"), "measured_angle_deg": float("nan"),
        "sensor_timestamp_available": False, "stop_state": "stop_written_unconfirmed", "error": "",
    }
    result.update(changes)
    return result


def fact(t_ms=0, raw=500, *, at_ms=None, evaluated_ms=None, epoch="robot-1", **changes):
    at_ms = t_ms if at_ms is None else at_ms
    evaluated_ms = at_ms if evaluated_ms is None else evaluated_ms
    changes.setdefault("receipt_age_ms", at_ms - t_ms)
    return normalize_joint_state(state(t_ms, raw, **changes), source_epoch=epoch,
                                 received_monotonic_ns=START + round(at_ms * 1_000_000),
                                 now_monotonic_ns=START + round(evaluated_ms * 1_000_000), max_age_ms=200)


class NormalizeTests(unittest.TestCase):
    def test_raw_and_command_sources_remain_distinct_and_json_has_no_nan(self):
        arm = fact(10, raw=0)
        self.assertEqual(arm["position_raw"], {"state": "measured", "value": 0, "unit": "raw"})
        gripper = fact(10, joint="gripper", last_written_deg=75, command_written=True)
        self.assertFalse(gripper["feedback_valid"])
        self.assertEqual(gripper["position_raw"]["state"], "unsupported")
        self.assertEqual(gripper["last_written_deg"], {"state": "command", "value": 75.0, "unit": "pwm_deg"})
        self.assertEqual(gripper["actual_opening_mm"]["state"], "unsupported")
        self.assertFalse(gripper["sensor_timestamp_available"])
        self.assertFalse(gripper["physical_stop_confirmed"])
        json.dumps([arm, gripper], allow_nan=False)

    def test_monotonic_cache_age_is_added_to_source_receipt_age(self):
        fresh = fact(0, at_ms=30, evaluated_ms=200)
        self.assertTrue(fresh["feedback_valid"])
        self.assertEqual(fresh["receipt_age_ms"], 200)
        self.assertEqual(fresh["estimated_receipt_monotonic_ns"], START)
        self.assertFalse(fact(0, at_ms=30, evaluated_ms=200.001)["feedback_valid"])
        self.assertEqual(fact(0, at_ms=30, evaluated_ms=200.001)["feedback_reason"], "feedback_stale")
        self.assertTrue(fresh["age_excludes_transport_delay"])

    def test_invalid_or_nonfinite_feedback_does_not_become_measured_zero(self):
        cases = [dict(feedback_valid=False), dict(raw=float("nan")), dict(raw=True),
                 dict(raw=32768), dict(receipt_age_ms=-1), dict(receipt_age_ms=float("inf")),
                 dict(receipt_age_ms=1e308), dict(receipt_age_ms=10**400),
                 dict(received_at={"sec": 0, "nanosec": 0}),
                 dict(received_at={"sec": 1, "nanosec": 1_000_000_000}), dict(error="read failed")]
        for changes in cases:
            with self.subTest(changes=changes):
                item = fact(**changes)
                self.assertFalse(item["feedback_valid"])
                self.assertEqual(item["position_raw"]["state"], "unknown")
                self.assertNotIn("value", item["position_raw"])
                json.dumps(item, allow_nan=False)

    def test_regressed_local_time_and_unknown_pwm_remain_unknown(self):
        item = fact(10, evaluated_ms=9)
        self.assertEqual(item["feedback_reason"], "local_clock_regressed")
        item = fact(10, joint="gripper")
        self.assertEqual(item["last_written_deg"]["state"], "unknown")

    def test_configuration_requires_identity_and_finite_positive_age(self):
        args = dict(source_epoch="robot-1", received_monotonic_ns=START, now_monotonic_ns=START, max_age_ms=200)
        for changes in ({"source_epoch": ""}, {"max_age_ms": 0}, {"max_age_ms": float("nan")},
                        {"received_monotonic_ns": True}, {"now_monotonic_ns": -1}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                normalize_joint_state(state(), **(args | changes))


class StopWindowTests(unittest.TestCase):
    def observer(self, policy="approved", joint="arm_base"):
        return StopWindowObserver(joint, "robot-1", START,
                                  unloaded_acceptance_policy() if policy == "approved" else policy)

    def feed(self, observer, *, value=None, first=0, last=3000, interval=100):
        for t_ms in range(first, last + 1, interval):
            observer.ingest(fact(t_ms, raw=value(t_ms) if value else 500))

    def report(self, observer, t_ms=3000):
        return observer.report(START + round(t_ms * 1_000_000))

    def test_approved_empty_window_returns_only_facts_and_scope(self):
        observer = self.observer()
        self.feed(observer)
        result = self.report(observer)
        self.assertTrue(result["eligible"])
        self.assertEqual(result["sample_count"], 31)
        self.assertEqual(result["sample_span_ms"], 3000)
        self.assertEqual(result["scope"], {"load": "unloaded", "window_ms": 3000, "range_raw": 5})
        self.assertNotIn("stopped", result)
        self.assertFalse(result["physical_stop_confirmed"])
        self.assertFalse(result["resource_release_performed"])
        json.dumps(result, allow_nan=False)

    def test_duplicates_do_not_count_as_reads_or_extend_the_sample_span(self):
        observer = self.observer()
        for message_ms in range(0, 3001, 50):
            sample_ms = message_ms // 100 * 100
            observer.ingest(fact(sample_ms, at_ms=message_ms))
        result = self.report(observer)
        self.assertTrue(result["eligible"])
        self.assertEqual(result["sample_count"], 31)
        self.assertEqual(result["duplicate_count"], 30)
        stuck = self.observer()
        for message_ms in range(0, 501, 50):
            # Even if a bad publisher resets receipt_age, its identical identity
            # must not refresh a previously received sample.
            stuck.ingest(fact(0, at_ms=message_ms, receipt_age_ms=0))
        stuck_result = self.report(stuck, 500)
        self.assertFalse(stuck_result["eligible"])
        self.assertEqual(stuck_result["sample_count"], 1)
        self.assertIn("feedback_stale", stuck_result["reasons"])

    def test_duplicate_receipt_with_different_value_is_rejected(self):
        observer = self.observer()
        observer.ingest(fact(0))
        observer.ingest(fact(0, raw=501, at_ms=50))
        self.assertIn("duplicate_receipt_changed_value", self.report(observer, 50)["reasons"])

    def test_window_must_elapsed_and_span_threshold_is_independent(self):
        observer = self.observer()
        self.feed(observer, first=100, last=2800)
        self.assertIn("window_incomplete", self.report(observer, 2800)["reasons"])
        self.assertTrue(self.report(observer, 3000)["eligible"])  # 2700 ms span, 200 ms age.
        short = self.observer()
        self.feed(short, first=200, last=2800)
        self.assertIn("insufficient_sample_span", self.report(short)["reasons"])

    def test_boundary_range_and_drift_are_independent(self):
        passing = self.observer()
        self.feed(passing, value=lambda t: 505 if t == 1500 else (502 if t >= 2500 else 500))
        result = self.report(passing)
        self.assertTrue(result["eligible"])
        self.assertEqual(result["range_raw"], 5)
        self.assertEqual(result["median_drift_raw"], 2)
        spread = self.observer()
        self.feed(spread, value=lambda t: 506 if t == 1500 else 500)
        self.assertIn("range_exceeded", self.report(spread)["reasons"])
        drift = self.observer()
        self.feed(drift, value=lambda t: 503 if t >= 2000 else 500)
        self.assertIn("drift_exceeded", self.report(drift)["reasons"])

    def test_half_second_edges_are_anchored_to_the_fixed_window(self):
        observer = self.observer()
        self.feed(observer, first=100, last=2800,
                  value=lambda t: 505 if 2300 <= t < 2500 else (502 if t >= 2500 else 500))
        result = self.report(observer)
        self.assertEqual(result["first_edge_median_raw"], 500)
        self.assertEqual(result["last_edge_median_raw"], 502)
        self.assertEqual(result["median_drift_raw"], 2)
        self.assertTrue(result["eligible"])

    def test_late_samples_cannot_extend_the_fixed_window(self):
        observer = self.observer()
        self.feed(observer, first=200, last=2800)
        observer.ingest(fact(3001))
        result = self.report(observer, 3001)
        self.assertFalse(result["eligible"])
        self.assertEqual(result["sample_span_ms"], 2600)

    def test_gap_over_200_ms_invalidates_whole_window_and_does_not_auto_heal(self):
        observer = self.observer()
        observer.ingest(fact(0))
        observer.ingest(fact(201))
        for t_ms in range(300, 6001, 100):
            observer.ingest(fact(t_ms))
        self.assertIn("feedback_gap", self.report(observer, 6000)["reasons"])
        boundary = self.observer()
        self.feed(boundary, interval=200)
        self.assertTrue(self.report(boundary)["eligible"])

    def test_invalid_read_session_change_and_clock_regressions_are_latched(self):
        cases = [fact(100, feedback_valid=False), fact(100, epoch="robot-2"),
                 fact(-1, at_ms=100, receipt_age_ms=0), fact(100, at_ms=0, receipt_age_ms=0)]
        expected = ["feedback_invalid", "source_epoch_changed", "receipt_timestamp_regressed", "receipt_time_not_advancing"]
        for second, reason in zip(cases, expected):
            with self.subTest(reason=reason):
                observer = self.observer()
                observer.ingest(fact(0))
                observer.ingest(second)
                self.assertIn(reason, self.report(observer, 100)["reasons"])
        observer = self.observer()
        observer.ingest(fact(100))
        observer.ingest(fact(50))
        self.assertIn("local_clock_regressed", self.report(observer, 100)["reasons"])

    def test_no_samples_late_first_sample_and_stale_cached_result_do_not_pass(self):
        empty = self.observer()
        self.assertIn("feedback_gap", self.report(empty, 201)["reasons"])
        late = self.observer()
        late.ingest(fact(201))
        self.assertIn("feedback_gap", self.report(late, 201)["reasons"])
        stale = self.observer()
        self.feed(stale)
        self.assertTrue(self.report(stale)["eligible"])
        self.assertIn("feedback_stale", self.report(stale, 3201)["reasons"])

    def test_cached_sample_before_stop_cannot_count_in_stop_window(self):
        observer = self.observer()
        observer.ingest(fact(-100, at_ms=0))
        self.feed(observer, first=100)
        result = self.report(observer)
        self.assertTrue(result["eligible"])
        self.assertEqual(result["excluded_before_start"], 1)
        self.assertEqual(result["sample_count"], 30)

    def test_unapproved_missing_loaded_and_gripper_policies_never_release(self):
        for policy in (None, replace(unloaded_acceptance_policy(), load="loaded"),
                       replace(unloaded_acceptance_policy(), load="unknown")):
            with self.subTest(policy=policy):
                observer = self.observer(policy)
                self.feed(observer)
                result = self.report(observer)
                self.assertFalse(result["eligible"])
                self.assertIsNone(result["scope"])
        gripper = self.observer(joint="gripper")
        gripper.ingest(fact(0, joint="gripper", last_written_deg=75))
        self.assertIn("physical_stop_unsupported", self.report(gripper)["reasons"])

    def test_parameters_are_validated_without_hard_coded_release_thresholds(self):
        baseline = unloaded_acceptance_policy()
        for change in ({"window_ms": 0}, {"min_span_ms": 3001}, {"edge_ms": 2000},
                       {"range_raw": True}, {"drift_raw": float("nan")}, {"max_sample_gap_ms": -1},
                       {"min_samples": 1}, {"load": "assumed_empty"}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                replace(baseline, **change)
        stricter = self.observer(replace(baseline, range_raw=0))
        self.feed(stricter, value=lambda t: 501 if t == 1500 else 500)
        self.assertIn("range_exceeded", self.report(stricter)["reasons"])


if __name__ == "__main__":
    unittest.main()
