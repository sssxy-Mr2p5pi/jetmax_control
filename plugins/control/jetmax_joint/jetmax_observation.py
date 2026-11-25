"""Normalize JetMax facts and measure a bounded, explicitly configured stop window.

The driver has no hardware sampling timestamp. Receipt ages below are host receipt
ages, never sensor ages. A passing window is a finite observation, not a promise
of permanent stillness. This module neither sends commands nor releases resources.
The caller must separately associate the stop write, action and hardware session.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from statistics import median
from typing import Any


ARM_JOINTS = frozenset({"arm_base", "arm_shoulder", "arm_elbow"})
JOINTS = ARM_JOINTS | {"gripper"}


def _finite(value: Any) -> bool:
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _time_ns(value: Any) -> int | None:
    if not isinstance(value, dict):
        return None
    sec, nano = value.get("sec"), value.get("nanosec")
    if type(sec) is not int or type(nano) is not int or sec < 0 or not 0 <= nano < 1_000_000_000:
        return None
    result = sec * 1_000_000_000 + nano
    return result if result > 0 else None


def _unknown(reason: str) -> dict:
    return {"state": "unknown", "reason": reason}


def _unsupported(reason: str) -> dict:
    return {"state": "unsupported", "reason": reason}


def normalize_joint_state(
    state: dict,
    *,
    source_epoch: str,
    received_monotonic_ns: int,
    now_monotonic_ns: int,
    max_age_ms: float,
) -> dict:
    """Convert a ROS JointState dictionary into finite, source-labelled facts.

    ``received_monotonic_ns`` is captured when this ROS message enters the local
    adapter, not when a consumer subsequently reads its cache. ``source_epoch``
    identifies the hardware process/session and must change on reconnect/restart.
    Source receipt age plus local cache age is a lower bound: unmeasured transport
    time and the sensor's internal sampling age are not reconstructed here.
    """
    if not isinstance(state, dict) or state.get("joint") not in JOINTS:
        raise ValueError("A known JetMax joint dictionary is required")
    if not isinstance(source_epoch, str) or not source_epoch.strip():
        raise ValueError("source_epoch is required")
    if not _finite(max_age_ms) or max_age_ms <= 0:
        raise ValueError("max_age_ms must be positive and finite")
    for name, value in (("received_monotonic_ns", received_monotonic_ns), ("now_monotonic_ns", now_monotonic_ns)):
        if type(value) is not int or value < 0:
            raise ValueError(f"{name} must be a nonnegative integer")

    joint = state["joint"]
    arm = joint in ARM_JOINTS
    stamp = _time_ns(state.get("received_at"))
    if stamp is None and "received_at" not in state:
        # Also accept the driver's pre-ROS snapshot shape, without guessing units.
        raw_stamp = state.get("received_wall_ns")
        stamp = raw_stamp if type(raw_stamp) is int and raw_stamp > 0 else None
    source_age = state.get("receipt_age_ms")
    reason = ""
    age, estimate = None, None
    if now_monotonic_ns < received_monotonic_ns:
        reason = "local_clock_regressed"
    elif not _finite(source_age) or source_age < 0 or source_age > received_monotonic_ns / 1_000_000:
        reason = "invalid_receipt_age"
    else:
        age = float(source_age) + (now_monotonic_ns - received_monotonic_ns) / 1_000_000
        estimate = received_monotonic_ns - round(source_age * 1_000_000)
        if estimate < 0:
            reason = "invalid_receipt_age"
            estimate = None
        elif stamp is None:
            reason = "missing_receipt_timestamp"
        elif age > max_age_ms:
            reason = "feedback_stale"
    raw = state.get("position_raw")
    if not reason and state.get("feedback_valid") is not True:
        reason = "feedback_invalid"
    if not reason and (type(raw) is not int or not -32768 <= raw <= 32767):
        reason = "invalid_position_raw"
    if not reason and state.get("error"):
        reason = "driver_error"
    valid = arm and not reason
    position = {"state": "measured", "value": raw, "unit": "raw"} if valid else _unknown(reason or "feedback_unavailable")
    if not arm:
        position = _unsupported("no_position_feedback")

    last_written = state.get("last_written_deg")
    command = ({"state": "command", "value": float(last_written), "unit": "pwm_deg"}
               if _finite(last_written) else _unknown("no_written_command"))
    if arm:
        command = _unsupported("not_pwm_joint")
    query = state.get("query_duration_ms")
    return {
        "schema": "jetmax.joint_observation.v1",
        "joint": joint,
        "session_id": state.get("session_id") if isinstance(state.get("session_id"), str) else None,
        "source_epoch": source_epoch,
        "backend": state.get("backend") if isinstance(state.get("backend"), str) else "unknown",
        "phase": state.get("phase") if isinstance(state.get("phase"), str) else "unknown",
        "goal_id": state.get("goal_id") if isinstance(state.get("goal_id"), str) else "",
        "stop_state": state.get("stop_state") if isinstance(state.get("stop_state"), str) else "unknown",
        "position_raw": position,
        "feedback_valid": valid,
        "feedback_reason": reason if arm else "no_position_feedback",
        "last_written_deg": command,
        "actual_opening_mm": _unsupported("no_opening_feedback"),
        "measured_angle_deg": _unsupported("no_calibrated_angle_feedback"),
        "command_written": state.get("command_written") is True,
        "receipt_timestamp_ns": stamp,
        "message_received_monotonic_ns": received_monotonic_ns,
        "evaluated_monotonic_ns": now_monotonic_ns,
        "estimated_receipt_monotonic_ns": estimate,
        "receipt_age_ms": age,
        "age_excludes_transport_delay": True,
        "sensor_timestamp_available": False,
        "sensor_data_age_ms": _unsupported("no_hardware_sampling_timestamp"),
        "query_duration_ms": float(query) if _finite(query) and query >= 0 else None,
        "physical_stop_confirmed": False,
    }


@dataclass(frozen=True)
class StopWindowPolicy:
    """All physical acceptance parameters are supplied explicitly by the caller."""

    window_ms: float
    min_span_ms: float
    max_sample_gap_ms: float
    max_receipt_age_ms: float
    range_raw: int
    drift_raw: float
    edge_ms: float
    min_samples: int = 2
    load: str = "unloaded"

    def __post_init__(self):
        for name in ("window_ms", "min_span_ms", "max_sample_gap_ms", "max_receipt_age_ms", "edge_ms"):
            value = getattr(self, name)
            if not _finite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        if self.min_span_ms > self.window_ms or 2 * self.edge_ms > self.min_span_ms:
            raise ValueError("Window/span/edge durations are inconsistent")
        if type(self.range_raw) is not int or self.range_raw < 0:
            raise ValueError("range_raw must be a nonnegative integer")
        if not _finite(self.drift_raw) or self.drift_raw < 0:
            raise ValueError("drift_raw must be nonnegative and finite")
        if type(self.min_samples) is not int or self.min_samples < 2:
            raise ValueError("min_samples must be at least two")
        if self.load not in {"unloaded", "loaded", "unknown"}:
            raise ValueError("Unknown load classification")


def unloaded_acceptance_policy() -> StopWindowPolicy:
    """2026-11-04 approved empty-arm observation, not loaded-operation approval."""
    return StopWindowPolicy(window_ms=3000, min_span_ms=2700, max_sample_gap_ms=200,
                            max_receipt_age_ms=200, range_raw=5, drift_raw=2, edge_ms=500)


class StopWindowObserver:
    """Collect independent host receipts after a known stop-observation start.

    Duplicate 20 Hz state publications are not new bus reads. A fault poisons this
    observation; the caller must explicitly start another observer to retry. The
    fixed observation window does not slide until a convenient stable subset is
    found. ``policy=None`` records facts only and can never qualify a stop.
    """

    def __init__(self, joint: str, source_epoch: str, started_monotonic_ns: int,
                 policy: StopWindowPolicy | None = None):
        if joint not in JOINTS or not isinstance(source_epoch, str) or not source_epoch.strip():
            raise ValueError("Known joint and source_epoch are required")
        if type(started_monotonic_ns) is not int or started_monotonic_ns < 0:
            raise ValueError("started_monotonic_ns must be nonnegative")
        self.joint, self.source_epoch, self.started_ns = joint, source_epoch, started_monotonic_ns
        self.policy = policy
        self._samples: list[tuple[int, int, int]] = []  # estimated local receipt, source receipt, raw
        self._last_message_ns: int | None = None
        self._last_now_ns = started_monotonic_ns
        self._reason = "physical_stop_unsupported" if joint == "gripper" else ""
        self.duplicates = 0
        self.excluded_before_start = 0

    def _reject(self, reason: str) -> bool:
        if not self._reason:
            self._reason = reason
        return False

    def ingest(self, observation: dict) -> bool:
        """Consume the exact output of ``normalize_joint_state``; never a ROS message."""
        if self._reason:
            return False
        if observation.get("schema") != "jetmax.joint_observation.v1":
            return self._reject("invalid_observation")
        if observation.get("joint") != self.joint:
            return self._reject("joint_changed")
        if observation.get("source_epoch") != self.source_epoch:
            return self._reject("source_epoch_changed")
        now = observation.get("evaluated_monotonic_ns")
        received = observation.get("message_received_monotonic_ns")
        if type(now) is not int or type(received) is not int or now < self._last_now_ns or now < received:
            return self._reject("local_clock_regressed")
        if self._last_message_ns is not None and received < self._last_message_ns:
            return self._reject("message_receive_time_regressed")
        self._last_message_ns, self._last_now_ns = received, now
        value = observation.get("position_raw", {})
        if observation.get("feedback_valid") is not True or value.get("state") != "measured" or type(value.get("value")) is not int:
            return self._reject(observation.get("feedback_reason") or "feedback_invalid")
        stamp = observation.get("receipt_timestamp_ns")
        estimate = observation.get("estimated_receipt_monotonic_ns")
        age = observation.get("receipt_age_ms")
        if type(stamp) is not int or stamp <= 0 or type(estimate) is not int or estimate < 0 or estimate > now or not _finite(age) or age < 0:
            return self._reject("invalid_receipt_timestamp")
        if self.policy and age > self.policy.max_receipt_age_ms:
            return self._reject("feedback_stale")
        if estimate < self.started_ns:
            self.excluded_before_start += 1
            return False
        if self._samples:
            last_estimate, last_stamp, last_value = self._samples[-1]
            if stamp < last_stamp:
                return self._reject("receipt_timestamp_regressed")
            if stamp == last_stamp:
                self.duplicates += 1
                if value["value"] != last_value:
                    return self._reject("duplicate_receipt_changed_value")
                # Republishing the same sample cannot reset its local freshness.
                if self.policy and (now - last_estimate) / 1_000_000 > self.policy.max_receipt_age_ms:
                    return self._reject("feedback_stale")
                return False
            if estimate <= last_estimate:
                return self._reject("receipt_time_not_advancing")
            gap = (estimate - last_estimate) / 1_000_000
        else:
            gap = (estimate - self.started_ns) / 1_000_000
        if self.policy and gap > self.policy.max_sample_gap_ms:
            return self._reject("feedback_gap")
        if self.policy and estimate > self.started_ns + round(self.policy.window_ms * 1_000_000):
            return False  # Later samples cannot fill gaps in the fixed observation window.
        if len(self._samples) >= 4096:
            return self._reject("sample_limit_exceeded")
        self._samples.append((estimate, stamp, value["value"]))
        return True

    def report(self, now_monotonic_ns: int) -> dict:
        """Return observation facts and an eligibility flag, never resource decisions."""
        if type(now_monotonic_ns) is not int or now_monotonic_ns < self._last_now_ns:
            self._reject("local_clock_regressed")
            now_monotonic_ns = self._last_now_ns
        self._last_now_ns = now_monotonic_ns
        samples, policy = self._samples, self.policy
        elapsed = (now_monotonic_ns - self.started_ns) / 1_000_000
        count = len(samples)
        span = (samples[-1][0] - samples[0][0]) / 1_000_000 if count else 0.0
        values = [row[2] for row in samples]
        spread = max(values) - min(values) if values else None
        gaps = [(b[0] - a[0]) / 1_000_000 for a, b in zip(samples, samples[1:])]
        age = (now_monotonic_ns - samples[-1][0]) / 1_000_000 if count else None
        first_median = last_median = drift = None
        if policy and samples:
            edge_ns = round(policy.edge_ms * 1_000_000)
            end_ns = self.started_ns + round(policy.window_ms * 1_000_000)
            first_values = [row[2] for row in samples if row[0] <= self.started_ns + edge_ns]
            last_values = [row[2] for row in samples if row[0] >= end_ns - edge_ns]
            first_median = median(first_values) if first_values else None
            last_median = median(last_values) if last_values else None
            if first_median is not None and last_median is not None:
                drift = abs(last_median - first_median)
        reasons = [self._reason] if self._reason else []
        if policy is None:
            reasons.append("policy_missing")
        else:
            if policy.load != "unloaded":
                reasons.append("load_not_approved")
            if not samples and elapsed > policy.max_sample_gap_ms:
                self._reject("feedback_gap")
            elif age is not None and age > policy.max_receipt_age_ms:
                self._reject("feedback_stale")
            if self._reason and self._reason not in reasons:
                reasons.append(self._reason)
            if elapsed < policy.window_ms:
                reasons.append("window_incomplete")
            if count < policy.min_samples:
                reasons.append("insufficient_samples")
            if span < policy.min_span_ms:
                reasons.append("insufficient_sample_span")
            if drift is None:
                reasons.append("insufficient_edge_samples")
            if spread is not None and spread > policy.range_raw:
                reasons.append("range_exceeded")
            if drift is not None and drift > policy.drift_raw:
                reasons.append("drift_exceeded")
        eligible = not reasons
        return {
            "schema": "jetmax.stop_window_observation.v1", "joint": self.joint,
            "source_epoch": self.source_epoch, "sample_count": count,
            "duplicate_count": self.duplicates, "excluded_before_start": self.excluded_before_start,
            "elapsed_ms": elapsed, "sample_span_ms": span, "range_raw": spread,
            "first_edge_median_raw": first_median, "last_edge_median_raw": last_median,
            "median_drift_raw": drift, "max_sample_gap_ms": max(gaps, default=None),
            "last_receipt_age_ms": age, "observed_stable": eligible,
            "eligible": eligible, "reasons": reasons,
            "scope": ({"load": policy.load, "window_ms": policy.window_ms, "range_raw": policy.range_raw}
                      if eligible and policy else None),
            "sensor_timestamp_available": False, "physical_stop_confirmed": False,
            "resource_release_performed": False,
        }
