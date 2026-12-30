"""EX joint action owner. ROS clients and executors belong to the environment.

No hardware imports, automatic homing, command replay or inferred gripper feedback.
"""
from __future__ import annotations

import copy
import math
import threading
import time
from time import time as wall_time
from collections import deque
from dataclasses import dataclass

from astrbot_ex.core.actions.ledger import StopEvidence
from astrbot_ex.core.actions.models import ActionCommand
from .jetmax_observation import (
    normalize_joint_state, StopWindowObserver, unloaded_acceptance_policy, _time_ns,
)

JOINTS = ('arm_base', 'arm_shoulder', 'arm_elbow', 'gripper')
ACTION_IDS = {j: f'jetmax_joint.{j}.move_raw.v1' for j in JOINTS[:3]}
ACTION_IDS['gripper'] = 'jetmax_joint.gripper.set_angle.v1'
STATE_FIELDS = ('joint', 'backend', 'phase', 'goal_id', 'control_enabled',
                'motion_configured', 'feedback_valid', 'position_raw', 'receipt_age_ms',
                'query_duration_ms', 'sensor_timestamp_available', 'command_written',
                'target_raw', 'target_deg', 'last_written_deg', 'measured_angle_valid',
                'measured_angle_deg', 'stop_state', 'physical_stop_confirmed', 'error')


def state_dict(message):
    if isinstance(message, dict):
        return copy.deepcopy(message)
    result = {key: getattr(message, key) for key in STATE_FIELDS}
    result['session_id'] = getattr(message, 'session_id', '')
    for key in ('tolerance_raw', 'write_started_ns', 'write_finished_ns'):
        if hasattr(message, key):
            result[key] = getattr(message, key)
    for key in ('published_at', 'received_at'):
        stamp = getattr(message, key)
        result[key] = {'sec': stamp.sec, 'nanosec': stamp.nanosec}
    return result


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def valid_session_id(value):
    return (isinstance(value, str) and len(value) == 32
            and all(c in '0123456789abcdef' for c in value))


@dataclass
class Execution:
    command: dict
    joint: str
    target: float
    source_epoch: str
    deadline_ns: int
    session_id: str = ''
    op: object = None
    cancel_reason: str = ''
    external_cancel: bool = False
    stop_requested_ns: int = 0
    stop_window: object = None
    proof: object = None
    observation: dict = None
    terminal: str = ''
    report_future: object = None
    report_error: str = ''
    running_reported: bool = False


class LatestTelemetry:
    """One pending message per axis. TopicBus listeners may block or call back into EX."""
    def __init__(self, bus):
        self.bus = bus
        self.condition = threading.Condition()
        self.pending = {}
        self.closed = False
        self.failures = 0
        self.thread = threading.Thread(target=self.run, name="jetmax-telemetry", daemon=True)
        self.thread.start()

    def submit(self, joint, seq, state):
        with self.condition:
            if not self.closed:
                self.pending[joint] = (seq, state, wall_time())
                self.condition.notify()

    def run(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.pending)
                if self.closed:
                    return
                joint = next(iter(self.pending))
                seq, state, stamp = self.pending.pop(joint)
            # A repeat can have a recent ROS delivery but an old encoder read.
            # The PWM channel only reports commands, never an encoder sample.
            received = state["message_received_monotonic_ns"]
            measured = state.get("estimated_receipt_monotonic_ns") if joint != "gripper" else None
            elapsed = time.monotonic_ns() - (measured if measured is not None else received)
            remaining = 200 - (elapsed + 999_999) // 1_000_000
            if elapsed < 0 or remaining <= 0:
                continue
            try:
                self.bus.publish_payload("jetmax_joint." + joint + ".state", timestamp=stamp,
                                         source="jetmax_joint", payload=state, seq=seq, ttl_ms=remaining)
            except Exception:
                self.failures += 1

    def close(self):
        with self.condition:
            self.closed = True
            self.pending.clear()
            self.condition.notify()
        self.thread.join(timeout=.1)


class JetMaxJointPlugin:
    """Finite joint goals. Uncertain records remain fenced until reconciled."""
    def __init__(self, context):
        self.context = context
        self.lock = threading.RLock()
        self.config = copy.deepcopy(context.config.get('joint_control', {}))
        self.backend = self.config.get('backend', 'real')
        if self.backend not in ('real', 'fake'):
            raise ValueError('joint_control.backend must be real or fake')
        self.enabled = self.config.get('enabled', False)
        if type(self.enabled) is not bool:
            raise ValueError('joint_control.enabled must be boolean')
        self.load = self.config.get('load', 'unknown')
        if self.load not in ('unknown', 'unloaded', 'loaded'):
            raise ValueError('joint_control.load must be unknown, unloaded or loaded')
        self.limits = self.config.get('limits', {})
        for joint, limits in self.limits.items():
            if joint not in JOINTS:
                raise ValueError('unknown joint limit')
            if limits is None:
                continue
            top = 90 if joint == 'gripper' else 1000
            if (not isinstance(limits, list) or len(limits) != 2
                    or any(type(v) is not int or not 0 <= v <= top for v in limits)
                    or limits[0] >= limits[1]):
                raise ValueError('limits must be an ordered pair of integer raw ticks/PWM degrees')
        self.clients = ({j: context.ros.action_client(j + '_move') for j in JOINTS}
                        if callable(getattr(context.ros, 'action_client', None)) else {})
        self.inboxes = {j: context.ros.subscribe(j + '_state') for j in JOINTS}
        self.states = {}
        self.active = {}
        self.fault = ''
        self.history = deque(maxlen=32)
        self.seen = deque(maxlen=256)
        self.gripper_baseline = None
        self.observation_seq = {j: 0 for j in JOINTS}
        self.telemetry = None
        self.cache_generation = time.monotonic_ns()
        self._accept_since_ns = 0
        self._control_cut = (None, {}, self.cache_generation)
        self.driver_session_id = None
        self.retired_sessions = set()
        # Per-axis duplicate guards survive a rebind, never supply a control reading.
        self._last_encoder = {}

    def jetmax_port_facts(self, action_id):
        entry = self.context.control_extension("jetmax").runtime.catalog().actions[action_id]
        return self.jetmax_port_facts_for_entry(entry)

    def jetmax_port_facts_for_entry(self, entry):
        from .controlled import port_facts
        return port_facts(self.context, entry, self.enabled,
                          {j + "_move": client for j, client in self.clients.items()})

    def evaluate_step(self, binding, reading, physical):
        action = binding["action_id"]
        joint = next((j for j,aid in ACTION_IDS.items() if aid == action),None)
        state = reading.snapshot.get("joints",{}).get(joint,{})
        measured = state.get("position_raw") or {}
        tolerance = state.get("tolerance_raw")
        if isinstance(tolerance,dict):
            tolerance = tolerance.get("value")
        configured = physical.get("verification_profile",{}).get("arm_raw",{}).get("tolerance_raw")
        checks = {}
        if (joint != "gripper" and state.get("feedback_valid") is True and measured.get("state")=="measured"
                and type(tolerance) is int and tolerance>=0 and finite(configured) and configured>=0):
            checks["fresh_joint_measurement"] = True
            checks["target_within_tolerance"] = abs(measured["value"]-binding["params"]["target_raw"])<=min(configured,tolerance)
        if joint == "gripper" and state.get("abi_status") == "fields_valid":
            written = state.get("last_written_deg") or {}
            target = physical.get("details",{}).get("commanded_target")
            if written.get("state") == "command" and type(target) in (int,float):
                checks["command_written"] = state.get("command_written") is True
                checks["pwm_command_matches"] = written.get("value") == round(target)
        return dict(terminal_event_id=physical["event_id"],checks=checks)

    def _state(self, joint, now=None):
        item = self.states.get(joint)
        if item is None:
            return None
        raw, received, epoch = item
        now = time.monotonic_ns() if now is None else now
        return normalize_joint_state(raw, source_epoch=epoch,
                                     received_monotonic_ns=received,
                                     now_monotonic_ns=now, max_age_ms=200)

    def _fresh(self, joint, now):
        item = self.states.get(joint)
        if item is None:
            return False
        raw, received, _ = item
        elapsed = (now - received) / 1_000_000
        if not 0 <= elapsed <= 200 or raw.get('backend') != self.backend:
            return False
        if (not valid_session_id(raw.get('session_id'))
                or raw['session_id'] != self.driver_session_id):
            return False
        if joint == 'gripper':
            return True
        return self._state(joint, now)['feedback_valid'] is True

    def capture_control_observation(self, *, joint_max_age_ms=None):
        """Copy one local receive cut. A missing axis never invalidates its neighbours."""
        # The actor replaces this tuple after draining the per-axis inboxes.
        # No actor lock or callback is allowed under EX decision/dispatch locks.
        limit = 200 if joint_max_age_ms is None else joint_max_age_ms
        if type(limit) is not int or not 1 <= limit <= 500:
            raise ValueError("invalid_joint_observation_age")
        session, records, generation = self._control_cut
        if not session or not records:
            return None
        now = time.monotonic_ns()
        sources, joints, receipts = {}, {}, {}
        for joint in JOINTS:
            port = 'joint_' + joint.removeprefix('arm_')
            # A PWM joint has no encoder. Its command state never inherits a longer encoder budget.
            ttl = 200 if joint == 'gripper' else limit
            source = sources[port] = dict(status='missing', fresh_limit_ms=ttl,
                                          sensor_origin=self.backend, source_epoch=None)
            if joint not in records:
                continue
            raw, stamp, epoch = records[joint]
            if raw.get('session_id') != session or raw.get('backend') != self.backend:
                continue
            state = normalize_joint_state(raw, source_epoch=epoch, received_monotonic_ns=stamp,
                                          now_monotonic_ns=now, max_age_ms=ttl)
            issues = []
            for field in ('motion_configured', 'control_enabled'):
                if type(raw.get(field)) is not bool:
                    issues.append(field)
                state[field] = raw.get(field) is True
            for field in ('tolerance_raw', 'write_started_ns', 'write_finished_ns'):
                value = raw.get(field)
                if field == "tolerance_raw" and type(value) is int and value == -1 and joint == "gripper":
                    value = None
                elif type(value) is not int or value < 0:
                    issues.append(field)
                    value = None
                state[field] = value
            start, end = state["write_started_ns"], state["write_finished_ns"]
            if start is not None and end is not None and ((start == 0) != (end == 0) or end < start):
                issues.append("write_interval")
            state["sensor_origin"] = self.backend
            state["feedback_seq"] = raw.get("_feedback_seq", 0)
            state.update(abi_status='schema_mismatch' if issues else 'fields_valid', abi_issues=issues,
                         source_feedback_valid=raw.get('feedback_valid') is True,
                         error=str(raw.get('error', '')))
            age = (now - stamp) / 1e6
            if joint != 'gripper' and state['receipt_age_ms'] is not None:
                age = state['receipt_age_ms']
            status = 'ok'
            if not 0 <= age <= ttl:
                status = 'stale'
            elif raw.get('error') or issues or (joint != 'gripper' and not state['feedback_valid']):
                status = 'invalid'
            source.update(status=status, age_ms=age, source_epoch=epoch)
            joints[joint] = state
            if status == 'ok':
                receipts[port] = stamp
        snapshot = dict(sources=sources, joints=joints, cameras={}, conditions={}, chassis={}, navigation={})
        return dict(snapshot=snapshot, session=session, generation=generation,
                    received_monotonic_ns=receipts, images={})

    def read_view_source(self, output):
        if output not in JOINTS:
            return None
        sample = self.capture_control_observation()
        port = "joint_" + output.removeprefix("arm_")
        if not sample or port not in sample["received_monotonic_ns"]:
            return None
        row = sample['snapshot']['joints'][output]
        # These are direct view samples, so no TopicBus age policy is applied.
        stamp = (row['message_received_monotonic_ns'] if output == 'gripper'
                 else row['estimated_receipt_monotonic_ns'])
        return dict(data=row, source_epoch=row['source_epoch'], frame=str(stamp), received_ns=stamp)

    def joint_availability(self):
        """Copy local feedback health without waiting on a ROS client or actor."""
        with self.lock:
            now = time.monotonic_ns()
            result = {}
            for name in JOINTS:
                record = self.states.get(name)
                raw = record[0] if record else {}
                age = (now - record[1]) / 1e6 if record else None
                if name != "gripper" and age is not None and finite(raw.get("receipt_age_ms")):
                    age += max(0, raw["receipt_age_ms"])
                if not self.enabled:
                    reason = "plugin_read_only"
                elif self.fault:
                    reason = "driver_fault"
                elif not self.limits.get(name):
                    reason = "missing_limits"
                elif not record:
                    reason = "missing"
                elif age > 200:
                    reason = "stale"
                elif not raw.get("control_enabled") or not raw.get("motion_configured"):
                    reason = "driver_read_only"
                elif raw.get("error") or not self._fresh(name, now):
                    reason = "feedback_invalid"
                elif name in self.active or raw.get("phase") != "idle":
                    reason = "busy"
                else:
                    reason = ""
                result[name] = dict(reason=reason, age_ms=round(age) if age is not None else None,
                                    limits=self.limits.get(name))
            return result

    def status(self):
        with self.lock:
            return {'enabled': self.enabled, 'backend': self.backend, 'load': self.load,
                    'session_fault': self.fault,
                    'states': {j: self._state(j) for j in JOINTS},
                    'active': {j: {'command_id': e.command['command_id'],
                                  'ros_goal_id': e.op.snapshot().get('goal_id') if e.op else None,
                                  'cancel_reason': e.cancel_reason, 'terminal': e.terminal,
                                  'report_error': e.report_error} for j, e in self.active.items()},
                    'history': list(self.history), 'measured_gripper_opening_available': False}

    def on_action_command(self, raw):
        command = ActionCommand.parse(raw.to_dict() if isinstance(raw, ActionCommand) else raw).to_dict()
        joint = next((j for j, name in ACTION_IDS.items() if name == command['action_id']), None)
        if joint is None or command['operation'] != 'start':
            return {'status': 'rejected', 'reason': 'unsupported_joint_action'}
        with self.lock:
            now = time.monotonic_ns()
            if (not self.enabled or self.fault or joint in self.active
                    or command['command_id'] in self.seen):
                return {'status': 'rejected', 'reason': 'disabled_busy_faulted_or_duplicate'}
            if joint not in self.clients or not callable(getattr(self.context.actions,"request_parent_authorization",None)):
                return {"status":"rejected","reason":"controlled_action_unavailable"}
            if self.backend == "real":
                try:
                    self.context.execution_context("jetmax", command)["check_handoff"]()
                except (ValueError, LookupError, RuntimeError, AttributeError) as exc:
                    return {"status":"rejected", "reason":str(exc)[:128]}
            if not self._fresh(joint, now):
                return {'status': 'rejected', 'reason': 'state_unavailable_or_stale'}
            state, _, epoch = self.states[joint]
            if (state.get('control_enabled') is not True or state.get('motion_configured') is not True
                    or state.get('phase') != 'idle' or state.get('error')):
                return {'status': 'rejected', 'reason': 'hardware_not_ready'}
            params = command['params']
            if joint == 'gripper':
                mode = params.get('mode')
                field = 'target_deg' if mode == 'absolute' else 'delta_deg'
                if (mode not in ('absolute', 'delta') or set(params) != {'mode', field}
                        or type(params[field]) is not int):
                    return {'status': 'rejected', 'reason': 'invalid_gripper_parameters'}
                if mode == 'delta':
                    if (not -90 <= params[field] <= 90 or self.gripper_baseline is None
                            or self.gripper_baseline[1] != epoch):
                        return {'status': 'rejected', 'reason': 'gripper_baseline_unknown'}
                    target = self.gripper_baseline[0] + params[field]
                else:
                    target = params[field]
            else:
                if (set(params) != {'target_raw', 'duration_ms'}
                        or type(params['target_raw']) is not int
                        or type(params['duration_ms']) is not int
                        or not 10 <= params['duration_ms'] <= 30000
                        or params['duration_ms'] >= command['lease_ms']):
                    return {'status': 'rejected', 'reason': 'invalid_raw_target_or_duration'}
                target = params['target_raw']
            limits = self.limits.get(joint)
            if limits is None or not limits[0] <= target <= limits[1]:
                return {'status': 'rejected', 'reason': 'motion_limits_missing_or_exceeded'}
            self.seen.append(command['command_id'])
            self.active[joint] = Execution(command, joint, target, epoch,
                                          now + command['lease_ms'] * 1_000_000,
                                          session_id=state['session_id'])
            return 'accepted'

    def _request_stop(self, entry, reason, *, external=False):
        if entry.terminal:
            return
        if not entry.cancel_reason:
            entry.cancel_reason = str(reason)[:128]
            entry.stop_requested_ns = time.monotonic_ns()
        entry.external_cancel |= external
        if entry.op is not None:
            entry.op.cancel()

    def on_action_cancel(self, command_id, reason):
        with self.lock:
            for entry in self.active.values():
                if entry.command['command_id'] == command_id:
                    self._request_stop(entry, reason, external=True)
                    return 'requested'
        return {'status': 'not_active'}

    def _invalidate_feedback(self):
        # A queued pre-switch packet cannot repopulate the new control snapshot.
        self._accept_since_ns = time.monotonic_ns()
        self.cache_generation = max(self.cache_generation + 1, self._accept_since_ns)
        self._control_cut = (None, {}, self.cache_generation)
        self.states.clear()
        self.gripper_baseline = None
        if self.telemetry is not None:
            with self.telemetry.condition:
                self.telemetry.pending.clear()

    def on_runtime_stop(self, reason='runtime_stop'):
        with self.lock:
            for entry in self.active.values():
                self._request_stop(entry, reason)
            self._invalidate_feedback()

    def on_environment_deactivating(self, *args, **kwargs):
        with self.lock:
            for entry in self.active.values():
                self._request_stop(entry, 'environment_deactivating')
            self._invalidate_feedback()

    def on_unload(self):
        if self.active:
            raise RuntimeError('joint_actions_require_stop_reconciliation')
        self._invalidate_feedback()
        if self.telemetry is not None:
            self.telemetry.close()
            self.telemetry = None

    def _report(self, entry, status, reason='', *, observation=None):
        if entry.terminal:
            return
        snap = entry.op.snapshot() if entry.op else {}
        details = {'joint': entry.joint, 'ros_goal_id': snap.get('goal_id'),
                   'ros_result_status': snap.get('result_status'),
                   'source_epoch': entry.source_epoch, 'result_scope': 'joint_control',
                   'task_success_verified': False, 'physical_stop_confirmed': False,
                   'cancel_requested_monotonic_ns': entry.stop_requested_ns or None,
                   'observation': observation or self._state(entry.joint)}
        details['commanded_target'] = entry.target
        details['verification_sources'] = ['joint_' + entry.joint.removeprefix('arm_')]
        if entry.observation is not None:
            details['stop_window'] = entry.observation
        if status != 'running':
            entry.terminal = status
        try:
            entry.report_future = self.context.actions.report(
                entry.command['command_id'], status, reason_code=reason[:128],
                details=details, stop_evidence=entry.proof)
        except Exception as exc:
            entry.report_error = type(exc).__name__ + ':' + str(exc)[:200]

    def _finish_reports(self):
        for joint, entry in list(self.active.items()):
            future = entry.report_future
            if not entry.terminal or future is None or not future.done():
                continue
            try:
                result = future.result()
                committed = getattr(result, 'status', entry.terminal)
                if committed != entry.terminal:
                    entry.terminal = committed
                    entry.report_error = 'ledger_terminal_preserved; operator_review_required'
                if getattr(result, 'held_resources', ()):
                    continue
                if entry.terminal in ('unknown', 'timed_out'):
                    continue
            except Exception as exc:
                entry.report_error = type(exc).__name__ + ':' + str(exc)[:200]
                continue
            self.history.append({'command_id': entry.command['command_id'], 'joint': joint,
                                 'status': entry.terminal, 'ros_goal_id': entry.op.snapshot().get('goal_id') if entry.op else None})
            del self.active[joint]

    def pending_stop_proof(self, command_id):
        with self.lock:
            for entry in self.active.values():
                if entry.command['command_id'] == command_id and entry.proof:
                    return {'proof': entry.proof.to_dict(), 'joint': entry.joint,
                            'observation': copy.deepcopy(entry.observation)}
        return None

    def acknowledge_reconciled_stop(self, command_id, status):
        """Trusted composition only, AFTER ledger reconcile and operator review.

        Shared transport faults require rebuilding the session; this hook never
        clears them, never changes old terminal records and never replays a goal.
        """
        if status not in ('unknown', 'failed', 'timed_out'):
            raise ValueError('immutable_terminal_required')
        with self.lock:
            for joint, entry in list(self.active.items()):
                if entry.command['command_id'] == command_id:
                    if entry.proof is None or self.fault:
                        raise RuntimeError('stop_unproved_or_shared_session_fault')
                    self.history.append({'command_id': command_id, 'joint': joint,
                                         'status': status, 'reconciled': True})
                    del self.active[joint]

    def _shared_fault(self, reason):
        self.fault = self.fault or reason
        self.gripper_baseline = None
        for entry in self.active.values():
            self._request_stop(entry, reason)
            self._report(entry, 'unknown', reason)

    def _receive_states(self, now):
        for joint, inbox in self.inboxes.items():
            for _ in range(32):
                packet = inbox.get_nowait()
                if packet is None:
                    break
                try:
                    if packet.received_monotonic_ns < self._accept_since_ns:
                        continue
                    raw = state_dict(packet.message)
                    if raw.get('joint') != joint or raw.get('backend') != self.backend:
                        raise ValueError('unexpected_joint_or_backend')
                    publisher = getattr(packet, 'source_id', None)
                    # Humble may omit MessageInfo. Explicit source ambiguity is
                    # never equivalent to a missing GID on a single-driver bus.
                    if publisher in ("ambiguous_publisher", "publisher_unknown"):
                        raise ValueError('unresolved_joint_publisher')
                    raw['_publisher_id'] = publisher
                    session_id = raw.get('session_id', '')
                    if valid_session_id(session_id):
                        if session_id in self.retired_sessions:
                            continue
                        if self.driver_session_id and session_id != self.driver_session_id:
                            self.retired_sessions.add(self.driver_session_id)
                            self.states.clear()
                            self._last_encoder.clear()
                            if self.telemetry is not None:
                                with self.telemetry.condition:
                                    self.telemetry.pending.clear()
                            self.gripper_baseline = None
                            if self.active:
                                self._shared_fault('driver_session_changed')
                        self.driver_session_id = session_id
                    epoch = f'{session_id}:{packet.generation}:{packet.binding_generation}:{publisher or "gid_unavailable"}'
                    old = self.states.get(joint)
                    if old and old[2] != epoch:
                        self.gripper_baseline = None
                        entry = self.active.get(joint)
                        if entry:
                            self._request_stop(entry, 'state_generation_changed')
                            self._report(entry, 'unknown', 'state_generation_changed')
                    # Re-publishing a cached encoder sample cannot reset its age.
                    anchor = self._last_encoder.get(joint) if joint != "gripper" else old
                    previous = anchor[0] if anchor and anchor[0].get("session_id") == session_id else {}
                    stamp = _time_ns(raw.get("received_at"))
                    last = _time_ns(previous.get("received_at"))
                    if joint != "gripper" and stamp and last and stamp < last:
                        continue
                    raw["_feedback_seq"] = previous.get("_feedback_seq", 0) + int(bool(stamp and stamp != last))
                    if joint != "gripper" and stamp and stamp == last:
                        if (raw.get("position_raw") != previous.get("position_raw")
                                or previous.get("feedback_valid") is not True):
                            raw["feedback_valid"] = False
                        age, prior = raw.get("receipt_age_ms"), previous.get("receipt_age_ms")
                        if finite(age) and age >= 0 and finite(prior) and prior >= 0:
                            raw["receipt_age_ms"] = max(age, prior + (packet.received_monotonic_ns - anchor[1])/1e6)
                        else:
                            raw["feedback_valid"] = False
                    if joint != "gripper" and stamp and valid_session_id(session_id):
                        self._last_encoder[joint] = raw, packet.received_monotonic_ns
                    self.states[joint] = (raw, packet.received_monotonic_ns, epoch)
                    normalized = self._state(joint, time.monotonic_ns())
                    self.observation_seq[joint] += 1
                    if self.telemetry is not None:
                        self.telemetry.submit(joint, self.observation_seq[joint], normalized)
                    if joint == 'gripper' and self.gripper_baseline is not None:
                        last = raw.get('last_written_deg')
                        if (not finite(last) or last != self.gripper_baseline[0]
                                or epoch != self.gripper_baseline[1]):
                            self.gripper_baseline = None
                    if raw.get('error') and raw.get('control_enabled') is False:
                        self._shared_fault('shared_hardware_fault')
                    entry = self.active.get(joint)
                    if entry and entry.stop_window is not None:
                        if (raw.get('goal_id') != entry.op.snapshot()['goal_id']
                                or raw.get('stop_state') != 'stop_written_unconfirmed'):
                            self._report(entry, 'unknown', 'stop_observation_identity_changed')
                        else:
                            entry.stop_window.ingest(normalized)
                except Exception as exc:
                    self.states.pop(joint, None)
                    entry = self.active.get(joint)
                    if entry:
                        self._request_stop(entry, 'invalid_joint_state')

    def _stop_result(self, entry, raw, now):
        state = raw.get('stop_state')
        if state == 'write_failed':
            self._shared_fault('STOP_WRITE_FAILED')
            return
        if state == 'withdrawn_before_write':
            entry.proof = StopEvidence(entry.command['command_id'], True, 'command_withdrawn',
                                       entry.op.snapshot()['goal_id'])
            self._report(entry, 'canceled' if entry.external_cancel else 'failed', entry.cancel_reason)
            return
        if entry.joint == 'gripper':
            self.gripper_baseline = None
            self._report(entry, 'unknown', 'PWM_STOP_UNSUPPORTED')
            return
        if state != 'stop_written_unconfirmed':
            return
        if self.load != 'unloaded':
            self._report(entry, 'unknown', 'STOP_LOAD_UNVERIFIED')
            return
        if entry.stop_window is None:
            entry.stop_window = StopWindowObserver(
                entry.joint, entry.source_epoch, now, policy=unloaded_acceptance_policy())
        report = entry.stop_window.report(now)
        entry.observation = report
        if report.get('eligible'):
            reference = entry.op.snapshot()['goal_id']
            entry.proof = StopEvidence(entry.command['command_id'], True, 'stop_window', reference, report['scope'])
            self._report(entry, 'canceled' if entry.external_cancel else 'failed',
                         entry.cancel_reason, observation=self._state(entry.joint, now))

    def _step(self, entry, now):
        if entry.terminal:
            return
        if now >= entry.deadline_ns and not entry.cancel_reason:
            self._request_stop(entry, 'action_deadline')
        if entry.op is None:
            if entry.cancel_reason:
                entry.proof = StopEvidence(entry.command['command_id'], True,
                                           'no_command_submitted', 'admission:' + entry.command['command_id'])
                self._report(entry, 'canceled' if entry.external_cancel else 'failed', entry.cancel_reason)
                return
            if not self._fresh(entry.joint, now) or self.states[entry.joint][2] != entry.source_epoch:
                self._request_stop(entry, 'state_changed_before_submit')
                return
            client = self.clients[entry.joint]
            try:
                goal = client.new_goal()
                if entry.joint == 'gripper':
                    goal.target_deg = float(entry.target)
                else:
                    goal.target_raw = entry.target
                    goal.duration_ms = entry.command['params']['duration_ms']
                from .controlled import send_segment
                entry.op = send_segment(self.context, client, entry.command["command_id"],
                                        entry.joint + "_move", "joint-1", goal, entry.deadline_ns)
            except Exception:
                # A native call may already have crossed the transport boundary.
                self._report(entry, 'unknown', 'goal_submission_uncertain')
                return
        snap = entry.op.snapshot()
        if (snap.get('submitted') is False
                and snap['state'] in ('canceled', 'rejected', 'expired', 'unavailable')):
            entry.proof = StopEvidence(entry.command['command_id'], True,
                                       'no_command_submitted', snap['goal_id'])
            self._report(entry, 'canceled' if entry.external_cancel else 'failed',
                         entry.cancel_reason or 'goal_not_submitted')
            return
        if snap['state'] in ('unknown', 'unavailable', 'expired'):
            self._request_stop(entry, 'ros_' + snap['state'])
            self._report(entry, 'unknown', 'ros_' + snap['state'])
            return
        if snap['state'] == 'rejected' and snap.get('accepted') is False:
            entry.proof = StopEvidence(entry.command['command_id'], True, 'ros_goal_rejected',
                                       snap['goal_id'])
            self._report(entry, 'failed', 'hardware_goal_rejected')
            return
        if snap.get('accepted') is True and not entry.running_reported:
            self._report(entry, 'running')
            entry.running_reported = True
        body = entry.op.result()
        if body is not None:
            if snap.get("result_status") == 4 and snap.get("durable_outcome") != "succeeded":
                if now >= entry.deadline_ns:
                    self._report(entry, 'unknown', 'durable_result_unavailable')
                return
            final = state_dict(body.final_state)
            if (final.get('goal_id') != snap['goal_id'] or final.get('joint') != entry.joint
                    or final.get('session_id') != entry.session_id):
                self._report(entry, 'unknown', 'result_identity_mismatch')
                return
            outcome = body.outcome
            if outcome == 'io_error' or final.get('stop_state') == 'write_failed':
                self._shared_fault('shared_hardware_fault')
                return
            if outcome == 'command_written' and entry.joint == 'gripper' and snap.get('result_status') == 4:
                written = final.get('last_written_deg')
                if not finite(written) or written != round(entry.target) or final.get('command_written') is not True:
                    self._report(entry, 'unknown', 'gripper_write_result_invalid')
                else:
                    self.gripper_baseline = (written, entry.source_epoch)
                    self._report(entry, 'succeeded', 'command_written')
                return
            if outcome == 'target_observed' and snap.get('result_status') == 4 and not entry.cancel_reason:
                final_age = final.get('receipt_age_ms')
                if (final.get('target_raw') != entry.target or final.get('command_written') is not True
                        or final.get('backend') != self.backend):
                    self._report(entry, 'unknown', 'arm_result_invalid')
                    return
                if (final.get('feedback_valid') is not True or not finite(final_age)
                        or not 0 <= final_age <= 200 or not self._fresh(entry.joint, now)):
                    self._request_stop(entry, 'final_feedback_stale')
                else:
                    self._report(entry, 'succeeded', 'target_observed')
                    return
            if not entry.cancel_reason:
                self._request_stop(entry, outcome or 'hardware_result_unknown')
            self._stop_result(entry, final, now)
        if entry.terminal:
            return
        if not self._fresh(entry.joint, now) and not entry.cancel_reason:
            self._request_stop(entry, 'feedback_lost')
        if entry.cancel_reason:
            item = self.states.get(entry.joint)
            if item and item[0].get('goal_id') == snap['goal_id'] and self._fresh(entry.joint, now):
                self._stop_result(entry, item[0], now)
            if not entry.terminal and now - entry.stop_requested_ns > 4_500_000_000:
                self._report(entry, 'unknown', 'STOP_UNCONFIRMED')

    def on_worker_step(self):
        with self.lock:
            now = time.monotonic_ns()
            if self.telemetry is None and getattr(self.context, "topic_bus", None) is not None:
                self.telemetry = LatestTelemetry(self.context.topic_bus)
            self._receive_states(now)
            self._control_cut = self.driver_session_id, self.states.copy(), self.cache_generation
            now = time.monotonic_ns()
            self._finish_reports()
            for entry in list(self.active.values()):
                try:
                    self._step(entry, now)
                except Exception as exc:
                    self._request_stop(entry, 'adapter_error')
                    self._report(entry, 'unknown', 'adapter_error')
                    entry.report_error = type(exc).__name__ + ':' + str(exc)[:200]

