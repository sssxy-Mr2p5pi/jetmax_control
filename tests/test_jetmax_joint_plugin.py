"""Deterministic joint transport fixtures with the real durable action ledger.

These tests never import rclpy or open a robot device. Source receipt timestamps
and the adapter clock advance explicitly; a repeated state is not a new read.
"""
from collections import deque
from copy import deepcopy
from types import SimpleNamespace

import pytest

from astrbot_ex.core.actions.ledger import ActionLedger, OwnerBinding
from astrbot_ex.core.actions.models import ActionCommand
from plugins.control.jetmax_joint import jetmax_joint as module


BINDING = OwnerBinding('jetmax_joint', 1)


class Clock:
    def __init__(self):
        self.ns = 10_000_000_000

    def advance(self, milliseconds):
        self.ns += round(milliseconds * 1_000_000)


def command(joint='arm_base', command_id='command1', *, params=None):
    if params is None:
        params = ({'mode': 'absolute', 'target_deg': 75} if joint == 'gripper'
                  else {'target_raw': 550, 'duration_ms': 1000})
    return dict(schema_version=1, command_id=command_id, ex_session='session1',
                goal_id='task-goal1', goal_revision=1, decision_id='decision1',
                owner=BINDING.owner, plugin_generation=BINDING.generation,
                action_id=module.ACTION_IDS[joint], operation='start',
                params=params, lease_ms=15000)


class Operation:
    def __init__(self, goal_id):
        self.info = dict(state='accepted', accepted=True, goal_id=goal_id,
                         result_status=None)
        self.body = None
        self.cancel_count = 0

    def snapshot(self):
        return dict(self.info)

    def result(self):
        return self.body

    def cancel(self):
        self.cancel_count += 1
        return True


class ActionClient:
    def __init__(self, joint):
        self.joint = joint
        self.sent = []
        self.operations = []

    def new_goal(self):
        return SimpleNamespace()

    def send_goal(self, goal):
        self.sent.append(deepcopy(vars(goal)))
        op = Operation(f'ros-{self.joint}-{len(self.sent)}')
        self.operations.append(op)
        return op


class ServiceClient:
    def __init__(self):
        self.calls = []

    def new_request(self):
        return SimpleNamespace()

    def call(self, request):
        call = SimpleNamespace(body=None)
        call.result = lambda: call.body
        self.calls.append(call)
        return call


class Inbox:
    def __init__(self):
        self.queue = deque()

    def get_nowait(self):
        return self.queue.popleft() if self.queue else None


class Ports:
    def __init__(self):
        self.clients = {j: ActionClient(j) for j in module.JOINTS}
        self.stops = {j: ServiceClient() for j in module.JOINTS}
        self.inboxes = {j: Inbox() for j in module.JOINTS}

    def action_client(self, name):
        return self.clients[name.removesuffix('_move')]

    def service_client(self, name):
        return self.stops[name.removesuffix('_stop')]

    def subscribe(self, name):
        return self.inboxes[name.removesuffix('_state')]


class Reports:
    def __init__(self, ledger):
        self.ledger, self.rows, self.futures = ledger, [], []

    def report(self, command_id, status, **kwargs):
        self.rows.append((command_id, status, kwargs))
        future = self.ledger.report(command_id, BINDING, status, **kwargs)
        self.futures.append(future)
        return future

    def flush(self):
        for future in self.futures:
            future.result(timeout=2)


class Harness:
    def __init__(self, clock, ledger):
        self.clock, self.ledger, self.ports = clock, ledger, Ports()
        self.reports = Reports(ledger)
        config = {'joint_control': {'enabled': True, 'backend': 'fake',
                  'load': 'unloaded', 'limits': {j: [400, 700] for j in module.JOINTS[:3]}}}
        config['joint_control']['limits']['gripper'] = [45, 89]
        self.plugin = module.JetMaxJointPlugin(SimpleNamespace(
            config=config, ros=self.ports, actions=self.reports))
        self.raw = {}
        for joint in module.JOINTS:
            self.emit(joint)
        self.step()

    def emit(self, joint, *, generation=1, binding_generation=1, source_id='publisher1', repeat=False, **changes):
        raw = deepcopy(self.raw.get(joint, dict(
            joint=joint, session_id='a' * 32, backend='fake', phase='idle', goal_id='', control_enabled=True,
            motion_configured=True, feedback_valid=joint != 'gripper', position_raw=500,
            receipt_age_ms=0.0, query_duration_ms=8.0, sensor_timestamp_available=False,
            command_written=False, target_raw=0, target_deg=float('nan'),
            last_written_deg=float('nan'), measured_angle_valid=False,
            measured_angle_deg=float('nan'), stop_state='not_requested',
            physical_stop_confirmed=False, error='')))
        sec, nano = divmod(1_000_000_000_000 + self.clock.ns, 1_000_000_000)
        if not repeat:
            raw['received_at'] = dict(sec=sec, nanosec=nano)
            raw['receipt_age_ms'] = 0.0
        raw['published_at'] = dict(sec=sec, nanosec=nano)
        raw.update(changes)
        self.raw[joint] = raw
        self.ports.inboxes[joint].queue.append(SimpleNamespace(
            message=deepcopy(raw), generation=generation, binding_generation=binding_generation,
            source_id=source_id, received_monotonic_ns=self.clock.ns))

    def start(self, joint='arm_base', command_id='command1', **kwargs):
        cmd = command(joint, command_id, **kwargs)
        response = self.plugin.on_action_command(cmd)
        assert response == 'accepted', response
        self.ledger.admit(ActionCommand.parse(cmd), ['joint:' + joint], BINDING,
                          task_id='test-task').result(2)
        self.ledger.report(command_id, BINDING, 'accepted').result(2)
        return cmd

    def step(self):
        self.plugin.on_worker_step()
        self.reports.flush()

    def settled(self):
        self.step()
        self.step()

    def snapshot(self, command_id='command1'):
        return self.ledger.get(command_id).result(2)

    def operation(self, joint='arm_base'):
        return self.ports.clients[joint].operations[-1]

    def complete(self, joint='arm_base', outcome='target_observed', *, status=4, **changes):
        op = self.operation(joint)
        goal = self.ports.clients[joint].sent[-1]
        self.clock.advance(1)
        final = deepcopy(self.raw[joint])
        sec, nano = divmod(1_000_000_000_000 + self.clock.ns, 1_000_000_000)
        final['received_at'] = {'sec': sec, 'nanosec': nano}
        final.update(goal_id=op.info['goal_id'], command_written=True, phase='idle')
        if joint == 'gripper':
            final.update(last_written_deg=goal['target_deg'], target_deg=goal['target_deg'])
        else:
            final.update(position_raw=goal['target_raw'], target_raw=goal['target_raw'])
        final.update(changes)
        op.info.update(state='completed', result_status=status)
        op.body = SimpleNamespace(outcome=outcome, final_state=final)
        self.emit(joint, **{k: v for k, v in final.items() if k != 'joint'})

    def begin_arm_stop(self):
        self.start()
        self.step()
        self.plugin.on_action_cancel('command1', 'operator_cancel')
        self.complete(outcome='cancelled', status=5, stop_state='stop_written_unconfirmed')
        self.step()
        assert self.plugin.active['arm_base'].stop_window is not None

    def sample_stop(self, ms=100, **changes):
        self.clock.advance(ms)
        self.emit('arm_base', **changes)
        self.step()


@pytest.fixture
def rig(tmp_path, monkeypatch):
    clock = Clock()
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic_ns=lambda: clock.ns))
    ledger = ActionLedger(tmp_path / 'actions.sqlite')
    try:
        yield Harness(clock, ledger)
    finally:
        ledger.close()


def test_raw_success_is_associated_and_releases_only_its_resource(rig):
    rig.start()
    assert not rig.ports.clients['arm_base'].sent
    rig.step()
    assert rig.ports.clients['arm_base'].sent == [{'target_raw': 550, 'duration_ms': 1000}]
    assert rig.snapshot().status == 'running'
    rig.complete()
    rig.settled()
    snap = rig.snapshot()
    assert snap.status == 'succeeded' and not snap.held_resources
    assert snap.details['ros_goal_id'] == rig.operation().info['goal_id']
    assert snap.details['task_success_verified'] is False
    assert not rig.plugin.active


def test_pwm_success_is_command_only_and_delta_requires_current_baseline(rig):
    rig.start('gripper')
    rig.step()
    rig.complete('gripper', 'command_written')
    rig.settled()
    snap = rig.snapshot()
    assert snap.status == 'succeeded'
    observation = snap.details['observation']
    assert observation['last_written_deg'] == {'state': 'command', 'value': 75.0, 'unit': 'pwm_deg'}
    assert observation['actual_opening_mm']['state'] == 'unsupported'
    assert observation['position_raw']['state'] == 'unsupported'
    assert snap.details['physical_stop_confirmed'] is False
    rig.start('gripper', 'delta', params={'mode': 'delta', 'delta_deg': -10})
    rig.step()
    assert rig.ports.clients['gripper'].sent[-1] == {'target_deg': 65.0}


def test_cancel_before_submission_never_sends_and_has_durable_proof(rig):
    rig.start()
    rig.plugin.on_action_cancel('command1', 'operator_cancel')
    rig.settled()
    assert not rig.ports.clients['arm_base'].sent
    assert not rig.ports.stops['arm_base'].calls
    snap = rig.snapshot()
    assert snap.status == 'canceled' and not snap.held_resources
    assert snap.details['stop_evidence']['source'] == 'no_command_submitted'


def test_arm_cancel_waits_for_full_three_second_window_of_distinct_reads(rig):
    rig.begin_arm_stop()
    for _ in range(29):
        rig.sample_stop()
    assert rig.snapshot().status == 'running'
    assert rig.snapshot().held_resources == ('joint:arm_base',)
    rig.sample_stop()
    rig.settled()
    snap = rig.snapshot()
    assert snap.status == 'canceled' and not snap.held_resources
    assert snap.details['stop_evidence']['scope'] == {'load': 'unloaded', 'window_ms': 3000, 'range_raw': 5}
    assert snap.details['stop_window']['sample_count'] == 30
    assert snap.details['physical_stop_confirmed'] is False


def test_duplicate_state_publications_cannot_prove_stop(rig):
    rig.begin_arm_stop()
    rig.sample_stop()
    for _ in range(46):
        rig.clock.advance(100)
        rig.emit('arm_base', repeat=True, receipt_age_ms=0.0)
        rig.step()
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources == ('joint:arm_base',)
    assert rig.plugin.pending_stop_proof('command1') is None
    assert rig.plugin.active['arm_base'].stop_window.report(rig.clock.ns)['sample_count'] == 1


def test_stop_samples_from_another_goal_never_release_owned_joint(rig):
    rig.begin_arm_stop()
    rig.sample_stop(goal_id='someone-elses-goal')
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources == ('joint:arm_base',)


def test_pwm_inflight_cancel_is_unknown_and_keeps_resource_without_stop_write(rig):
    rig.start('gripper')
    rig.step()
    rig.plugin.on_action_cancel('command1', 'operator_cancel')
    rig.complete('gripper', 'cancelled', status=5, stop_state='physical_stop_unsupported')
    rig.settled()
    assert rig.operation('gripper').cancel_count >= 1
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources == ('joint:gripper',)
    assert not rig.ports.stops['gripper'].calls
    assert rig.plugin.gripper_baseline is None
    assert rig.plugin.pending_stop_proof('command1') is None


def test_shared_hardware_fault_fences_all_active_joints(rig):
    rig.start('arm_base', 'base')
    rig.start('arm_elbow', 'elbow')
    rig.step()
    rig.emit('arm_base', error='STOP write failed', control_enabled=False, stop_state='write_failed')
    rig.settled()
    for cid, joint in [('base', 'arm_base'), ('elbow', 'arm_elbow')]:
        assert rig.snapshot(cid).status == 'unknown'
        assert rig.snapshot(cid).held_resources == ('joint:' + joint,)
        assert rig.operation(joint).cancel_count >= 1
    assert rig.plugin.fault
    result = rig.plugin.on_action_command(command('gripper', 'new'))
    assert result['status'] == 'rejected'
    assert not rig.ports.clients['gripper'].sent


def test_local_unknown_holds_its_joint_but_another_joint_can_complete(rig):
    rig.start('arm_base', 'base')
    rig.start('arm_elbow', 'elbow')
    rig.step()
    rig.operation('arm_base').info['state'] = 'unknown'
    rig.step()
    rig.complete('arm_elbow')
    rig.settled()
    assert rig.snapshot('base').status == 'unknown'
    assert rig.snapshot('base').held_resources == ('joint:arm_base',)
    assert rig.snapshot('elbow').status == 'succeeded'
    assert not rig.snapshot('elbow').held_resources
    assert not rig.plugin.fault


def test_disconnect_reconnect_does_not_replay_or_reuse_uncertain_joint(rig):
    rig.start()
    rig.step()
    rig.operation().info['state'] = 'unavailable'
    rig.step()
    for _ in range(3):
        rig.clock.advance(100)
        rig.emit('arm_base', generation=2)
        rig.step()
    assert len(rig.ports.clients['arm_base'].sent) == 1
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources == ('joint:arm_base',)
    assert rig.plugin.on_action_command(command(command_id='new'))['status'] == 'rejected'


@pytest.mark.parametrize('params', [
    {'target_raw': 701, 'duration_ms': 1000},
    {'target_raw': True, 'duration_ms': 1000},
    {'target_raw': 550, 'duration_ms': 0},
    {'target_raw': 550, 'duration_ms': 15000},
])
def test_invalid_raw_command_is_rejected_without_transport(rig, params):
    assert rig.plugin.on_action_command(command(params=params))['status'] == 'rejected'
    assert not rig.ports.clients['arm_base'].sent


@pytest.mark.parametrize('changes', [
    {'receipt_age_ms': 201}, {'received_at': None}, {'position_raw': True},
    {'position_raw': 40000}, {'feedback_valid': False},
])
def test_stale_or_malformed_feedback_cannot_admit_motion(rig, changes):
    rig.emit('arm_base', **changes)
    rig.step()
    assert rig.plugin.on_action_command(command())['status'] == 'rejected'
    assert not rig.ports.clients['arm_base'].sent


def test_cached_state_ages_without_a_new_message(rig):
    rig.clock.advance(201)
    assert rig.plugin.on_action_command(command())['status'] == 'rejected'


def test_same_joint_busy_and_different_joints_have_independent_goals(rig):
    rig.start('arm_shoulder', 'shoulder')
    assert rig.plugin.on_action_command(command('arm_shoulder', 'duplicate'))['status'] == 'rejected'
    rig.start('arm_elbow', 'elbow')
    rig.step()
    assert len(rig.ports.clients['arm_shoulder'].sent) == 1
    assert len(rig.ports.clients['arm_elbow'].sent) == 1
    rig.plugin.on_action_cancel('shoulder', 'cancel-one')
    assert rig.operation('arm_shoulder').cancel_count == 1
    assert rig.operation('arm_elbow').cancel_count == 0
    rig.complete('arm_elbow')
    rig.settled()
    assert rig.snapshot('elbow').status == 'succeeded'
    assert rig.snapshot('shoulder').held_resources == ('joint:arm_shoulder',)


@pytest.mark.parametrize('changes', [
    {'last_written_deg': float('nan')}, {'last_written_deg': 55.0},
])
def test_driver_restart_or_external_pwm_write_invalidates_delta_baseline(rig, changes):
    rig.start('gripper')
    rig.step()
    rig.complete('gripper', 'command_written')
    rig.settled()
    rig.clock.advance(50)
    rig.emit('gripper', **changes)
    rig.step()
    response = rig.plugin.on_action_command(command('gripper', 'delta',
        params={'mode': 'delta', 'delta_deg': -10}))
    assert response['status'] == 'rejected'
    assert len(rig.ports.clients['gripper'].sent) == 1


def test_wrong_goal_result_is_unknown_and_cannot_release(rig):
    rig.start()
    rig.step()
    rig.complete(goal_id='wrong-goal')
    rig.settled()
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources == ('joint:arm_base',)


def test_missing_driver_session_rejects_motion_even_with_publisher_metadata(rig):
    rig.emit('arm_base', session_id='')
    rig.step()
    assert rig.plugin.on_action_command(command())['status'] == 'rejected'
    assert rig.ports.clients['arm_base'].sent == []


def test_restart_session_invalidates_all_active_goals_and_ignores_retired_frames(rig):
    rig.start('arm_base', 'base')
    rig.start('arm_shoulder', 'shoulder')
    rig.step()
    rig.emit('arm_base', session_id='b' * 32, goal_id='')
    rig.settled()
    assert rig.plugin.fault == 'driver_session_changed'
    assert rig.snapshot('base').status == 'unknown'
    assert rig.snapshot('shoulder').status == 'unknown'
    rig.emit('arm_base', session_id='a' * 32)
    rig.step()
    assert rig.plugin.driver_session_id == 'b' * 32
    assert len(rig.ports.clients['arm_base'].sent) == 1


def test_result_from_different_driver_session_cannot_complete_goal(rig):
    rig.start()
    rig.step()
    rig.complete()
    rig.operation().body.final_state['session_id'] = 'b' * 32
    rig.settled()
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources


def test_repeated_completed_command_id_never_replays(rig):
    cmd = rig.start()
    rig.step()
    rig.complete()
    rig.settled()
    assert rig.plugin.on_action_command(cmd)['status'] == 'rejected'
    assert len(rig.ports.clients['arm_base'].sent) == 1


def test_publisher_restart_changes_source_identity_and_fences_active_goal(rig):
    rig.start()
    rig.step()
    old_epoch = rig.plugin.active['arm_base'].source_epoch
    rig.clock.advance(50)
    rig.emit('arm_base', source_id='publisher2')
    rig.settled()
    assert rig.plugin.status()['states']['arm_base']['source_epoch'] != old_epoch
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources == ('joint:arm_base',)
    assert len(rig.ports.clients['arm_base'].sent) == 1


def test_feedback_stale_after_admission_withdraws_before_submission(rig):
    rig.start()
    rig.clock.advance(201)
    rig.settled()
    assert not rig.ports.clients['arm_base'].sent
    snap = rig.snapshot()
    assert snap.status == 'failed' and not snap.held_resources
    assert snap.details['stop_evidence']['source'] == 'no_command_submitted'


def test_goal_submit_exception_after_possible_send_is_unknown_without_retry(rig):
    client = rig.ports.clients['arm_base']
    original = client.send_goal

    def sent_then_lost(goal):
        original(goal)
        raise ConnectionError('response lost after send')

    client.send_goal = sent_then_lost
    rig.start()
    rig.settled()
    for _ in range(3):
        rig.clock.advance(50)
        rig.emit('arm_base')
        rig.step()
    assert len(client.sent) == 1
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().held_resources == ('joint:arm_base',)


def test_loaded_stop_is_not_approved_by_empty_arm_window(rig):
    rig.plugin.load = 'loaded'
    rig.start()
    rig.step()
    rig.plugin.on_action_cancel('command1', 'operator_cancel')
    rig.complete(outcome='cancelled', status=5, stop_state='stop_written_unconfirmed')
    rig.settled()
    assert rig.snapshot().status == 'unknown'
    assert rig.snapshot().reason_code == 'STOP_LOAD_UNVERIFIED'
    assert rig.snapshot().held_resources == ('joint:arm_base',)

def test_confirm_pwm_from_same_goal_topic_before_ros_result(rig):
    rig.start('gripper')
    rig.step()
    op = rig.operation('gripper')
    rig.emit('gripper', goal_id=op.info['goal_id'], command_written=True,
             target_deg=75.0, last_written_deg=75.0)
    rig.settled()
    assert op.result() is None
    assert rig.snapshot().status == 'succeeded'
    assert rig.snapshot().details['observation']['actual_opening_mm']['state'] == 'unsupported'


def test_gripper_result_arriving_between_snapshot_and_body_does_not_cancel(rig, monkeypatch):
    rig.start('gripper')
    rig.step()
    op = rig.operation('gripper')
    snapshot = op.snapshot
    def finish_after_capture():
        captured = snapshot()
        if op.body is None:
            rig.complete('gripper', 'command_written')
        return captured
    monkeypatch.setattr(op, 'snapshot', finish_after_capture)
    rig.settled()
    assert op.cancel_count == 0
    assert rig.snapshot().status == 'succeeded'
    assert len(rig.ports.clients['gripper'].sent) == 1


def test_arm_confirmation_requires_new_read_in_driver_tolerance(rig):
    rig.start()
    rig.step()
    goal = rig.operation().info['goal_id']
    values = dict(goal_id=goal, command_written=True, target_raw=550, position_raw=551, tolerance_raw=2)
    rig.emit('arm_base', repeat=True, **values)
    rig.step()
    assert rig.snapshot().status == 'running'
    rig.clock.advance(1)
    rig.emit('arm_base', **{**values, 'position_raw': 553})
    rig.step()
    assert rig.snapshot().status == 'running'
    rig.clock.advance(1)
    rig.emit('arm_base', **values)
    rig.settled()
    assert rig.snapshot().status == 'succeeded'
    assert rig.snapshot().details['observation']['position_raw']['value'] == 551


def test_structured_inputs_share_local_limits_and_session_validation(rig):
    from plugins.control.jetmax_joint.primitive_provider import JointPrimitiveProvider
    p = JointPrimitiveProvider(None, None, rig.plugin)
    raw = dict(joint='arm_base', action_id=module.ACTION_IDS['arm_base'],
               params={'mode':'delta','delta_raw':12,'duration_ms':500})
    bound = p.bind_structured(raw)
    assert p.execution_params(bound) == {'target_raw':512,'duration_ms':500}
    rig.clock.advance(201)
    with pytest.raises(ValueError, match='current_joint_position'):
        p.execution_params(bound)
    rig.emit('arm_base', session_id='b'*32)
    rig.step()
    with pytest.raises(ValueError, match='delta_session_changed'):
        p.execution_params(bound)
    grip = dict(joint='gripper',action_id=module.ACTION_IDS['gripper'],
                params={'mode':'absolute','target_deg':75})
    assert len(p.tool_definitions()) == 4
    for malformed in [dict(grip, unknown=True),dict(grip, joint='arm_base'),
                      dict(grip,params={'mode':'delta','delta_deg':5}),
                      dict(grip,params={'mode':'absolute','target_deg':75.0}),
                      dict(grip,params={'mode':'absolute','target_deg':True}),
                      dict(grip,params={'mode':'absolute','target_deg':120}),
                      dict(grip,params={'mode':'absolute','target_deg':10}),
                      dict(grip,params={'mode':'absolute'}),dict(grip,params={})]:
        with pytest.raises(ValueError):
            p.bind_structured(malformed)
    assert p.bind_structured(grip)['state']=='ready'
    vision = dict(jaw_posture='open',gap_visible='clear',object_between_jaws=False)
    with pytest.raises(ValueError):
        p.bind_structured(grip,require_vision=True)
    assert p.bind_structured(dict(grip,vision_check=vision),require_vision=True)['vision_check']==vision
    for bad_object in [0, 1, None, 'false']:
        with pytest.raises(ValueError):
            p.bind_structured(dict(grip,vision_check=dict(vision,object_between_jaws=bad_object)))
    assert not any(c.sent for c in rig.ports.clients.values())
