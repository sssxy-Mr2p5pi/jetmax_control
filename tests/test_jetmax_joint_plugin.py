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
        return dict(self.info, durable_outcome="succeeded" if self.info.get("result_status")==4 else None)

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

    def send_controlled_goal(self, request):
        assert request.segment_id == "joint-1" and request.parent_authorization.port == self.joint + "_move"
        goal = request.goal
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

    def request_parent_authorization(self, command_id, port):
        return SimpleNamespace(port=port, session_id="session1", expires_monotonic_ns=10**18)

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
            tolerance_raw=-1 if joint == "gripper" else 7, write_started_ns=0, write_finished_ns=0,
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
        self.clock.advance(1)  # A new hardware sample must have a distinct receive stamp.
        op = self.operation(joint)
        goal = self.ports.clients[joint].sent[-1]
        final = deepcopy(self.raw[joint])
        final.update(goal_id=op.info['goal_id'], command_written=True, phase='idle')
        if joint == 'gripper':
            final.update(last_written_deg=goal['target_deg'], target_deg=goal['target_deg'])
        else:
            final.update(position_raw=goal['target_raw'], target_raw=goal['target_raw'])
        final.update(changes)
        op.info.update(state='completed', result_status=status)
        op.body = SimpleNamespace(outcome=outcome, final_state=final)
        self.emit(joint, **{k: v for k, v in final.items() if k not in ("joint", "received_at", "published_at")})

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
    assert snap.details['stop_evidence']['source'] == 'stop_window'
    assert snap.details['stop_window']['scope'] == {'load': 'unloaded', 'window_ms': 3000, 'range_raw': 5}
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
    original = client.send_controlled_goal

    def sent_then_lost(goal):
        original(goal)
        raise ConnectionError('response lost after send')

    client.send_controlled_goal = sent_then_lost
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


def test_per_axis_health_never_requires_gripper_encoder(rig):
    assert all(not row['reason'] for row in rig.plugin.joint_availability().values())
    rig.clock.advance(201)
    rig.emit('gripper')
    rig.emit('arm_elbow', control_enabled=False)
    rig.emit('arm_base', feedback_valid=False)
    rig.step()
    rows = rig.plugin.joint_availability()
    assert rows['gripper']['reason'] == ''
    assert rows['arm_shoulder']['reason'] == 'stale'
    assert rows['arm_base']['reason'] == 'feedback_invalid'
    assert rows['arm_elbow']['reason'] == 'driver_read_only'


@pytest.fixture
def observations(rig):
    """Replay ROS-shaped samples through the same reader as absolute joint commands."""
    from plugins.control.jetmax_basic_actions.language.live import LiveObservations
    from plugins.control.jetmax_basic_actions.language.runtime import Runtime
    from plugins.perception.worldstate.main import Plugin
    from plugins.perception.worldstate.schema import JOINT_PORTS

    plugin = Plugin(SimpleNamespace(config={"sensor_origin": "real"}))
    plugin.store.clock_ns = lambda: rig.clock.ns
    slot = SimpleNamespace(plugin=plugin, runtime_started=True,
                           has_method=lambda name: hasattr(plugin, name))
    runtime = SimpleNamespace(registry={"worldstate": slot}, catalog=lambda: SimpleNamespace(
        profile={"absolute_feedback_max_age_ms": 500}))
    reader = LiveObservations(lambda: Runtime.read_joint_worldstate(runtime), clock=plugin.store.clock_ns)

    def ingest(port, *, generation=1, **changes):
        name = JOINT_PORTS[port]
        rig.emit(name, **changes)
        rig.step()
        # The fake transport never reaches ROS. Only the copied sample has the
        # origin tag required by the production reader. Actuation stays off.
        message = dict(rig.raw[name], backend="real", control_enabled=False, motion_configured=False,
                       tolerance_raw=-1 if name == "gripper" else 7, write_started_ns=1, write_finished_ns=2)
        assert plugin.store.ingest(port, dict(message=message, generation=generation,
                                              received_monotonic_ns=rig.clock.ns, source_id=port))

    try:
        for port in JOINT_PORTS:
            ingest(port)
        yield plugin, reader, ingest
    finally:
        plugin.on_unload()


def test_control_snapshot_isolated_from_blocked_telemetry_and_stale_axis(rig, observations):
    from threading import Event, Thread
    from plugins.control.jetmax_basic_actions.language.live import ObservationUnavailable

    plugin, reader, ingest = observations
    entered, release, expired = Event(), Event(), Event()

    def blocked(*args, **kwargs):
        entered.set()
        if not release.wait(4):
            expired.set()
        raise RuntimeError("offline listener")

    # Block a real worldstate publication while reading the store from the
    # control path. A delayed listener must not own the snapshot lock.
    plugin.context.config["pubsub"] = dict(publish_enabled=True, enabled_topics=["worldstate.snapshot"])
    plugin.context.topic_bus = SimpleNamespace(publish_payload=blocked)
    sender = Thread(target=plugin._publish, daemon=True)
    sender.start()
    try:
        assert entered.wait(2)
        assert reader.read().snapshot["all_joints_idle"] is True
        rig.clock.advance(250)
        for value in range(510, 530):
            rig.clock.advance(1)
            ingest("joint_elbow", position_raw=value)
        # The default observer has a 150 ms freshness limit. A separate
        # absolute-only profile may read up to 500 ms, subject to caller limits.
        sample = plugin.capture_observation()
        assert sample["snapshot"]["sources"]["joint_base"]["status"] == "stale"
        assert not sample["snapshot"]["joints"]["arm_base"]["feedback_valid"]
        assert "joint_base" not in sample["received_monotonic_ns"]
        assert sample["snapshot"]["sources"]["joint_elbow"]["status"] == "ok"
        assert sample["snapshot"]["joints"]["arm_elbow"]["position_raw"]["value"] == 529
        assert sample["snapshot"]["joints"]["arm_elbow"]["abi_status"] == "fields_valid"
        assert not sample["snapshot"]["joints"]["gripper"]["feedback_valid"]
        sample["snapshot"]["joints"].clear()
        current = reader.read()
        assert current.snapshot["joints"]["arm_elbow"]["position_raw"]["value"] == 529
        assert current.receipts["joint_elbow"] == rig.clock.ns
        reader.check_source(current, "joint_elbow", max_age_ms=200)
        with pytest.raises(ObservationUnavailable, match="source_stale:joint_base"):
            reader.check_source(current, "joint_base", max_age_ms=200)
        # A driver restart fences the affected source. A new environment
        # generation invalidates the entire snapshot, including other axes.
        ingest("joint_base", session_id="b"*32)
        assert reader.read().snapshot["all_joints_idle"] is None
        with pytest.raises(ObservationUnavailable, match="source_epoch_changed:joint_base"):
            reader.validate_current(current, required_sources=["joint_base"])
        ingest("joint_base", generation=2, session_id="b"*32)
        new = reader.read()
        assert new.session != current.session
        assert new.snapshot["sources"]["joint_elbow"]["status"] == "missing"
        assert not expired.is_set() and sender.is_alive()
    finally:
        release.set()
        sender.join(2)
        plugin.context.config["pubsub"] = {}
    assert not sender.is_alive()
    assert "offline listener" in plugin.get_status()["publication_error"]


def test_republished_encoder_sample_does_not_refresh_its_age(rig, observations):
    from plugins.control.jetmax_basic_actions.language.live import ObservationUnavailable

    _, reader, ingest = observations
    first = reader.read().snapshot["joints"]["arm_base"]
    previous = 0
    for elapsed in (215, 500, 501):
        rig.clock.advance(elapsed - previous)
        previous = elapsed
        ingest("joint_base", repeat=True, receipt_age_ms=0.)
        ingest("joint_shoulder", position_raw=506)
        current = reader.read()
        base = current.snapshot["joints"]["arm_base"]
        assert base["feedback_seq"] == first["feedback_seq"]
        assert base["estimated_receipt_monotonic_ns"] == first["estimated_receipt_monotonic_ns"]
        assert base["receipt_age_ms"] == elapsed
        reader.check_source(current, "joint_shoulder", max_age_ms=200)
        if elapsed <= 500:
            reader.check_source(current, "joint_base")
            with pytest.raises(ObservationUnavailable, match="source_stale:joint_base"):
                reader.check_source(current, "joint_base", max_age_ms=200)
        else:
            assert not base["feedback_valid"] and "joint_base" not in current.receipts
            with pytest.raises(ObservationUnavailable, match="joint_feedback_unavailable:joint_base"):
                reader.check_source(current, "joint_base")


def test_direct_control_snapshot_isolated_from_blocked_telemetry_and_stale_axis(rig):
    from threading import Event
    entered, release = Event(), Event()

    def blocked(*args, **kwargs):
        entered.set()
        release.wait(3)
        raise RuntimeError("offline listener")

    rig.plugin.context.topic_bus = SimpleNamespace(publish_payload=blocked)
    try:
        rig.clock.advance(1)
        rig.emit("arm_base", position_raw=501)
        rig.step()
        assert entered.wait(1)
        rig.clock.advance(250)
        for value in range(510, 530):
            rig.clock.advance(1)
            rig.emit("arm_elbow", position_raw=value, tolerance_raw=7, write_started_ns=1, write_finished_ns=2)
            rig.step()
        sample = rig.plugin.capture_control_observation()
        assert not release.is_set()
        assert sample["snapshot"]["sources"]["joint_base"]["status"] == "stale"
        assert sample["snapshot"]["sources"]["joint_elbow"]["status"] == "ok"
        assert sample["snapshot"]["joints"]["arm_elbow"]["position_raw"]["value"] == 529
        assert sample["snapshot"]["joints"]["arm_elbow"]["abi_status"] == "fields_valid"
        assert not sample["snapshot"]["joints"]["gripper"]["feedback_valid"]
        assert len(rig.plugin.telemetry.pending) <= 4
        sample["snapshot"]["joints"].clear()
        view = rig.plugin.read_view_source("arm_elbow")
        assert view["data"]["position_raw"]["value"] == 529
        assert view["received_ns"] == rig.clock.ns
        rig.emit("arm_base", session_id="b"*32)
        rig.step()
        new = rig.plugin.capture_control_observation()
        assert new["session"] != sample["session"]
        assert new["snapshot"]["sources"]["joint_elbow"]["status"] == "missing"
    finally:
        release.set()
        rig.plugin.on_unload()


def test_direct_republished_encoder_sample_does_not_refresh_its_age(rig):
    initial = rig.plugin.capture_control_observation()["snapshot"]["joints"]["arm_base"]
    rig.clock.advance(215)
    rig.emit("arm_base", repeat=True, receipt_age_ms=0.)
    rig.emit("arm_shoulder", position_raw=506)
    rig.step()
    current = rig.plugin.capture_control_observation()["snapshot"]
    assert current["joints"]["arm_base"]["feedback_seq"] == initial["feedback_seq"]
    assert current["sources"]["joint_base"]["status"] == "stale"
    assert not current["joints"]["arm_base"]["feedback_valid"]
    assert current["sources"]["joint_shoulder"]["status"] == "ok"


def direct_runtime(rig, limit=200):
    from plugins.control.jetmax_basic_actions.language.runtime import Runtime
    runtime = object.__new__(Runtime)
    runtime.registry = {"jetmax_joint": SimpleNamespace(
        enabled=True, runtime_started=True, plugin=rig.plugin,
        has_method=lambda name: hasattr(rig.plugin, name))}
    runtime.fixed_wrist_source = None
    runtime.joint_max_age_ms = limit
    runtime.catalog = lambda: SimpleNamespace(profile={"absolute_feedback_max_age_ms": limit})
    return runtime


def test_direct_joint_input_needs_no_camera_or_observation_service(rig):
    runtime = direct_runtime(rig)
    control = runtime.read_joint_worldstate()
    assert control["images"] == {}
    assert len(control["received_monotonic_ns"]) == 4
    assert runtime.read_worldstate()["session"] == control["session"]
    arm = control["snapshot"]["joints"]["arm_base"]
    assert arm["sensor_origin"] == "fake" and arm["feedback_valid"] is True
    pwm = control["snapshot"]["joints"]["gripper"]
    assert pwm["abi_status"] == "fields_valid" and pwm["tolerance_raw"] is None
    assert not pwm["feedback_valid"] and pwm["position_raw"]["state"] == "unsupported"
    # Fake sensor input must never authorize a real binding.
    from plugins.control.jetmax_basic_actions.language.live import LiveObservations, ObservationUnavailable
    observations = LiveObservations(runtime.read_joint_worldstate, clock=lambda: rig.clock.ns)
    with pytest.raises(ObservationUnavailable, match="real_source_unavailable"):
        observations.check_source(observations.read(), "joint_base")


def test_direct_feedback_does_not_retry_on_other_source(rig):
    runtime = direct_runtime(rig)
    runtime.registry["worldstate"] = SimpleNamespace(
        runtime_started=True, has_method=lambda _: True,
        plugin=SimpleNamespace(capture_observation=lambda **kw: pytest.fail("unexpected fallback")))
    rig.clock.advance(205)
    assert runtime.read_joint_worldstate()["snapshot"]["sources"]["joint_base"]["status"] == "stale"
    assert rig.plugin.read_view_source("arm_base") is None
    rig.plugin.on_environment_deactivating()
    assert runtime.read_joint_worldstate() is None
    runtime.registry["jetmax_joint"].runtime_started = False
    assert runtime.read_joint_worldstate() is None


def test_direct_control_rejects_a_packet_queued_before_deactivation(rig):
    runtime = direct_runtime(rig)
    first = runtime.read_joint_worldstate()
    rig.emit("arm_base")
    rig.clock.advance(4)
    rig.plugin.on_environment_deactivating()
    rig.step()
    assert runtime.read_joint_worldstate() is None
    rig.clock.advance(1)
    rig.emit("arm_elbow")
    rig.step()
    current = runtime.read_joint_worldstate()
    assert current["generation"] != first["generation"]
    assert set(current["received_monotonic_ns"]) == {"joint_elbow"}


@pytest.mark.parametrize("fields", [
    {"tolerance_raw": None}, {"write_started_ns": None}, {"write_finished_ns": None},
    {"write_started_ns": 20, "write_finished_ns": 10}, {"motion_configured": 1},
])
def test_invalid_driver_fields_are_not_control_feedback(rig, fields):
    rig.clock.advance(1)
    rig.emit("arm_base", **fields)
    rig.step()
    sample = rig.plugin.capture_control_observation()
    assert sample["snapshot"]["sources"]["joint_base"]["status"] == "invalid"
    assert "joint_base" not in sample["received_monotonic_ns"]
    assert sample["snapshot"]["joints"]["arm_base"]["abi_status"] == "schema_mismatch"


def test_direct_repeat_cannot_repair_conflicting_encoder_position(rig):
    for _ in range(2):
        rig.clock.advance(10)
        rig.emit("arm_base", position_raw=555, repeat=True, feedback_valid=True)
        rig.step()
        assert rig.plugin.read_view_source("arm_base") is None
    rig.clock.advance(10)
    rig.emit("arm_base")
    rig.step()
    assert rig.plugin.read_view_source("arm_base")["data"]["position_raw"]["value"] == 555


@pytest.mark.parametrize("limit", [False, 0, 501, 20.0])
def test_direct_control_age_policy_has_a_hard_limit(rig, limit):
    with pytest.raises(ValueError, match="invalid_joint_observation_age"):
        direct_runtime(rig, limit).read_joint_worldstate()


def test_joint_only_profile_never_extends_telemetry_or_gripper_age(rig):
    runtime = direct_runtime(rig, 450)
    rig.clock.advance(220)
    sample = runtime.read_joint_worldstate()
    assert sample["snapshot"]["sources"]["joint_base"]["status"] == "ok"
    assert sample["snapshot"]["sources"]["joint_gripper"]["status"] == "stale"
    assert rig.plugin.read_view_source("arm_base") is None
    rig.clock.advance(231)
    assert runtime.read_joint_worldstate()["received_monotonic_ns"] == {}


def test_direct_fixed_wrist_still_needs_a_running_perception_owner(rig):
    from plugins.control.jetmax_basic_actions.language.live import ObservationUnavailable
    runtime = direct_runtime(rig)
    runtime.fixed_wrist_source = SimpleNamespace(directory="capture", profile={})
    with pytest.raises(ObservationUnavailable, match="perception_plugin_unavailable"):
        runtime.read_worldstate()
    def merge(name, directory, profile, reading):
        assert name == "merge_capture" and directory == "capture" and profile == {}
        return reading
    runtime.registry["jetmax_perception"] = SimpleNamespace(enabled=True, runtime_started=True, call=merge)
    assert runtime.read_worldstate()["session"] == rig.plugin.driver_session_id


def test_direct_view_does_not_retimestamp_encoder_on_rebind_or_restart(rig):
    first = rig.plugin.read_view_source("arm_base")
    for restart in (False, True):
        rig.clock.advance(80)
        if restart:
            rig.plugin.on_environment_deactivating()
        rig.emit("arm_base", repeat=True, receipt_age_ms=0., generation=2)
        rig.step()
        sample = rig.plugin.read_view_source("arm_base")
        assert sample["received_ns"] == first["received_ns"]
        assert sample["frame"] == first["frame"]
    rig.clock.advance(45)
    rig.emit("arm_base", repeat=True, generation=3)
    rig.step()
    assert rig.plugin.read_view_source("arm_base") is None
    assert rig.plugin.on_action_command(command())["status"] == "rejected"
    rig.emit("arm_base", generation=3)
    rig.step()
    assert rig.plugin.read_view_source("arm_base")["received_ns"] == rig.clock.ns


@pytest.mark.parametrize("source", ["ambiguous_publisher", "publisher_unknown"])
def test_direct_unresolved_publisher_invalidates_axis(rig, source):
    rig.emit("arm_base", source_id=source)
    rig.step()
    assert rig.plugin.read_view_source("arm_base") is None
    assert rig.plugin.on_action_command(command())["status"] == "rejected"
    assert rig.plugin.read_view_source("arm_elbow") is not None


def test_direct_telemetry_ttl_includes_driver_age_and_queue_wait(rig):
    from threading import Event
    delivered, release, done = Event(), Event(), Event()
    received = []

    def listener(topic, **payload):
        received.append((topic, payload["ttl_ms"]))
        if len(received) == 1:
            delivered.set()
            release.wait(3)
        else:
            done.set()

    rig.plugin.context.topic_bus = SimpleNamespace(publish_payload=listener)
    try:
        rig.clock.advance(1)
        rig.emit("arm_base", receipt_age_ms=50.)
        rig.step()
        assert delivered.wait(1)
        rig.clock.advance(100)
        rig.emit("arm_base", repeat=True, receipt_age_ms=0.)
        rig.emit("arm_elbow", receipt_age_ms=30.)
        rig.step()
        rig.clock.advance(60)
        release.set()
        assert done.wait(1)
    finally:
        release.set()
        rig.plugin.on_unload()
    assert received == [("jetmax_joint.arm_base.state", 150), ("jetmax_joint.arm_elbow.state", 110)]
