"""Real ROS transport, framework-owned clients and a fake-only joint server.

Requires a sourced ROS environment and built jetmax_joint_* packages. This checks
the lower transport/plugin/ledger boundary, not the full user-facing dispatcher.
No hardware devices, plugin-owned ROS executors or real-backend launches are used.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from types import SimpleNamespace

import pytest
import yaml

pytest.importorskip('rclpy', reason='ROS must be sourced for the fake ROS integration test')
pytest.importorskip('jetmax_joint_interfaces.action', reason='Build jetmax_joint_interfaces first')
pytest.importorskip('jetmax_joint_nodes.nodes', reason='Build jetmax_joint_nodes first')

from astrbot_ex.core.actions.ledger import ActionLedger, OwnerBinding
from astrbot_ex.core.actions.models import ActionCommand, validate_params
from plugins.control.jetmax_joint.jetmax_joint import ACTION_IDS, JOINTS
from astrbot_ex.core.local_plugins import LocalPluginManager
from astrbot_ex.core.plugin_registry import PluginRegistry
from scripts.package_plugins import package_plugins
from astrbot_ex.core.decision.observations import ObservationStore
from astrbot_ex.core.environments.manager import EnvironmentManager
from astrbot_ex.core.environments.plugin_api import PluginRosFacade
from astrbot_ex.core.environments.ros2.adapter import Ros2EnvironmentAdapter
from astrbot_ex.core.event_bus import EventBus
from astrbot_ex.core.topic_bus import TopicBus


APP = Path(__file__).resolve().parents[1]
BINDING = OwnerBinding('jetmax_joint', 1)


class LedgerReports:
    def __init__(self, ledger):
        self.ledger, self.futures = ledger, []

    def report(self, command_id, status, **kwargs):
        future = self.ledger.report(command_id, BINDING, status, **kwargs)
        self.futures.append(future)
        return future

    def flush(self):
        for future in self.futures:
            future.result(timeout=2)


def test_framework_ros_clients_raw_pwm_cancel_and_runtime_stop(tmp_path, monkeypatch):
    ros2 = shutil.which('ros2')
    if ros2 is None:
        pytest.skip('ros2 executable is unavailable')
    # Domain 175 is separate from the driver's 172-174 tests. Every server launch
    # below explicitly names fake and cannot inherit the real-backend default.
    monkeypatch.setenv('ROS_DOMAIN_ID', '175')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros-logs'))
    loader = LocalPluginManager(plugins_root=tmp_path / 'plugins', state_path=tmp_path / 'state.json',
                                registry=PluginRegistry(), event_bus=EventBus(), topic_bus=TopicBus())
    for archive in package_plugins(tmp_path / 'packages'):
        loader.install_zip(archive)
    record = loader.records['jetmax_joint']
    manifest = json.loads((record.root / 'plugin.json').read_text())
    plugin_class = loader._import_module(record).Plugin
    server_log = tmp_path / 'fake-server.log'
    server_stream = server_log.open('w')
    packaged = json.loads((record.root / 'config.json').read_text())
    limits = packaged['joint_control']['limits']['gripper']
    assert limits == [0, 90]
    drivers = APP / 'ros2_ws/src/jetmax_joint_nodes/config'
    assert yaml.safe_load((drivers / 'real.yaml').read_text())['joints']['gripper']['limits'] == limits
    fake_profile = yaml.safe_load((drivers / 'fake.yaml').read_text())
    fake_profile['joints']['gripper']['limits'] = limits
    config_path = tmp_path / 'fake-gripper-range.yaml'
    config_path.write_text(yaml.safe_dump(fake_profile))
    server = subprocess.Popen([
        ros2, 'launch', 'jetmax_joint_nodes', 'joints.launch.py',
        'backend:=fake', 'enable_control:=true', f'config:={config_path}',
    ], stdout=server_stream, stderr=subprocess.STDOUT, start_new_session=True)
    ledger = ActionLedger(tmp_path / 'actions.sqlite')
    reports = LedgerReports(ledger)
    manager, facade, plugin = None, None, None
    topic_bus = TopicBus()
    observations = ObservationStore(topic_bus)
    observations.configure([{'manifest': manifest, 'guide': {'content_hash': 'integration'},
                             'generation': 1, 'owner': 'jetmax_joint',
                             'enabled': True, 'available': True}])
    evidence = {'backend': 'fake', 'domain': 175, 'localhost_only': True}
    try:
        deadline = time.monotonic() + 10
        while 'backend=fake' not in server_log.read_text() and time.monotonic() < deadline:
            assert server.poll() is None, server_log.read_text()
            time.sleep(.02)
        assert 'backend=fake' in server_log.read_text(), server_log.read_text()

        manager = EnvironmentManager(data_root=tmp_path / 'environment',
            event_bus=EventBus(), topic_bus=topic_bus)
        ports = manifest['ros2']['ports']
        facade = PluginRosFacade(plugin_id=manifest['id'], environment_manager=manager,
            ports=ports, bindings={p['id']: {'enabled': True} for p in ports})
        config = {'joint_control': {'enabled': True, 'backend': 'fake', 'load': 'unloaded',
                  'limits': {j: [470, 700] for j in JOINTS[:3]}}}
        config['joint_control']['limits']['gripper'] = limits
        plugin = plugin_class(SimpleNamespace(config=config, ros=facade, actions=reports,
                                                   topic_bus=topic_bus))
        manager.select('ros2')
        manager._worker.join(10)
        assert manager.snapshot()['phase'] == 'idle', manager.status()
        assert isinstance(manager._adapter, Ros2EnvironmentAdapter)
        assert manager._adapter.config['domain_id'] == 175
        manager.runtime_running = lambda: True

        def poll(predicate, *, timeout=8):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                assert server.poll() is None, server_log.read_text()
                plugin.on_worker_step()
                reports.flush()
                if predicate():
                    return
                time.sleep(.01)
            pytest.fail('ROS integration condition timed out: ' + json.dumps(
                {'plugin': plugin.status(), 'ports': facade.status()}, default=str))

        poll(lambda: len(plugin.states) == 4
             and all(plugin._fresh(j, time.monotonic_ns()) for j in JOINTS)
             and all(plugin.clients[j].status()['server_ready'] for j in JOINTS)
             and all(plugin.stops[j].status()['server_ready'] for j in JOINTS))
        session_ids = {plugin.states[j][0]['session_id'] for j in JOINTS}
        assert len(session_ids) == 1
        session_id = session_ids.pop()
        assert len(session_id) == 32 and int(session_id, 16) > 0
        assert all(session_id in plugin._state(j)['source_epoch'] for j in JOINTS)
        evidence['session_id'] = session_id
        frames = observations.snapshot(manifest['observation_sources'])
        assert len(frames) == 4
        assert all(f['health']['status'] == 'ok' for f in frames)
        assert all(f['data']['session_id'] == session_id for f in frames)
        for frame in frames:
            state = frame['data']
            expected = 'unsupported' if state['joint'] == 'gripper' else 'measured'
            assert state['position_raw']['state'] == expected
            assert state['actual_opening_mm']['state'] == 'unsupported'
        json.dumps(frames, allow_nan=False)
        evidence['ex_observation_sources'] = [f['source_id'] for f in frames]
        # This Jazzy binding does not expose publisher_gid in MessageInfo. The
        # session identity is supplied by the driver, not invented from DDS data.
        evidence['source_epochs'] = {j: plugin._state(j)['source_epoch'] for j in JOINTS}

        def submit(joint, cid, params):
            # A terminal result can precede the next idle state publication.
            poll(lambda: plugin.states[joint][0]['phase'] == 'idle'
                 and plugin._fresh(joint, time.monotonic_ns()))
            cmd = dict(schema_version=1, command_id=cid, ex_session='ros-integration',
                goal_id='task-goal', goal_revision=1, decision_id='decision',
                owner=BINDING.owner, plugin_generation=1, action_id=ACTION_IDS[joint],
                operation='start', params=params, lease_ms=15000)
            # This fixture owns the admission boundary; transport/plugin reporting
            # and durable resource/evidence handling use their actual implementations.
            ledger.admit(ActionCommand.parse(cmd), ['jetmax.' + joint], BINDING,
                         task_id='fake-ros-task').result(2)
            response = plugin.on_action_command(cmd)
            assert response == 'accepted', (response, plugin.status())
            ledger.report(cid, BINDING, 'accepted').result(2)

        def status(cid):
            return ledger.get(cid).result(2)

        submit('arm_base', 'raw', {'target_raw': 550, 'duration_ms': 400})
        poll(lambda: status('raw').status == 'succeeded')
        poll(lambda: 'arm_base' not in plugin.active)
        raw = status('raw')
        assert not raw.held_resources
        assert raw.details['observation']['position_raw']['state'] == 'measured'
        assert abs(raw.details['observation']['position_raw']['value'] - 550) <= 2
        assert raw.details['task_success_verified'] is False
        evidence['raw'] = raw.details

        gripper_id = ACTION_IDS['gripper']
        schema = next(a['schema'] for a in manifest['actions'] if a['action_id'] == gripper_id)
        provider = plugin.create_primitive_provider(None, None)
        for degrees in (-1, 91):
            params = {'mode': 'absolute', 'target_deg': degrees}
            assert validate_params(schema, params)
            with pytest.raises(ValueError):
                provider.bind_structured(dict(joint='gripper', action_id=gripper_id, params=params))
            rejected = plugin.on_action_command(dict(schema_version=1, command_id=f'outside-{degrees}',
                goal_id='task-goal', goal_revision=1, decision_id='decision', ex_session='ros-integration',
                owner=BINDING.owner, plugin_generation=1, action_id=gripper_id, operation='start',
                params=params, lease_ms=15000))
            assert rejected == {'status': 'rejected', 'reason': 'motion_limits_missing_or_exceeded'}
            assert 'gripper' not in plugin.active

        for degrees in (0, 10, 90):
            params = {'mode': 'absolute', 'target_deg': degrees}
            assert not validate_params(schema, params)
            bound = provider.bind_structured(dict(joint='gripper', action_id=gripper_id, params=params))
            cid = f'absolute-{degrees}'
            submit('gripper', cid, provider.execution_params(bound))
            poll(lambda: status(cid).status == 'succeeded' and 'gripper' not in plugin.active)
            assert status(cid).reason_code == 'command_written'
            poll(lambda: plugin._state('gripper')['last_written_deg'].get('value') == degrees)

        submit('gripper', 'pwm', {'mode': 'absolute', 'target_deg': 75})
        poll(lambda: status('pwm').status == 'succeeded')
        poll(lambda: 'gripper' not in plugin.active)
        pwm = status('pwm')
        assert not pwm.held_resources
        assert pwm.reason_code == 'command_written'
        assert pwm.details['task_success_verified'] is False
        # The next actual state publication also carries the driver command cache.
        poll(lambda: plugin._state('gripper')['last_written_deg'].get('value') == 75)
        assert plugin._state('gripper')['actual_opening_mm']['state'] == 'unsupported'
        assert plugin._state('gripper')['position_raw']['state'] == 'unsupported'
        evidence['pwm'] = pwm.details

        for joint in ('arm_shoulder', 'arm_elbow'):
            submit(joint, joint + '-move', {'target_raw': 550, 'duration_ms': 400})
            poll(lambda: status(joint + '-move').status == 'succeeded' and joint not in plugin.active)
            cid = joint + '-cancel'
            submit(joint, cid, {'target_raw': 620, 'duration_ms': 4000})
            poll(lambda: plugin._state(joint)['command_written']
                 and plugin.active[joint].op is not None
                 and plugin._state(joint)['goal_id'] == plugin.active[joint].op.snapshot()['goal_id'])
            assert plugin.on_action_cancel(cid, 'operator_cancel') == 'requested'
            poll(lambda: status(cid).status == 'canceled' and joint not in plugin.active, timeout=7)
        submit('gripper', 'cancel-pwm', {'mode': 'absolute', 'target_deg': 69})
        assert plugin.on_action_cancel('cancel-pwm', 'operator_cancel') == 'requested'
        poll(lambda: status('cancel-pwm').status == 'canceled' and 'gripper' not in plugin.active)
        assert plugin._state('gripper')['last_written_deg']['value'] == 75

        submit('arm_base', 'cancel', {'target_raw': 650, 'duration_ms': 4000})
        poll(lambda: plugin.active['arm_base'].op is not None
             and plugin.active['arm_base'].op.snapshot()['accepted'] is True
             and plugin._state('arm_base')['command_written']
             and plugin._state('arm_base')['goal_id'] == plugin.active['arm_base'].op.snapshot()['goal_id'])
        cancel_started = time.monotonic()
        # Runtime stop closes ordinary motion admission, but cancellation and the
        # declared safety_stop service must still reach this owned joint.
        manager.runtime_running = lambda: False
        assert plugin.on_action_cancel('cancel', 'integration_runtime_stop') == 'requested'
        poll(lambda: status('cancel').status == 'canceled', timeout=7)
        assert time.monotonic() - cancel_started >= 3.0
        poll(lambda: 'arm_base' not in plugin.active)
        canceled = status('cancel')
        assert not canceled.held_resources
        assert canceled.details['stop_evidence']['scope'] == {
            'load': 'unloaded', 'window_ms': 3000, 'range_raw': 5}
        assert canceled.details['stop_window']['sample_count'] >= 20
        assert canceled.details['stop_window']['eligible'] is True
        assert canceled.details['physical_stop_confirmed'] is False
        evidence['cancel'] = canceled.details

        stop = plugin.stops['arm_base']
        request = stop.call(stop.new_request())
        poll(lambda: request.result() is not None)
        assert request.result().accepted is True
        assert request.result().physical_stop_confirmed is False
        assert request.snapshot()['state'] == 'succeeded'
        evidence['runtime_stopped_service'] = request.snapshot()

        motion = plugin.clients['arm_base']
        goal = motion.new_goal()
        goal.target_raw, goal.duration_ms = 550, 400
        blocked = motion.send_goal(goal)
        assert blocked.snapshot()['state'] == 'rejected'
        assert blocked.snapshot()['reason'] == 'runtime_inactive'
        evidence['runtime_stopped_motion'] = blocked.snapshot()
        (tmp_path / 'integration-evidence.json').write_text(json.dumps(evidence, indent=2) + '\n')
    finally:
        cleanup_errors = []
        observations.close()
        if manager is not None:
            manager.runtime_running = lambda: False
        if facade is not None:
            try:
                facade.close()
            except Exception as exc:
                cleanup_errors.append(exc)
        if manager is not None:
            try:
                manager.close()
            except Exception as exc:
                cleanup_errors.append(exc)
        try:
            ledger.close()
        except Exception as exc:
            cleanup_errors.append(exc)
        if server.poll() is None:
            server.send_signal(signal.SIGINT)
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid, signal.SIGKILL)
            server.wait(timeout=3)
            raise
        finally:
            server_stream.close()
        assert server.returncode == 0, server_log.read_text()
        if cleanup_errors:
            raise RuntimeError('ROS integration cleanup failed: ' +
                               '; '.join(str(exc) for exc in cleanup_errors)) from cleanup_errors[0]
