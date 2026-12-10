"""Run a single isolated EX instance with the actual A.E.B transport and ROS clients.

Source ROS and both joint packages first. Set PYTHONPATH to AstrBotEX and
AEB_CONTROL_DIR to the A.E.B directory containing the adapted control_channel.py.
This module attaches to an existing driver. It never launches one.
"""
from __future__ import annotations

import asyncio
from collections import deque
from contextlib import ExitStack
import importlib
import math
import os
from pathlib import Path
import socket
import sys
import threading
import time
import types
import uuid
from unittest.mock import patch

from astrbot_ex.core.api_server import build_server
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from jetmax_joint_interfaces.msg import JointState

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.package_plugins import package_plugins
from provider_options import model_backend_from_environment, provider_fingerprint

JOINTS = ('arm_base', 'arm_shoulder', 'arm_elbow', 'gripper')
ACTIVE = {'idle', 'binding', 'ready', 'submitting', 'running', 'next'}


def until(predicate, seconds, reason):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(.01)
    raise TimeoutError(reason)


def action_fields(action):
    if not isinstance(action, dict):
        return None
    return {key: action.get(key) for key in ('joint', 'action_id', 'params')}


class DriverObserver:
    """Observe published evidence independently of the EX plugin's subscriptions."""
    def __init__(self):
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('trial_observer_' + uuid.uuid4().hex[:8], context=self.context)
        self.lock = threading.Lock()
        self.history = deque(maxlen=12000)
        self.latest = {}
        for joint in JOINTS:
            self.node.create_subscription(JointState, f'/jetmax_hw/{joint}/state', self.receive, 10)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def receive(self, msg):
        sample = {'state_confirmed_ns': time.monotonic_ns()}
        for key in ('joint', 'session_id', 'backend', 'goal_id', 'control_enabled', 'phase',
                    'feedback_valid', 'position_raw', 'target_raw', 'target_deg', 'last_written_deg',
                    'command_written', 'tolerance_raw', 'write_started_ns', 'write_finished_ns'):
            value = getattr(msg, key)
            sample[key] = None if isinstance(value, float) and not math.isfinite(value) else value
        with self.lock:
            self.history.append(sample)
            self.latest[msg.joint] = sample

    def session(self, kind, joints):
        with self.lock:
            if any(j not in self.latest for j in joints):
                return None
            states = [self.latest[j] for j in joints]
        if any(s['backend'] != kind or not s['control_enabled'] for s in states):
            raise RuntimeError('driver backend/control does not match trial')
        ids = {s['session_id'] for s in states}
        if len(ids) != 1 or not all(ids):
            raise RuntimeError('multiple or missing driver sessions')
        if any(time.monotonic_ns() - s['state_confirmed_ns'] > 600_000_000 for s in states):
            return None
        return ids.pop()

    def confirmed(self, sent, session):
        with self.lock:
            samples = tuple(self.history)
        for s in samples:
            if (s['goal_id'] != sent['goal_id'] or s['session_id'] != session
                    or s['state_confirmed_ns'] < sent['ros_submit_ns'] or not s['command_written']
                    or not s['write_finished_ns']):
                continue
            if s['joint'] == 'gripper':
                if s['last_written_deg'] == sent.get('target_deg') == s['target_deg']:
                    return s
            elif (s['feedback_valid'] and s['target_raw'] == sent.get('target_raw')
                  and s['tolerance_raw'] >= 0 and abs(s['position_raw'] - s['target_raw']) <= s['tolerance_raw']):
                return s
        return None

    def close(self):
        self.executor.shutdown(timeout_sec=3)
        self.thread.join(3)
        self.node.destroy_node()
        self.context.try_shutdown()


def aeb_module(directory):
    directory = Path(directory)
    if not (directory / 'control_channel.py').is_file():
        raise ValueError('set AEB_CONTROL_DIR to the installed, adapted A.E.B plugin directory')
    name = '_jetmax_trial_aeb_' + uuid.uuid4().hex
    package = types.ModuleType(name)
    package.__path__ = [str(directory)]
    sys.modules[name] = package
    return importlib.import_module(name + '.control_channel')


class TrialStack:
    def __init__(self, output, *, decision_backend, group, backend_kind, limits,
                 expected_session=None, worldstate_bindings=None, aeb_dir=None, load="unloaded"):
        if backend_kind not in ('fake', 'real') or (backend_kind == 'real' and not expected_session):
            raise ValueError('a real attachment requires an explicitly identified driver session')
        self.output = Path(output)
        self.decision_backend = decision_backend
        self.group, self.backend_kind, self.limits = group, backend_kind, limits
        self.expected_session = expected_session
        self.load = load
        self.worldstate_bindings = worldstate_bindings
        self.aeb = aeb_module(aeb_dir or os.environ.get('AEB_CONTROL_DIR', ''))
        self.sends = []
        self.release = self.release_check = None

    def __enter__(self):
        stack = self.cleanup = ExitStack()
        try:
            self._open(stack)
        except BaseException:
            stack.close()
            raise
        return self

    def _open(self, stack):
        self.output.mkdir(parents=True, exist_ok=True)
        instance = self.output / 'ex-instance'
        instance.mkdir(mode=0o700)
        stack.enter_context(patch.dict(os.environ, {'ASTRBOTEX_DATA_DIR': str(instance)}))
        self.observer = DriverObserver()
        stack.callback(self.observer.close)
        self.session_id = until(lambda: self.observer.session(self.backend_kind, self.limits),
                                18, 'driver states unavailable')
        if self.expected_session and self.session_id != self.expected_session:
            raise ValueError('driver session changed')
        self.server = server = build_server('127.0.0.1', 0, 30)
        stack.callback(server.server_close)
        for archive in package_plugins(self.output / 'plugins'):
            if archive.stem == 'jetmax_joint' or self.worldstate_bindings:
                server.local_plugins.install_zip(archive)
        plugins = server.local_plugins
        plugins.update_config('jetmax_joint', {'joint_control': {
            'enabled': True, 'load': self.load, 'backend': self.backend_kind, 'limits': self.limits}})
        ros = plugins.get_ros2('jetmax_joint')
        enabled = {j + '_' + kind for j in self.limits for kind in ('state', 'move', 'stop')}
        plugins.update_ros2('jetmax_joint', {p['id']: {'enabled': p['id'] in enabled}
                            for p in ros['ports']}, ros['revision'])
        plugins.set_enabled('jetmax_joint', True)
        if self.worldstate_bindings:
            cfg = plugins.get_ros2('worldstate')
            plugins.update_ros2('worldstate', self.worldstate_bindings, cfg['revision'])
            plugins.set_enabled('worldstate', True)
        server.environment_manager.select('ros2')
        until(lambda: server.environment_manager.snapshot()['phase'] == 'idle', 12,
              'EX ROS environment did not initialize')
        decisions = server.decision_service
        server.controller.change_mode('decision')
        def stop_done():
            with decisions._condition:
                return not decisions._stop_pending and decisions.goals.current()[2] == 'idle'
        until(stop_done, 10, 'control-mode change stop pending')
        decisions.replace_backend(self.group, lambda: self.decision_backend)
        decisions.set_mode('execute')
        until(stop_done, 10, 'decision-mode change stop pending')
        server.controller.start()
        self.provider = decisions.primitives.provider
        self.plugin = server.controller.runtime.registry.get('jetmax_joint').plugin
        def ready():
            with self.plugin.lock:
                return all(self.plugin._fresh(j, time.monotonic_ns())
                           and self.plugin.clients[j].status()['server_ready'] for j in self.limits)
        until(ready, 15, 'EX plugin lacks fresh states or action servers')

        # Observe the actual rclpy send, including submissions refused by a server.
        original_send = ActionClient.send_goal_async
        def send(client, goal, *args, **kwargs):
            item = {'ros_submit_ns': time.monotonic_ns(), 'goal_id': bytes(kwargs['goal_uuid'].uuid).hex()}
            for key in ('target_raw', 'target_deg', 'duration_ms'):
                if hasattr(goal, key):
                    item[key] = getattr(goal, key)
            self.sends.append(item)
            return original_send(client, goal, *args, **kwargs)
        stack.enter_context(patch.object(ActionClient, 'send_goal_async', send))
        native_params = self.provider.execution_params
        def guarded(binding):
            if self.backend_kind == 'real':
                actual = action_fields(binding)
                if (self.release is None or self.release != actual or
                        self.observer.session('real', self.limits) != self.expected_session):
                    raise ValueError('trial_single_goal_not_authorized')
                self.release = None
                if self.release_check is not None and self.release_check() is not True:
                    raise ValueError('trial_fresh_state_release_check_failed')
            return native_params(binding)
        stack.enter_context(patch.object(self.provider, 'execution_params', guarded))
        self.stop_requests = []
        native_stop = self.plugin._request_stop
        def observed_stop(entry, reason, *, external=False):
            if not entry.cancel_reason:
                self.stop_requests.append({'ns': time.monotonic_ns(), 'command_id': entry.command['command_id'],
                                           'joint': entry.joint, 'reason': reason, 'external': external})
            return native_stop(entry, reason, external=external)
        stack.enter_context(patch.object(self.plugin, '_request_stop', observed_stop))
        self._open_peer(stack)

    def _open_peer(self, stack):
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            port = s.getsockname()[1]
        self.loop = asyncio.new_event_loop()
        stack.callback(self.loop.close)
        self.peer_id = 'ex-trial-' + uuid.uuid4().hex[:10]
        self.control = self.aeb.ControlChannel(peer_id=self.peer_id, robot_id='jetmax', port=port)
        self.loop.run_until_complete(self.control.start())
        stack.callback(lambda: self.loop.run_until_complete(self.control.close()))
        self.server.connections.create({'id': 'trial', 'name': 'JetMax experiment', 'type': 'zmq_client',
            'enabled': False, 'config': {'endpoint': self.control.endpoint, 'identity': self.peer_id,
            'channel': 'control', 'protocol_profile': 'astrbotex', 'upper_robot_id': 'jetmax',
            'upper_route_refs': 'joint-trial'}})
        self.server.connections.start('trial')
        async def handshake():
            for _ in range(150):
                if self.control.peer in self.control.online_peers():
                    return await self.control.capabilities(self.control.peer, refresh=True)
                await asyncio.sleep(.05)
            raise TimeoutError('A.E.B handshake')
        caps = self.loop.run_until_complete(handshake())
        if not caps['input_ready']:
            raise RuntimeError('A.E.B ingress unavailable: ' + str(caps.get('input_ready_reason')))
        self.capabilities = caps

    def submit(self, text, *, structured_action=None, timeout_s=12, request_id=None, expected_action=None, release_check=None):
        if self.backend_kind == 'real' and not expected_action:
            raise ValueError('real submission requires the exact authorized action')
        self.release = action_fields(expected_action)
        self.release_check = release_check
        token = uuid.uuid4().hex
        seg = {'segment_id': 'step-0', 'ordinal': 0, 'text': text}
        if structured_action is not None:
            seg['structured_action'] = structured_action
        payload = {'schema': 'aeb.upper_steps.v1', 'request_id': request_id or 'req-' + token,
                   'plan_id': 'plan-' + token, 'plan_revision': 1, 'batch_id': token, 'robot_id': 'jetmax',
                   'route_ref': 'joint-trial', 'ex_session': self.capabilities['ex_session'],
                   'catalog_version': self.provider.catalog['catalog_version'], 'prompt_version': 'matrix-v1',
                   'visibility': 'decision_only', 'segments': [seg]}
        frozen = {k: payload[k] for k in ('batch_id', 'request_id', 'ex_session', 'robot_id', 'route_ref')}
        frozen.update(payload=payload, payload_hash=self.aeb.payload_hash(payload), first_ordinal=0, last_ordinal=0)
        entered = time.monotonic_ns()
        cursor, stop_cursor = len(self.sends), len(self.stop_requests)
        try:
            try:
                outcome = self.loop.run_until_complete(self.control.inject(self.control.peer, frozen)).to_dict()
            except Exception as exc:
                outcome = {'status': 'delivery_unknown', 'batch_id': token, 'request_id': payload['request_id'],
                           'error_code': type(exc).__name__}
            return self._collect(token, payload['request_id'], entered, outcome, cursor, stop_cursor, timeout_s)
        finally:
            self.release = self.release_check = None

    def submit_upper(self, text, generate, *, timeout_s=12):
        """Use the installed AstrBot adapter's genuine Tool Call/A.E.B path on a fake driver."""
        if self.backend_kind != 'fake':
            raise ValueError('submit_upper is restricted to fake drivers')
        from plugins.astrbot.astrbot_plugin_jetmax_tools.upper_tools import run_tool_call
        entered, event = time.monotonic_ns(), uuid.uuid4().hex
        cursor, stop_cursor = len(self.sends), len(self.stop_requests)
        rpc = {'upper_calls': 0}
        async def measured(text, tools, image_url):
            start = time.monotonic_ns()
            rpc['upper_calls'] += 1
            try:
                response = await generate(text, tools, image_url)
                names, arguments, model = response
            except Exception as exc:
                rpc['upper_error_type'] = type(exc).__name__
                raise
            finally:
                rpc['upper_rpc_ms'] = (time.monotonic_ns() - start) / 1e6
            rpc.update(observed_model=model,
                       host_model_elapsed_ms=getattr(response, 'model_elapsed_ms', None))
            return names, arguments, model
        try:
            receipt = self.loop.run_until_complete(
                run_tool_call(self.control, 'joint-trial', event, text, measured))
        except Exception as exc:
            # Whitelist adapter refusals. SDK errors may contain response bodies or credentials.
            refusals = {'expected one advertised tool', 'invalid tool arguments', 'tool and joint disagree',
                        'expected integer motion parameters', 'image observation omitted',
                        'visual claim without a camera observation'}
            if rpc.get('upper_error_type'):
                receipt = {'status': 'upper_failed', 'sent': False, 'error_code': rpc['upper_error_type']}
            elif isinstance(exc, ValueError) and str(exc) in refusals:
                receipt = {'status': 'rejected', 'sent': False, 'error_code': str(exc)}
            else:
                receipt = {'status': 'delivery_unknown', 'error_code': type(exc).__name__}
        upper = {**rpc, **{k: receipt.get(k) for k in
                 ('upper_model', 'upper_generation_ms', 'upper_start_ns', 'upper_end_ns')}}
        try:
            row = self._collect(receipt.get('batch_id'), receipt.get('request_id'), entered, receipt,
                                cursor, stop_cursor, timeout_s)
        except TimeoutError as exc:
            if hasattr(exc, 'trial_trace'):
                exc.trial_trace['upper'] = upper
                exc.trial_trace['source_event_id'] = event
            raise
        row['source_event_id'] = event
        row['upper'] = upper
        row['refusal_layer'] = 'upper' if not receipt.get('batch_id') else None
        return row

    def _collect(self, token, request_id, entered, outcome, cursor, stop_cursor, timeout_s):
        status, failure = {}, None
        if outcome['status'] in ('received', 'injected'):
            def terminal():
                snap = self.server.decision_service.primitives.status()
                return snap if snap['batch_id'] == token and snap['phase'] not in ACTIVE else None
            try:
                # Continue receiving control hello frames during a long model request.
                status = self.loop.run_until_complete(asyncio.to_thread(
                    until, terminal, timeout_s, 'missing terminal EX status'))
            except TimeoutError as exc:
                failure = exc
                snap = self.server.decision_service.primitives.status()
                if snap['batch_id'] == token:
                    status = snap
        else:
            snap = self.server.decision_service.primitives.status()
            if token and snap['batch_id'] == token:
                status = snap
        sends = self.sends[cursor:]
        confirmed = None
        if sends:
            confirmed = self.observer.confirmed(sends[0], self.session_id)
        if sends and status.get('phase') == 'completed' and confirmed is None:
            try:
                confirmed = until(lambda: self.observer.confirmed(sends[0], self.session_id),
                                  2, 'completed EX action has no matching independent ROS state')
            except TimeoutError as exc:
                failure = exc
        step = (status.get('steps') or [{}])[0]
        binding = step.get('binding') or {}
        row = {'request_id': request_id, 'group': self.group, 'driver_backend': self.backend_kind,
                'driver_session': self.session_id, 'receipt': outcome, 'pipeline': status,
                'actual_action': action_fields(binding) if binding.get('action_id') else None,
                'ros_send_attempts': sends, 'stop_requests': self.stop_requests[stop_cursor:], 'state_confirmation': confirmed,
                'timings': {'entered_ns': entered, 'finished_ns': time.monotonic_ns(),
                            'ros_submit_ns': sends[0]['ros_submit_ns'] if sends else None,
                            'state_confirmed_ns': confirmed['state_confirmed_ns'] if confirmed else None}}
        if failure is not None:
            row['error_type'] = type(failure).__name__
            row['error'] = str(failure)
            failure.trial_trace = row
            raise failure
        return row

    def __exit__(self, *exception):
        return self.cleanup.__exit__(*exception)
