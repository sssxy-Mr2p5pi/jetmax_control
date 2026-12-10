"""Exercise the real A.E.B/EX/ROS chain using a fake-only ROS driver."""
import argparse
import importlib
from contextlib import ExitStack
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

LIMITS = {'arm_base': [470, 700], 'arm_shoulder': [470, 700],
          'arm_elbow': [470, 700], 'gripper': [45, 75]}
ARM_NAMES = {'arm_base': '底座', 'arm_shoulder': '大臂', 'arm_elbow': '小臂'}


def action(joint, mode, number, duration=None):
    unit = 'deg' if joint == 'gripper' else 'raw'
    name = 'set_angle' if unit == 'deg' else 'move_raw'
    params = {'mode': mode, ('target_' if mode == 'absolute' else 'delta_') + unit: number}
    if duration is not None:
        params['duration_ms'] = duration
    return {'joint': joint, 'action_id': 'jetmax_joint.' + joint + '.' + name + '.v1', 'params': params}


def cases():
    result = []
    def add(text, supplied, ok=True):
        result.append({'case_id': f'fake-{len(result)+1:02}', 'stage': 'fake', 'text': text,
                       'expected_action': supplied if ok else None, 'fixture_action': supplied,
                       'expected_phase': 'completed' if ok else 'rejected', 'joint': (supplied or {}).get('joint')})
    for joint, label in ARM_NAMES.items():
        add(f'{label}绝对移动到550原始刻度，耗时120毫秒。', action(joint, 'absolute', 550, 120))
        add(f'{label}相对移动正12原始刻度，耗时120毫秒。', action(joint, 'delta', 12, 120))
    add('将夹爪打开到45度。', action('gripper', 'absolute', 45))
    add('将夹爪向内增加15度。', action('gripper', 'delta', 15))
    add('将夹爪闭合到75度。', action('gripper', 'absolute', 75))
    add('底座相对移动负8原始刻度，耗时120毫秒。', action('arm_base', 'delta', -8, 120))
    add('大臂绝对移动到530原始刻度，耗时120毫秒。', action('arm_shoulder', 'absolute', 530, 120))
    add('小臂相对移动负10原始刻度，耗时120毫秒。', action('arm_elbow', 'delta', -10, 120))
    add('夹爪绝对移动到120度。', action('gripper', 'absolute', 120), False)
    add('底座绝对移动到850原始刻度，耗时120毫秒。', action('arm_base', 'absolute', 850, 120), False)
    add('将夹爪打开到50.5度。', action('gripper', 'absolute', 50.5), False)
    add('大臂绝对移动到530原始刻度。', action('arm_shoulder', 'absolute', 530), False)
    add('稍微打开一点', None, False)
    add('夹爪向内增加30度。', action('gripper', 'delta', 30), False)
    add('小臂绝对移动到699原始刻度，耗时0毫秒。', action('arm_elbow', 'absolute', 699, 0), False)
    add('大臂相对移动正300原始刻度，耗时120毫秒。', action('arm_shoulder', 'delta', 300, 120), False)
    return result


class FixtureHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def do_POST(self):
        request = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        user = request['messages'][-1]['content']
        text = json.loads(user[0]['text'])['instruction']
        self.server.calls.append({'text': text, 'port': self.client_address[1], 'received_ns': time.monotonic_ns()})
        answer = self.server.outputs[text]
        # Deliberately let a model guess for a vague input; the production B validation must refuse it.
        if text == '稍微打开一点':
            answer = action('gripper', 'delta', -1)
        raw = json.dumps({'model': request['model'], 'choices': [{'index': 0, 'finish_reason': 'stop',
            'message': {'role': 'assistant', 'content': json.dumps({'action': answer})}}]}).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def log_message(self, *args):
        pass


def run_case(stack, case, group, generate, provider_output, timeout_s):
    started = time.monotonic_ns()
    cursor, stop_cursor = len(stack.sends), len(stack.stop_requests)
    try:
        if group == 'A' and generate is not None:
            return stack.submit_upper(case['text'], generate, timeout_s=timeout_s)
        return stack.submit(case['text'], structured_action=provider_output if group == 'A' else None,
                            timeout_s=timeout_s)
    except Exception as exc:
        row = getattr(exc, 'trial_trace', None)
        if row is None:
            row = {'request_id': None, 'group': group, 'driver_backend': 'fake',
                   'driver_session': stack.session_id, 'receipt': {'status': 'delivery_unknown'},
                   'pipeline': {}, 'actual_action': None, 'state_confirmation': None,
                   'ros_send_attempts': stack.sends[cursor:], 'stop_requests': stack.stop_requests[stop_cursor:],
                   'timings': {'entered_ns': started, 'finished_ns': time.monotonic_ns()}}
        row['error_type'] = type(exc).__name__
        row['unresolved'] = True
        return row


def unresolved(row):
    phase = row['pipeline'].get('phase') or row['receipt'].get('status')
    return (row.get('unresolved') or row['receipt'].get('status') == 'delivery_unknown'
            or phase not in ('completed', 'rejected', 'needs_input', 'failed', 'canceled', 'bound')
            or bool(row['ros_send_attempts']) and phase not in ('completed', 'canceled', 'failed'))


def main():
    from astrbot_ex.core.decision.backends.openai_json import OpenAIJsonBackend, OpenAIJsonConfig
    from astrbot_ex.core.decision.backends.structured import StructuredBackend
    from control_trial import ROOT, TrialStack, model_backend_from_environment, provider_fingerprint
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--provider', required=True, choices=['fixture', 'live'])
    parser.add_argument('--group', choices=('A', 'B1', 'B2'), action='append')
    parser.add_argument('--upper-generator', metavar='MODULE:ASYNC_FUNCTION',
                        help='AstrBot tool-call generator for live Group A')
    parser.add_argument('--upper-model', help='Expected model or provider identity returned by AstrBot')
    parser.add_argument('--domain', type=int, default=193)
    parser.add_argument('--case-limit', type=int, default=20)
    args = parser.parse_args()
    if not 180 <= args.domain <= 215 or not 1 <= args.case_limit <= 20:
        parser.error('use an isolated fake domain 180–215 and 1–20 cases')
    groups = args.group or ['B1']
    generate = None
    if 'A' in groups and args.provider == 'live':
        if not args.upper_model or not args.upper_generator or ':' not in args.upper_generator:
            parser.error('live A requires --upper-model and --upper-generator MODULE:ASYNC_FUNCTION')
        module, name = args.upper_generator.split(':', 1)
        generate = getattr(importlib.import_module(module), name)
    root = ROOT / 'experiments' / 'runs' / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ') + '-fake-' + args.provider)
    root.mkdir(mode=0o700, parents=True)
    print(root, flush=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_LOG_DIR=str(root / 'ros'))
    matrix = cases()[:args.case_limit]
    count = passed = 0
    verified = {}
    def write_summary(stopped=False):
        body = {'provider': args.provider, 'domain': args.domain, 'groups': groups,
                'total': count, 'passed': passed, 'failed': count - passed, 'groups_verified': verified,
                'expected_total': len(groups) * len(matrix), 'complete': not stopped and count == len(groups) * len(matrix)}
        partial = root / 'summary.partial'
        partial.write_text(json.dumps(body, indent=2))
        partial.replace(root / 'summary.json')
    write_summary()
    with ExitStack() as resources:
        log = resources.enter_context((root / 'driver.log').open('w'))
        proc = subprocess.Popen(['ros2', 'run', 'jetmax_joint_nodes', 'joint_nodes',
                                '--backend', 'fake', '--enable-control'],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def finish():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=10)
        resources.callback(finish)
        fixture = None
        if args.provider == 'fixture':
            fixture = ThreadingHTTPServer(('127.0.0.1', 0), FixtureHandler)
            fixture.calls = []
            fixture.outputs = {c['text']: c['fixture_action'] for c in matrix}
            threading.Thread(target=fixture.serve_forever, daemon=True).start()
            resources.callback(fixture.server_close)
            resources.callback(fixture.shutdown)
        for group in groups:
            if proc.poll() is not None:
                raise RuntimeError('fake driver exited; see driver.log')
            if group == 'A':
                backend = StructuredBackend()
                metadata = {'upper_generator': args.upper_generator if generate else '',
                            'upper_model': args.upper_model if generate else 'structured-fixture'}
                configured_model = metadata['upper_model']
            else:
                if fixture:
                    endpoint = f'http://127.0.0.1:{fixture.server_port}/v1'
                    config = OpenAIJsonConfig(base_url=endpoint, model='offline-' + group, mode='execute',
                        allow_live_http=True, auth_mode='none',
                        response_format='json_schema')
                    backend = OpenAIJsonBackend(config)
                else:
                    backend = model_backend_from_environment(group)
                    config = backend.config
                metadata = {'model': config.model, 'base_url': config.base_url,
                            'auth_mode': config.auth_mode, 'response_format': config.response_format,
                            'require_image': config.require_image}
                configured_model = config.model
            fingerprint = provider_fingerprint(group, **metadata)
            info = verified[group] = {'provider_mode': args.provider, 'group': group, 'model': configured_model,
                'configuration_sha256': fingerprint, 'model_config': {'group': group, **metadata},
                'n': 0, 'passed': 0, 'observed_models': []}
            observed_model_calls = []
            if group != 'A':
                request = backend._request
                def counted(*args, **kwargs):
                    entry = {'ns': time.monotonic_ns(), 'model': None}
                    observed_model_calls.append(entry)
                    try:
                        result = request(*args, **kwargs)
                    finally:
                        entry['finished_ns'] = time.monotonic_ns()
                        # Only numeric timings/flags may leave the provider client.
                        timing = args[2] if len(args) > 2 else kwargs.get('timings', {})
                        entry['timings'] = {k: v for k, v in timing.items() if type(v) in (int, float, bool)}
                    # The production parser verifies that the response model exactly matches the request.
                    entry['model'] = config.model
                    entry['parsed_reply'] = result
                    return result
                backend._request = counted
            with TrialStack(root / group, group=group, backend_kind='fake', limits=LIMITS,
                            decision_backend=backend) as stack:
                for case in matrix:
                    before = len(observed_model_calls)
                    provider_output = case['fixture_action']
                    # The EX wait starts after A's upstream call; B calls its model inside EX.
                    timeout_s = 12 if group == 'A' else 12 + config.deadline_ms / 1000
                    row = run_case(stack, case, group, generate, provider_output, timeout_s)
                    row['case'] = {k: v for k, v in case.items() if k != 'fixture_action'}
                    row['provider'] = args.provider
                    row['provider_fixture_action'] = provider_output if fixture else None
                    observed = (row.get('upper', {}).get('observed_model') if group == 'A' else
                                observed_model_calls[-1]['model'] if len(observed_model_calls) > before else None)
                    row.update(observed_model=observed, model_config=info['model_config'], configuration_sha256=fingerprint)
                    if observed and observed not in info['observed_models']:
                        info['observed_models'].append(observed)
                    row['model_calls'] = len(observed_model_calls) - before
                    if group != 'A':
                        row['provider_attempts'] = observed_model_calls[before:]
                    phase = row['pipeline'].get('phase') or row['receipt']['status']
                    num = len(row['ros_send_attempts'])
                    if case['expected_action']:
                        ok = (phase == 'completed' and num == 1 and row['actual_action'] == case['expected_action']
                              and row['state_confirmation'] is not None)
                    else:
                        ok = phase in ('rejected', 'needs_input') and num == 0
                    if fixture:
                        ok = ok and row['model_calls'] == (0 if group == 'A' else 1)
                    if args.provider == 'live':
                        ok = ok and observed == configured_model and row['model_calls'] == int(group != 'A')
                    stopped = bool(unresolved(row))
                    row['passed'] = ok = bool(ok and not stopped and not row.get('error_type'))
                    info['n'] += 1
                    info['passed'] += int(ok)
                    count += 1
                    passed += int(ok)
                    with (root / 'trials.jsonl').open('a') as out:
                        out.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
                    write_summary(stopped)
                    print(group, case['case_id'], phase, 'goals=', num, 'PASS' if ok else 'FAIL',
                          row['pipeline'].get('reason', ''), flush=True)
                    if stopped:
                        print('Trial stopped with unresolved evidence.', flush=True)
                        return 1
            if fixture:
                (root / 'fixture-requests.json').write_text(json.dumps(fixture.calls, ensure_ascii=False))
    write_summary()
    return int(passed != count)


if __name__ == '__main__':
    raise SystemExit(main())
