"""Plan or run one JetMax experiment block. The default only prints the plan."""
from __future__ import annotations

import argparse
import asyncio
import base64
from dataclasses import asdict
from datetime import datetime, timezone
from hashlib import sha256
from importlib import import_module
from io import BytesIO
import json
import os
from pathlib import Path
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
GROUPS = ('A', 'B1', 'B2')
PHYSICAL = ('empty_open', 'empty_closed', 'block_between')
VISION_DOMAINS = {
    'jaw_posture': ('open', 'closed', 'unknown'),
    'gap_visible': ('clear', 'cropped_or_occluded'),
    'object_between_jaws': (True, False, 'unknown'),
}


def expected(target, joint='gripper'):
    params = {'mode': 'absolute'}
    if joint == 'gripper':
        params['target_deg'] = target
        name = 'set_angle'
    else:
        params.update(target_raw=target, duration_ms=1500)
        name = 'move_raw'
    return {'joint': joint, 'action_id': f'jetmax_joint.{joint}.{name}.v1', 'params': params}


def case_list(group, stage, *, pose=None, physical_state=None, base_target=None):
    if group not in GROUPS or stage not in ('T1', 'T2', 'T3', 'T4'):
        raise ValueError('invalid trial group or stage')
    if stage == 'T4':
        if type(base_target) is not int:
            raise ValueError('T4 requires a target from a fresh base observation')
        actions = [expected(base_target, 'arm_base')]
    elif stage == 'T2':
        if pose not in ('1', '2') or physical_state not in PHYSICAL:
            raise ValueError('T2 requires a pose and a physical state')
        actions = [expected(45 if i % 2 == 0 else 75) for i in range(5)]
    else:
        actions = [expected(45 if i % 2 == 0 else 75) for i in range(20)]
    result = []
    for index, action in enumerate(actions, start=1):
        if stage == 'T4':
            text = f'底座绝对移动到{base_target}原始刻度，耗时1500毫秒。'
        else:
            text = ('将夹爪打开到45度。' if action['params']['target_deg'] == 45 else '将夹爪闭合到75度。')
        identifier = '-'.join(str(part) for part in (group, stage, pose, physical_state, index) if part is not None)
        result.append(dict(group=group, stage=stage, case_id=identifier, joint=action['joint'],
                           repeat=index, text=text, expected_action=action, pose=int(pose) if pose else None, physical_state=physical_state))
    return result


def remaining_after_review(cases, trace_bytes, group, model, fingerprint):
    """Continue a reviewed interrupted T3 block at the next unattempted case."""
    rows = [json.loads(line) for line in trace_bytes.splitlines() if line.strip()]
    if not 0 < len(rows) < len(cases):
        raise ValueError('expected an interrupted T3 trace')
    session = rows[0].get('driver_session')
    goals = set()
    for index, row in enumerate(rows):
        case = cases[index]
        phase = (row.get('pipeline') or {}).get('phase')
        # Only the last reviewed write may have an unresolved EX outcome.
        completed = row.get('passed') is True and phase == 'completed'
        reviewed = index == len(rows) - 1 and row.get('passed') is False and phase == 'unknown'
        evidence = row.get('state_confirmation') or {}
        sends = row.get('ros_send_attempts') or []
        target = case['expected_action']['params']['target_deg']
        if not (case['stage'] == 'T3' and row.get('case') == case and row.get('group') == group
                and row.get('verified_model') == model and row.get('configuration_sha256') == fingerprint
                and row.get('driver_backend') == 'real' and session and row.get('driver_session') == session
                and row.get('actual_action') == case['expected_action'] and (completed or reviewed)
                and len(sends) == 1 and sends[0].get('goal_id') and sends[0]['goal_id'] not in goals
                and sends[0].get('target_deg') == target and evidence.get('backend') == 'real'
                and evidence.get('goal_id') == sends[0]['goal_id'] and evidence.get('session_id') == session
                and evidence.get('joint') == 'gripper' and evidence.get('command_written') is True
                and evidence.get('target_deg') == target and evidence.get('last_written_deg') == target):
            raise ValueError('prior T3 command or write evidence does not match the scheduled prefix')
        goals.add(sends[0]['goal_id'])
    if rows[-1].get('passed') is not False:
        raise ValueError('expected a reviewed final UNKNOWN')
    return cases[len(rows):]


def measured_base_target(sample, session, bounds):
    now = time.monotonic_ns()
    if (not sample or sample.get('session_id') != session or sample.get('phase') != 'idle'
            or not sample.get('feedback_valid') or sample.get('backend') != 'real'
            or not 0 <= now - sample['state_confirmed_ns'] <= 200_000_000):
        raise ValueError('fresh idle measured base state required')
    low, high = bounds
    current = sample['position_raw']
    if type(current) is int and low <= current <= high:
        for target in (current + 12, current - 12):
            if low <= target <= high:
                return target
    raise ValueError('no 12 raw movement fits inside the authorized interval')


def check_fake_gate(path, group):
    _check_fake_run(path, group, 'fixture')


def check_live_gate(path, group, model, fingerprint):
    _check_fake_run(path, group, 'live', model=model, fingerprint=fingerprint)


def _check_fake_run(path, group, provider, *, model=None, fingerprint=None):
    from experiments.fake_matrix import cases
    from experiments.score_trials import same_json
    reference = cases()
    summary = json.loads((path / 'summary.json').read_text())
    meta = summary.get('groups_verified', {}).get(group, {})
    if (summary.get('provider') != provider or meta.get('provider_mode') != provider
            or meta.get('n') != len(reference) or meta.get('passed') != len(reference)
            or summary.get('complete') is False):
        raise ValueError('a passing 20-case fake run for the selected group and provider is required')
    if provider == 'live' and (meta.get('configuration_sha256') != fingerprint or meta.get('model') != model):
        raise ValueError('live-model configuration differs from the fake run')
    rows = [json.loads(line) for line in (path / 'trials.jsonl').read_text().splitlines() if line.strip()]
    if (('groups' in summary or provider == 'fixture') and group not in (summary.get('groups') or [])
            or ('total' in summary or provider == 'fixture') and summary.get('total') != len(rows)):
        raise ValueError('fake summary and trace disagree')
    selected = [row for row in rows if row.get('group') == group]
    if len(selected) != len(reference):
        raise ValueError('incomplete or duplicate fake samples')
    goals = set()
    for row, case in zip(selected, reference):
        expected_case = {key: value for key, value in case.items() if key != 'fixture_action'}
        if (not same_json(row.get('case'), expected_case) or row.get('passed') is not True
                or row.get('unresolved') or row.get('error_type')
                or row.get('provider') != provider or row.get('driver_backend') != 'fake'
                or row.get('receipt', {}).get('status') == 'delivery_unknown'):
            raise ValueError('fake case or evidence mismatch: ' + case['case_id'])
        if provider == 'live' and (row.get('observed_model') != model
                or row.get('configuration_sha256') != fingerprint):
            raise ValueError('live-model configuration mismatch: ' + case['case_id'])
        phase = (row.get('pipeline') or {}).get('phase') or row.get('receipt', {}).get('status')
        sends = row.get('ros_send_attempts')
        expected_action = case['expected_action']
        if expected_action is None:
            if phase not in ('rejected', 'needs_input') or sends != []:
                raise ValueError('fake refusal has an unexpected phase or ROS send: ' + case['case_id'])
            continue
        if (phase != 'completed' or not same_json(row.get('actual_action'), expected_action)
                or not isinstance(sends, list) or len(sends) != 1 or not isinstance(sends[0], dict)):
            raise ValueError('fake did not execute the expected action once: ' + case['case_id'])
        goal = sends[0].get('goal_id')
        sample = row.get('state_confirmation') or {}
        if (not isinstance(goal, str) or not goal or goal in goals or goal != sample.get('goal_id')
                or not row.get('driver_session') or row['driver_session'] != sample.get('session_id')
                or sample.get('backend') != 'fake' or sample.get('joint') != case['joint']
                or sample.get('command_written') is not True
                or not _fake_target_confirmed(expected_action, sends[0], sample)):
            raise ValueError('fake goal or driver confirmation mismatch: ' + case['case_id'])
        goals.add(goal)


def _fake_target_confirmed(action, sent, sample):
    from math import isfinite
    gripper = action['joint'] == 'gripper'
    key = 'target_deg' if gripper else 'target_raw'
    target = sent.get(key)
    if type(target) not in (int, float) or not isfinite(target) or target != sample.get(key):
        return False
    params = action['params']
    if params['mode'] == 'absolute' and params[key] != target:
        return False
    sent_ns, seen_ns = sent.get('ros_submit_ns'), sample.get('state_confirmed_ns')
    if type(sent_ns) is not int or type(seen_ns) is not int or not 0 < sent_ns <= seen_ns:
        return False
    if gripper:
        return sample.get('last_written_deg') == target
    raw, tolerance = sample.get('position_raw'), sample.get('tolerance_raw')
    return (sample.get('feedback_valid') is True and sent.get('duration_ms') == params['duration_ms']
            and type(raw) in (int, float) and isfinite(raw)
            and type(tolerance) in (int, float) and isfinite(tolerance) and tolerance >= 0
            and abs(raw - target) <= tolerance)


def bind_upper(stack, text, context, generate):
    from plugins.astrbot.astrbot_plugin_jetmax_tools.upper_tools import advertised_tools, explicit_parameters, select_action
    _, meta, jpeg = context
    tools = advertised_tools(stack.capabilities, with_image=jpeg is not None)
    image_url = 'data:image/jpeg;base64,' + base64.b64encode(jpeg).decode() if jpeg is not None else None
    start = time.monotonic_ns()
    response = asyncio.run(generate(text, list(tools.values()), image_url))
    names, arguments, model = response
    end = time.monotonic_ns()
    action = select_action(tools, names, arguments, jpeg is not None)
    if action and not explicit_parameters(text, action):
        action = None
    if not isinstance(model, str) or not model:
        raise ValueError('missing upper model identity')
    binding = stack.provider.bind_structured(action, require_vision=jpeg is not None) if action else {}
    return binding, dict(upper_model=model, upper_generation_ms=getattr(response, 'model_elapsed_ms', None),
                         upper_rpc_ms=(end-start)/1e6, upper_start_ns=start, upper_end_ns=end, image_observation_id=meta.get('observation_id'),
                         image_sent=jpeg is not None, request_image_sha256=getattr(response, 'request_image_sha256', None))


def bind_shadow(stack, backend, case, context, upper_generate):
    if case['group'] == 'A':
        return bind_upper(stack, case['text'], context, upper_generate)
    observations, meta, jpeg = context
    binding = backend.bind_primitive(case['text'], observations, meta, jpeg, provider=stack.provider)
    return binding, {key: binding.get(key) for key in ('model', 'timings', 'image_sent', 'image_observation_id', 'request_image_sha256')}


def fresh_context(provider, previous_ids):
    from PIL import Image
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        observations, meta, jpeg = provider.structured_context(require_image=True)
        key = (meta.get('source_epoch'), meta.get('observation_id'))
        if jpeg and key not in previous_ids and all(key):
            now = time.monotonic_ns()
            if (meta.get('source') != 'raw_camera' or not 0 <= now-meta['received_monotonic_ns'] <= 600_000_000
                    or not 0 <= time.time_ns()-meta['source_stamp_ns'] <= 600_000_000
                    or sha256(jpeg).hexdigest() != meta['sha256']):
                raise ValueError('frame is stale or does not match its observation')
            with Image.open(BytesIO(jpeg)) as opened:
                if opened.format != 'JPEG' or opened.size != (640, 480):
                    raise ValueError('a 640 × 480 JPEG is required')
                opened.verify()
            previous_ids.add(key)
            return (observations, {**meta, 'fresh': True, 'width': 640, 'height': 480}, jpeg)
        time.sleep(.02)
    raise TimeoutError('no new observation on the selected raw camera')


def action_from(binding):
    if not binding.get('action_id'):
        return None
    return {key: binding[key] for key in ('joint', 'action_id', 'params')}


def write_row(out, row):
    out.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
    out.flush()


def run_vision(stack, cases, backends, truth, output, upper_generate, *, provider_kind, expected_upper_model=None):
    if provider_kind not in ('live', 'fixture'):
        raise ValueError('invalid trial provider')
    used = set()
    frames = output / 'frames'
    frames.mkdir()
    with (output / 'trials.jsonl').open('x') as out:
        for case in cases:
            modes = ('image',)
            pair_fields = {}
            paired_context = None
            if case['group'] != 'B1':
                modes = ('image', 'text') if case['repeat'] % 2 else ('text', 'image')
                pair_fields = {'pair_id': uuid.uuid4().hex}
                paired_context = stack.provider.structured_context(require_image=False)
            for mode in modes:
                stage = 'T2' if mode == 'image' else 'T2_control'
                row = dict(case={**case, 'stage': stage, **pair_fields, 'vision_truth_block': truth, 'vision_truth_source': 'block_provisional', 'input_mode': mode},
                           group=case['group'], stage=stage, provider=provider_kind, provider_kind=provider_kind, input_mode=mode, **pair_fields,
                           driver_backend=stack.backend_kind, driver_session=stack.session_id, ros_send_attempts=[],
                           request_id='req-' + uuid.uuid4().hex)
                selected = backends[mode]
                statistics = getattr(selected, 'transport_statistics', None)
                before = statistics().get('request_attempts') if statistics else None
                row.update(model_calls=0 if case['group'] == 'A' else None, upper_calls=0)
                sends_before = len(stack.sends)
                started = time.monotonic_ns()
                try:
                    if mode == 'image':
                        observations, meta, jpeg = fresh_context(stack.provider, used)
                        image_obs = [o for o in observations if o.get('observation_id') == meta['observation_id']
                                     and o.get('source_epoch') == meta['source_epoch']]
                        if len(image_obs) != 1:
                            raise ValueError('ambiguous camera observation')
                        if paired_context is not None:
                            observations = [*paired_context[0], *image_obs]
                        context = (observations, meta, jpeg)
                        filename = row['request_id'] + '.jpg'
                        row['frame'] = {**meta, 'path': 'frames/' + filename}
                        (frames / filename).write_bytes(jpeg)
                    else:
                        context = paired_context
                    if case['group'] == 'A':
                        row['upper_calls'] = 1
                    binding, metrics = bind_shadow(stack, selected, case, context, upper_generate)
                    finished = time.monotonic_ns()
                    row.update(metrics)
                    if case['group'] == 'A' and metrics.get('upper_model') != expected_upper_model:
                        raise ValueError('unexpected upper model identity')
                    row['timings'] = {**(metrics.get('timings') or {}),
                                      'entered_ns': started, 'finished_ns': finished}
                    row.update(actual_action=action_from(binding), vision_check=binding.get('vision_check'),
                               passed=action_from(binding) == case['expected_action'])
                    if mode == 'image' and (row.get('image_sent') is not True or
                                            row.get('image_observation_id') != row['frame']['observation_id'] or
                                            row.get('request_image_sha256') != row['frame']['sha256']):
                        raise ValueError('missing model input frame receipt')
                except Exception as exc:
                    row.update(passed=False, error_type=type(exc).__name__, error_code=getattr(exc, 'code', None))
                    row['timings'] = {**row.get('timings', {}), 'entered_ns': started,
                                      'finished_ns': time.monotonic_ns()}
                if statistics and case['group'] != 'A':
                    row['transport_statistics'] = statistics()
                    after = row['transport_statistics'].get('request_attempts')
                    if type(before) is int and type(after) is int:
                        row['model_calls'] = after - before
                row['ros_send_attempts'] = list(stack.sends[sends_before:])
                if row['ros_send_attempts']:
                    row.update(passed=False, error_code='unexpected_ros_send')
                write_row(out, row)
                if row['ros_send_attempts']:
                    raise RuntimeError('unexpected ROS send during inference-only T2')


def run_motion(stack, cases, output, upper_generate, *, verified_model, configuration_sha256):
    config = getattr(stack.decision_backend, 'config', None)
    timeout_s = 12 + config.deadline_ms / 1000 if config is not None else 30
    with (output / 'trials.jsonl').open('x') as out:
        for case in cases:
            upper, structured = {}, None
            request_id = 'req-' + uuid.uuid4().hex
            row = dict(group=case['group'], case=case, provider='live', provider_kind='live', request_id=request_id,
                       driver_backend='real', driver_session=stack.session_id, configuration_sha256=configuration_sha256,
                       verified_model=verified_model)
            health_before = stack.server.action_ledger.health
            statistics = getattr(stack.decision_backend, 'transport_statistics', None)
            requests_before = statistics().get('request_attempts') if statistics else None
            sends_before = len(stack.sends)
            started = time.monotonic_ns()
            try:
                if case['group'] == 'A':
                    binding, upper = bind_upper(stack, case['text'], stack.provider.structured_context(), upper_generate)
                    row.update(upper, upper_calls=1)
                    if upper['upper_model'] != verified_model:
                        raise ValueError('upper model changed after fake acceptance')
                    structured = action_from(binding)
                    if structured != case['expected_action']:
                        raise ValueError('upper action does not match the expected action')
                def base_is_still_in_window():
                    with stack.observer.lock:
                        sample = stack.observer.latest.get('arm_base')
                    measured_base_target(sample, stack.session_id, case['base_window'])
                    current, target = sample['position_raw'], case['expected_action']['params']['target_raw']
                    return 0 < abs(current - target) <= 12
                release_check = base_is_still_in_window if case['stage'] == 'T4' else None
                trace = stack.submit(case['text'], structured_action=structured, expected_action=case['expected_action'],
                                     request_id=request_id, timeout_s=timeout_s, release_check=release_check)
                row.update(trace, **upper)
                row['confirmation_scope'] = ('pwm_command_written' if case['joint'] == 'gripper'
                                             else 'servo_target_observed')
                step = (row['pipeline'].get('steps') or [{}])[0]
                binding = step.get('binding') or {}
                row['upper_calls'] = int(case['group'] == 'A')
                row['timings'].update(binding.get('timings') or {})
                row['passed'] = (row.get('receipt', {}).get('status') in ('received', 'injected')
                                 and row['pipeline'].get('phase') == 'completed' and len(row['ros_send_attempts']) == 1
                                 and bool(row['state_confirmation']) and row['actual_action'] == case['expected_action'])
            except Exception as exc:
                row.update(getattr(exc, 'trial_trace', {}))
                row.update(error_type=type(exc).__name__, error_code=getattr(exc, 'code', None), passed=False)
                row.setdefault('timings', {'entered_ns': started, 'finished_ns': time.monotonic_ns()})
                row.setdefault('ros_send_attempts', list(stack.sends[sends_before:]))
            finally:
                after = stack.server.action_ledger.health
                row['ledger_health'] = asdict(after)
                row['sqlite_blocked'] = after.sqlite_busy_errors - health_before.sqlite_busy_errors
                row['model_calls'] = 0 if case['group'] == 'A' else None
                if statistics:
                    row['transport_statistics'] = statistics()
                    sent = row['transport_statistics'].get('request_attempts')
                    if sent is not None and requests_before is not None:
                        row['model_calls'] = sent - requests_before
                write_row(out, row)
            if not row['passed']:
                raise RuntimeError('unconfirmed action; ending block without replay')


def truth_record(raw):
    try:
        truth = json.loads(raw)
    except (TypeError, ValueError) as e:
        raise ValueError('T2 requires explicit human labels for all three fields') from e
    if not isinstance(truth, dict) or set(truth) != set(VISION_DOMAINS):
        raise ValueError('incomplete human labels')
    for key, value in truth.items():
        if not any(type(value) is type(option) and value == option for option in VISION_DOMAINS[key]):
            raise ValueError('invalid human label: '+key)
    return truth


def backend(group, image=False):
    if group == 'A':
        from astrbot_ex.core.decision.backends.structured import StructuredBackend
        return StructuredBackend()
    from control_trial import model_backend_from_environment
    return model_backend_from_environment(group, require_image=image)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--group', choices=GROUPS, required=True)
    parser.add_argument('--stage', choices=('T1', 'T2', 'T3', 'T4'), required=True)
    parser.add_argument('--pose', choices=('1', '2'))
    parser.add_argument('--physical-state', choices=PHYSICAL)
    parser.add_argument('--truth-json', help='human T2 labels for one staged pose/state block')
    parser.add_argument('--camera-topic', help='selected sensor_msgs/CompressedImage topic for T2')
    parser.add_argument('--camera-domain', type=int, help='source ROS domain for the selected T2 camera (default 87)')
    parser.add_argument('--base-window', type=int, nargs=2, metavar=('LOW', 'HIGH'))
    parser.add_argument('--run', action='store_true', help='attach to the identified live Nano driver session')
    parser.add_argument('--session')
    parser.add_argument('--fake-run', type=Path, help='complete 20-case offline fixture for the selected group')
    parser.add_argument('--live-fake-run', type=Path, help='20 passing cases with this real provider and fake ROS')
    parser.add_argument('--upper-model', help='expected model identity returned by the authenticated upper provider')
    parser.add_argument('--upper-generator', metavar='MODULE:ASYNC_FUNCTION',
                        help='application callback using an authenticated AstrBot host conversation')
    parser.add_argument('--after-reviewed-trace', type=Path,
                        help='T3 only: skip the already issued prefix after operator review of its last UNKNOWN write')
    args = parser.parse_args()
    if args.after_reviewed_trace and (args.stage != 'T3' or not args.run):
        parser.error('reviewed continuation requires an actual T3 run')

    if args.camera_domain is not None and (args.stage != 'T2' or not 0 <= args.camera_domain <= 232):
        parser.error('--camera-domain requires T2 and a domain in 0–232')
    if args.stage == 'T2' and not (args.pose and args.physical_state):
        parser.error('T2 requires --pose and --physical-state')
    if not args.run:
        data = ({'stage': 'T4', 'count': 1, 'target_rule': '12 raw from current fresh measurement inside operator window'}
                if args.stage == 'T4' else case_list(args.group, args.stage, pose=args.pose, physical_state=args.physical_state))
        print(json.dumps(data, ensure_ascii=False, indent=2))
        return
    if not args.session or not args.fake_run or os.environ.get('ROS_DOMAIN_ID') != '87':
        parser.error('live run requires --session, --fake-run and ROS_DOMAIN_ID=87')
    check_fake_gate(args.fake_run, args.group)
    from control_trial import provider_fingerprint
    decision_backend = backend(args.group, image=args.group == 'B1' and args.stage == 'T2')
    if args.group == 'A':
        if not args.upper_model:
            parser.error('A requires an explicit --upper-model')
        verified_model = args.upper_model
        fingerprint = provider_fingerprint('A', upper_model=verified_model, upper_generator=args.upper_generator or '')
    else:
        config = decision_backend.config
        verified_model = config.model
        fingerprint = provider_fingerprint(args.group, base_url=config.base_url, model=config.model,
                     response_format=config.response_format, require_image=config.require_image, auth_mode=config.auth_mode)
    if args.stage != 'T2':
        if not args.live_fake_run:
            parser.error('motion requires --live-fake-run for this group, model and endpoint configuration')
        check_live_gate(args.live_fake_run, args.group, verified_model, fingerprint)
    if args.stage == 'T4':
        if not args.base_window or not 0 <= args.base_window[0] < args.base_window[1] <= 1000:
            parser.error('T4 requires an independently reviewed bounded --base-window')
        limits = {'arm_base': args.base_window}
    else:
        limits = {'gripper': [45, 75]}
    truth = truth_record(args.truth_json) if args.stage == 'T2' else None
    if args.stage == 'T2' and not (args.camera_topic and args.camera_topic.startswith('/')):
        parser.error('T2 requires an explicit raw RGB camera topic')
    generate = None
    if args.group == 'A':
        if not args.upper_generator or ':' not in args.upper_generator:
            parser.error('A requires an authenticated AstrBot --upper-generator')
        module, name = args.upper_generator.split(':', 1)
        generate = getattr(import_module(module), name)
    prompt = ('确认此机位和物理状态，允许将该相机原始帧传给选定模型'
              if args.stage == 'T2' else '确认空载、行程可用、有人在旁且可断动力')
    if args.stage == 'T4':
        prompt += f'，并确认底座 {args.base_window[0]}–{args.base_window[1]} raw 范围可用'
    if not sys.stdin.isatty() or input(prompt+'。输入 '+args.session+' 继续：').strip() != args.session:
        parser.error('on-site confirmation missing')
    from control_trial import TrialStack
    from contextlib import ExitStack
    output = ROOT / 'experiments/runs' / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
                                          + '-' + args.group + '-' + args.stage)
    output.mkdir(mode=0o700, parents=True)
    print(output, flush=True)
    with ExitStack() as resources:
        ports = None
        if truth:
            camera_domain = 87 if args.camera_domain is None else args.camera_domain
            selected = args.camera_topic
            if camera_domain != 87:
                from camera_domain import camera_domain_relay
                selected = resources.enter_context(camera_domain_relay(args.camera_topic, camera_domain, 87))
            ports = {'camera': {'enabled': True, 'topic': selected}}
            provenance = {'source_domain': camera_domain, 'source_topic': args.camera_topic,
                          'experiment_domain': 87, 'experiment_topic': selected}
            (output / 'camera_source.json').write_text(json.dumps(provenance, indent=2) + '\n')
        stack = resources.enter_context(TrialStack(output/'runtime', group=args.group, decision_backend=decision_backend,
                     backend_kind='real', expected_session=args.session, limits=limits, worldstate_bindings=ports,
                     load='unknown' if truth else 'unloaded'))
        target = None
        if args.stage == 'T4':
            with stack.observer.lock:
                initial = stack.observer.latest.get('arm_base')
                target = measured_base_target(initial, args.session, args.base_window)
        cases = case_list(args.group, args.stage, pose=args.pose, physical_state=args.physical_state, base_target=target)
        if args.stage == 'T4':
            cases[0].update(base_window=args.base_window, base_start_raw=initial['position_raw'], operator_window_confirmed=True,
                            baseline_received_ns=initial['state_confirmed_ns'])
        if args.after_reviewed_trace:
            prior = args.after_reviewed_trace.read_bytes()
            cases = remaining_after_review(cases, prior, args.group, verified_model, fingerprint)
            digest = sha256(prior).hexdigest()
            record = output / 'continuation.json'
            record.write_text(json.dumps({'prior_trace_sha256': digest, 'output': str(output),
                              'first_unsent_case': cases[0]['case_id'], 'continuous_block': False}, indent=2) + '\n')
            # Atomically claim this prefix before sending. A restarted runner needs a new review.
            (args.after_reviewed_trace.parent / ('continued-' + digest + '.json')).hardlink_to(record)
        if truth:
            backends = {'image': decision_backend}
            if args.group != 'B1':
                backends['text'] = decision_backend
            if args.group == 'B2':
                backends['image'] = backend(args.group, image=True)
                resources.callback(backends['image'].close)
            run_vision(stack, cases, backends, truth, output, generate, provider_kind='live',
                       expected_upper_model=args.upper_model)
        else:
            run_motion(stack, cases, output, generate, verified_model=verified_model, configuration_sha256=fingerprint)


if __name__ == '__main__':
    main()
