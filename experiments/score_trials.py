#!/usr/bin/env python3
"""Score recorded JetMax requests offline; never import ROS or open a model connection."""
import argparse
from collections import Counter, defaultdict
from itertools import product
import hashlib
import json
import math
from pathlib import Path
from statistics import median


GROUPS = ('A', 'B1', 'B2')
STAGES = ('fake', 'T1', 'T2', 'T3', 'T4')
VISION = ('jaw_posture', 'gap_visible', 'object_between_jaws')
STATES = ('empty_open', 'empty_closed', 'block_between')
JOINTS = ('arm_base', 'arm_shoulder', 'arm_elbow', 'gripper')


def field(row, key):
    return row.get('case', {}).get(key, row.get(key))


def numeric(value):
    return type(value) in (float, int) and math.isfinite(value) and value >= 0


def elapsed(start, end):
    if all(type(x) is int and x > 0 for x in (start, end)) and end >= start:
        return (end - start) / 1e6
    return None


def same_json(left, right):
    return json.dumps(left, sort_keys=True, ensure_ascii=False) == json.dumps(right, sort_keys=True, ensure_ascii=False)


def decorate(row):
    pipeline = row.get('pipeline') or {}
    steps = pipeline.get('steps') or [{}]
    if len(steps) > 1:
        raise ValueError('Expected one primitive per comparison request')
    step = steps[0]
    binding = step.get('binding') or {}
    commands = step.get('commands') or [{}]
    detail = commands[0].get('details') or step.get('result') or {}
    obs = detail.get('observation') or {}
    state = row.get('state_confirmation') or {}
    model_attempts = row.get('provider_attempts') or []
    timings = dict(model_attempts[0].get('timings') or {}) if len(model_attempts) == 1 else {}
    timings.update(binding.get('timings') or {})
    timings.update(row.get('timings') or {})
    attempts = row.get('ros_send_attempts')
    if attempts is not None and not isinstance(attempts, list):
        raise ValueError('ros_send_attempts must be a list')
    one = attempts[0] if attempts and len(attempts) == 1 else {}
    submitted = one.get('ros_submit_ns') or detail.get('ros_submit_ns') or timings.get('ros_submit_ns')
    started = detail.get('write_started_ns') or state.get('write_started_ns')
    ended = detail.get('write_finished_ns') or state.get('write_finished_ns')
    entered = pipeline.get('instruction_received_ns') or timings.get('entered_ns')
    group = field(row, 'group')
    calls = row.get('model_calls')
    if isinstance(calls, list):
        calls = len(calls)
    wanted = field(row, 'expected_action')
    actual = row.get('actual_action')
    if not isinstance(actual, dict):
        actual = binding if binding.get('state') == 'ready' else {}
    shadow = field(row,'stage') in ('T2','T2_control')
    status = str(pipeline.get('phase') or (row.get('receipt') or {}).get('status') or row.get('status', '')).lower()
    if shadow and not status and row.get('passed') is not None:
        status = 'bound' if row['passed'] else 'failed'
    is_reject = (field(row, 'expect_reject') is True or
                 (field(row, 'stage') == 'fake' and wanted is None and
                  ('expected_action' in row.get('case', {}) or 'expected_action' in row)))
    if is_reject:
        correct = status in ('needs_input', 'rejected') and attempts == []
    elif isinstance(wanted, dict):
        keys = ('joint', 'action_id', 'params')
        correct = all(k in wanted and k in actual and same_json(wanted[k], actual[k]) for k in keys)
    else:
        correct = None
    joint = field(row, 'joint') or (wanted or {}).get('joint') or actual.get('joint')
    expected_goal_id = one.get('goal_id')
    driver_session = row.get('driver_session')
    if isinstance(driver_session, dict):
        driver_session = driver_session.get('session_id')
    observer_identity = (isinstance(expected_goal_id, str) and bool(expected_goal_id)
                         and isinstance(driver_session, str) and bool(driver_session)
                         and state.get('session_id') == driver_session and state.get('goal_id') == expected_goal_id)
    target_key = 'target_deg' if joint == 'gripper' else 'target_raw'
    params = (wanted or {}).get('params', {})
    target = params.get(target_key, detail.get('expected_target', one.get(target_key)))
    if target is None:
        target = (step.get('execution_params') or {}).get(target_key)
    if joint == 'gripper':
        reading = state.get('last_written_deg')
        matched = state.get('command_written') is True and numeric(reading) and reading == target
    else:
        reading = state.get('position_raw')
        tolerance = state.get('tolerance_raw')
        matched = (state.get('feedback_valid') is True and numeric(tolerance) and numeric(reading)
                   and numeric(target) and abs(reading - target) <= tolerance)
    # The independent observer receives a ROS state. EX emits its own timestamp
    # only when the control plugin confirms success. Either event can be missing.
    observed_ns = state.get('state_confirmed_ns') if observer_identity and matched else None
    ros_state_ms = elapsed(one.get('ros_submit_ns'), observed_ns)
    ex_confirmed_ns = None
    if (status == 'completed' and expected_goal_id and driver_session
            and detail.get('ros_goal_id') == obs.get('goal_id') == expected_goal_id
            and obs.get('session_id') == driver_session
            and elapsed(one.get('ros_submit_ns'), detail.get('state_confirmed_ns')) is not None):
        ex_confirmed_ns = detail['state_confirmed_ns']
    zero_model = group == 'A' and type(calls) is int and calls == 0
    response_end = entered if group == 'A' else timings.get('response_complete_ns')
    ex_entered_ns = pipeline.get('instruction_received_ns')
    state_ok = status == 'completed' and ros_state_ms is not None
    binding_ms = elapsed(timings.get('entered_ns'), timings.get('finished_ns'))
    reason=' '.join(str(value).lower() for value in (pipeline.get('reason'), step.get('reason'), commands[0].get('status')))
    exception = any(code in reason for code in ('partial_owner_rejection', 'timed_out', 'transport_failure', 'deadline_exceeded'))
    exception |= str(commands[0].get('status')).lower() == 'unknown'
    upper = row.get('upper') or {}
    upper_model_ms = row.get('upper_generation_ms')
    if upper_model_ms is None:
        upper_model_ms = upper.get('host_model_elapsed_ms')
    if upper_model_ms is None:
        upper_model_ms = timings.get('upper_llm_ms')
    return dict(group=group, stage=field(row, 'stage'), case_id=field(row, 'case_id'), joint=joint,
                action_correct=correct, reject=is_reject, status=status, state_ok=state_ok,
                system_error=(True if row.get('error_type') else None if not status else
                              exception or status not in ('completed', 'needs_input', 'rejected', 'bound')
                              or (not is_reject and status != ('bound' if shadow else 'completed'))),
                calls=calls, connect_ms=0 if zero_model else timings.get('connect_tls_ms'),
                reused=timings.get('connection_reused'), upper_llm_ms=upper_model_ms,
                upper_rpc_ms=row.get('upper_rpc_ms', upper.get('upper_rpc_ms')),
                inference_ms=0 if zero_model else elapsed(timings.get('request_sent_ns'), timings.get('response_complete_ns')),
                validation_ledger_ms=elapsed(response_end, submitted),
                ros_state_ms=ros_state_ms, write_ms=elapsed(started, ended),
                end_to_end_ms=elapsed(ex_entered_ns, ex_confirmed_ns),
                ex_to_driver_state_ms=elapsed(ex_entered_ns, observed_ns) if ros_state_ms is not None else None,
                binding_ms=binding_ms, entered_ns=entered, confirmed_ns=observed_ns if ros_state_ms is not None else None,
                target=target,
                vision=actual.get('vision_check') or binding.get('vision_check') or row.get('vision_check'), row=row)


def check(values, expected):
    data = list(values)
    if any(v is False for v in data):
        return 'fail'
    if len(data) != expected or expected == 0 or any(v is None for v in data):
        return 'unmeasured'
    return 'pass'


def distribution(values, *, threshold=None, statistic='max', required=None):
    values = list(values)
    nums = sorted(v for v in values if numeric(v))
    requirement = len(values) if required is None else required
    summary = dict(n=len(nums), expected=requirement, min_ms=min(nums) if nums else None,
                   p50_ms=median(nums) if nums else None, max_ms=max(nums) if nums else None)
    if threshold is not None:
        metric = summary[statistic + '_ms']
        status = 'unmeasured' if not nums or len(nums) != requirement else 'pass'
        if nums and (len(nums) == requirement or statistic == 'max') and metric >= threshold:
            status = 'fail'
        summary.update(threshold_ms=threshold, comparison=f'{statistic} < threshold', status=status)
    return summary


def rate(values, *, target, required):
    values = list(values)
    valid = [v for v in values if type(v) is bool]
    correct = sum(valid)
    ratio = correct / len(valid) if valid else None
    result = ('unmeasured' if len(valid) != required or not valid else
              'pass' if ratio >= target else 'fail')
    return dict(correct=correct, measured=len(valid), expected=required, rate=ratio,
                minimum=target, status=result)


def vision_report(items, controls):
    cells = Counter()
    fields = {k: [] for k in VISION}
    review = Counter()
    per_pose = {p: {'fields':{k:[] for k in VISION}, 'empty_trials':0, 'false_object_claims':0}
                for p in ('1','2')}
    seen_pairs = set()
    seen_frames = set()
    frames = []
    diffs = []
    for item in items:
        row = item['row']
        pose, state = field(row, 'pose'), field(row, 'physical_state')
        repeat = field(row, 'repeat')
        cells[(str(pose), state, repeat)] += 1
        gt = row.get('reviewed_frame_truth') or {}
        review['human_labeled_frames' if gt else 'awaiting_frame_label'] += 1
        if field(row,'vision_truth_block') is not None:
            review['provisional_block_labels'] += 1
        prediction = item['vision'] or {}
        frame = row.get('frame') or {}
        key = (frame.get('source_epoch'), frame.get('observation_id'))
        distinct = key not in seen_frames
        seen_frames.add(key)
        request_matches_frame = (row.get('image_sent') is True
                                 and row.get('image_observation_id') == frame.get('observation_id')
                                 and row.get('request_image_sha256') == frame.get('sha256'))
        frame_ok = (row.get('frame_content_verified') is True and request_matches_frame and all(key) and frame.get('fresh') is True and distinct and
                    (frame.get('width'),frame.get('height')) == (640,480) and
                    isinstance(frame.get('sha256'), str) and len(frame['sha256']) == 64)
        if not frame:
            frames.append(None)
        elif 'request_image_sha256' not in row:
            review['missing_request_digest'] += 1
            frames.append(None)
        else:
            frames.append(bool(frame_ok))
            if row.get('request_image_sha256') != frame.get('sha256'):
                review['request_digest_mismatch'] += 1
        for f in VISION:
            value = None
            if frame_ok and f in gt:
                value = f in prediction and same_json(gt[f], prediction[f])
            fields[f].append(value)
            if str(pose) in per_pose:
                per_pose[str(pose)]['fields'][f].append(value)
        if str(pose) in per_pose and frame_ok and gt.get('object_between_jaws') is False:
            per_pose[str(pose)]['empty_trials'] += 1
            per_pose[str(pose)]['false_object_claims'] += int(prediction.get('object_between_jaws') is True)
        pair = field(row, 'pair_id')
        if frame_ok and pair and pair not in seen_pairs:
            seen_pairs.add(pair)
            matches = controls.get(pair, [])
            if row.get('passed') is True and len(matches) == 1 and numeric(matches[0]) and numeric(item['binding_ms']):
                diffs.append(dict(pair_id=pair, extra_ms=item['binding_ms'] - matches[0]))
    grid = set(product(('1','2'), STATES, range(1,6)))
    vision = {}
    for key, values in fields.items():
        measurable = [v for v in values if type(v) is bool]
        vision[key] = dict(correct=sum(measurable), measured=len(measurable), expected=30,
                           accuracy=sum(measurable)/len(measurable) if measurable else None)
    for stats in per_pose.values():
        stats['fields']={k: {'correct':sum(v is True for v in vals), 'reviewed':sum(type(v) is bool for v in vals)}
                         for k,vals in stats['fields'].items()}
    return dict(by_pose=per_pose, grid_complete=set(cells)==grid and all(count==1 for count in cells.values()),
                missing_cells=[list(k) for k in sorted(grid-set(cells))],
                fresh_unique_frames=check(frames,30), frame_review=dict(review), vision=vision, paired_image_overhead=diffs,
                paired_n=len(diffs), paired_p50_ms=median(d['extra_ms'] for d in diffs) if diffs else None)


def score_stage(stage, group, items, controls, text_controls=()):
    count = len(items)
    expected = {'fake':20, 'T1':20, 'T2':30, 'T3':20}.get(stage, count)
    ids = [x['case_id'] for x in items]
    out = dict(count=count, expected=expected, unique_cases=(all(ids) and len(set(ids))==count) if count else None,
               action_json=rate((x['action_correct'] for x in items), target=.99 if group=='A' else .98,
                                required=expected),
               system_ok=rate((None if x['system_error'] is None else not x['system_error'] for x in items),
                              target=1, required=expected))
    if stage=='fake':
        rejected = [x for x in items if x['reject']]
        modes = {(x['joint'], (field(x['row'],'expected_action') or {}).get('params',{}).get('mode'))
                 for x in items if not x['reject']}
        out.update(safe_rejections=dict(checked=len(rejected), zero_goals_and_rejected=sum(x['action_correct'] is True for x in rejected)),
                   missing_valid_modes=[list(k) for k in sorted(set(product(JOINTS,('absolute','delta')))-modes)])
    if stage=='T2':
        out['images'] = vision_report(items,controls)
        if group == 'B1':
            calls = [item['calls'] for item in (*items, *text_controls)]
            out['model_requests'] = {
                'image_trials': len(items), 'additional_text_trials': len(text_controls),
                'attempts': sum(calls) if calls and all(type(n) is int for n in calls) else None,
                'one_per_image_without_text': 'fail' if text_controls else check(
                    (None if n is None else n == 1 for n in calls), expected),
            }
        out['upper_rpc_ms'] = distribution((x['upper_rpc_ms'] for x in items), required=expected) if group=='A' else None
        out['binding_ms'] = distribution((x['binding_ms'] for x in items), required=expected)
        out['upper_llm_ms'] = distribution((x['upper_llm_ms'] for x in items), required=expected) if group=='A' else None
        out['zero_ros_goals'] = check((x['row'].get('ros_send_attempts') == [] for x in items), expected)
        out['model_calls'] = check((None if type(x['calls']) is not int else x['calls']==(0 if group=='A' else 1)
                                    for x in items), expected)
        if group != 'A':
            out['inference_ms'] = distribution((x['inference_ms'] for x in items), threshold=600 if group=='B1' else 400,
                                               statistic='p50', required=expected)
        return out
    if stage=='T4':
        out['optional']=True
        out['operator_windows']=check((in_authorized_window(x) for x in items), expected)
    if stage=='T1':
        targets=[x['target'] for x in items]
        out['alternating_45_75']=bool(len(targets)==20 and targets in ([45,75]*10,[75,45]*10)
                                    and all(x['joint']=='gripper' for x in items)) if items else None
        out['pwm_write']=distribution((x['write_ms'] for x in items), threshold=10,required=20)
    if stage=='T3':
        # Record cadence as observed. A 0.5 s schedule and immediately-after-confirmation
        # are both valid; the plan gives no jitter tolerance.
        sessions = [x['row'].get('driver_session') for x in items]
        sequence = [field(x['row'], 'repeat') for x in items]
        out['continuous_block'] = bool(count == expected and sequence == list(range(1, expected + 1))
            and all(isinstance(session, str) and session for session in sessions) and len(set(sessions)) == 1
            and all(x['row'].get('passed') is True and x['state_ok'] for x in items)) if items else None
        out['send_intervals']=distribution(elapsed(a['entered_ns'], b['entered_ns']) for a,b in zip(items,items[1:]))
        out['prior_confirmed_to_next_send']=distribution(elapsed(a['confirmed_ns'], b['entered_ns']) for a,b in zip(items,items[1:]))
        if group!='A':
            out['warm_connections']=check((None if x['reused'] is None or x['connect_ms'] is None else
                                           x['reused'] is True and x['connect_ms']==0 for x in items[1:]),19)
        pool = [x['row'].get('transport_statistics') for x in items]
        if group != 'A':
            out['pool_quiescent_after_requests'] = check((pool_quiescent(p) for p in pool), 20)
        health = [x['row'].get('ledger_health') for x in items]
        out['ledger_admission_open'] = check((
            all(h.get(k) is False for k in ('closed', 'admission_blocked', 'faulted'))
            if isinstance(h, dict) else None for h in health), 20)
        out['sqlite_busy_or_locked_results'] = check((
            h.get('sqlite_busy_errors') == 0 if isinstance(h, dict) and type(h.get('sqlite_busy_errors')) is int else None
            for h in health), 20)
        out['sqlite_measurement'] = 'BUSY/LOCKED return codes; short resolved busy waits are included in latency only.'
    ordered=[x for x in items if not x['reject']]
    n = max(0, expected - sum(x['reject'] for x in items))
    grippers = [x for x in ordered if x['joint']=='gripper']
    grippers_n = expected if stage=='T1' else len(grippers)
    out['postcommand_state']=check((x['state_ok'] for x in ordered),n)
    out['model_calls']=check((None if type(x['calls']) is not int else x['calls']==(0 if group=='A' else 1)
                              for x in items),expected)
    for key,threshold,stat in (('inference_ms',{'A':None,'B1':600,'B2':400}[group],'p50'),
                               ('validation_ledger_ms',20,'max'),('end_to_end_ms',{'A':100,'B1':700,'B2':500}[group],'max' if group=='A' else 'p50')):
        out[key]=distribution((x[key] for x in ordered),threshold=threshold,statistic=stat,required=n)
    out['ex_to_driver_state_ms']=distribution((x['ex_to_driver_state_ms'] for x in ordered), required=n)
    out['ros_gripper_to_state_ms']=distribution((x['ros_state_ms'] for x in grippers),threshold=30,required=grippers_n)
    if group=='A':
        out['upper_llm_ms']=distribution((x['upper_llm_ms'] for x in ordered),required=n)
        out['upper_rpc_ms']=distribution((x['upper_rpc_ms'] for x in ordered),required=n)
    else:
        # Only a fresh transport open can establish the first-connect figure.
        cold = [x['connect_ms'] for x in ordered if x['reused'] is False]
        out['cold_connect_tls']=distribution(cold,threshold=150)
    return out


def pool_quiescent(stats):
    if not isinstance(stats, dict) or not all(type(stats.get(k)) is int for k in ('opened', 'released', 'idle', 'borrowed')):
        return None
    return (stats['borrowed'] == 0 and stats['idle'] in (0, 1) and
            stats['opened'] >= stats['released'] >= 0 and stats['opened'] - stats['released'] == stats['idle'])


def in_authorized_window(item):
    row=item['row']
    limits=field(row,'operator_window_raw') or field(row,'base_window')
    start=field(row,'initial_raw') if field(row,'initial_raw') is not None else field(row,'base_start_raw')
    end=item['target']
    if not isinstance(limits,list) or len(limits)!=2 or not all(type(v) is int for v in (*limits,start,end)):
        return None
    return (item['joint'] in JOINTS[:3] and limits[0]<=start<=limits[1] and limits[0]<=end<=limits[1]
            and field(row,'operator_window_confirmed') is True)


def evidence_source(row):
    backend=field(row,'driver_backend') or field(row,'backend')
    provider=field(row,'provider_kind') or field(row,'provider')
    if backend == 'fake':
        return {'fixture': 'fake_fixture', 'live': 'fake_live'}.get(provider, 'unverified')
    if backend == 'real' and provider == 'live' and field(row, 'stage') != 'fake':
        return 'real_live'
    return 'unverified'


def score(rows):
    batches=defaultdict(list)
    pairs=defaultdict(lambda:defaultdict(list))
    text_controls=defaultdict(list)
    for raw in rows:
        item=decorate(raw)
        group,stage=item['group'],item['stage']
        source=evidence_source(raw)
        if group not in GROUPS or stage not in (*STAGES, 'T2_control'):
            raise ValueError(f'Unknown trial group/stage: {group!r}/{stage!r}')
        if stage=='T2_control':
            text_controls[source,group].append(item)
            pair=field(raw,'pair_id')
            if pair:
                if raw.get('passed') is True and raw.get('image_sent') is False:
                    pairs[source,group][pair].append(item['binding_ms'])
            continue
        batches[source,group,stage].append(item)
    result={}
    for source in ('real_live','fake_fixture','fake_live','unverified'):
        stages=('T1','T2','T3','T4') if source=='real_live' else tuple(
            s for s in STAGES if any((source,g,s) in batches for g in GROUPS))
        if stages:
            result[source]={g:{s:score_stage(s,g,batches[source,g,s],pairs[source,g],text_controls[source,g]) for s in stages}
                            for g in GROUPS}
    return dict(schema='jetmax.control.acceptance.v1',evidence=result)


def truth_labels(paths):
    labels = {}
    for path in paths:
        text = path.read_text()
        rows = json.loads(text) if text.lstrip().startswith('[') else [json.loads(line) for line in text.splitlines() if line.strip()]
        for row in rows:
            digest, truth = row.get('sha256'), row.get('vision_truth')
            if not isinstance(digest, str) or len(digest)!=64 or any(c not in '0123456789abcdef' for c in digest):
                raise ValueError(f'{path}: invalid SHA256')
            if not isinstance(truth, dict) or set(truth)!=set(VISION):
                raise ValueError(f'{path}: each reviewed JPEG requires all three labels')
            obj = truth['object_between_jaws']
            if (truth['jaw_posture'] not in ('open','closed','unknown') or
                    truth['gap_visible'] not in ('clear','cropped_or_occluded') or
                    not (type(obj) is bool or obj == 'unknown')):
                raise ValueError(f'{path}: invalid vision labels for {digest}')
            if digest in labels and not same_json(labels[digest], truth):
                raise ValueError(f'{path}: conflicting labels for {digest}')
            labels[digest] = truth
    return labels


def verify_frame(row, directory, labels):
    row.pop('reviewed_frame_truth', None)
    row.pop('frame_content_verified', None)
    frame = row.get('frame') or {}
    name = frame.get('path')
    if not isinstance(name, str) or Path(name).is_absolute():
        return
    path = (directory / name).resolve()
    if not path.is_relative_to(directory.resolve()) or not path.is_file():
        return
    from io import BytesIO
    from PIL import Image
    row['frame_content_verified'] = False
    with path.open('rb') as source:
        raw = source.read(8 * 1024 * 1024 + 1)
    if len(raw) > 8 * 1024 * 1024:
        return
    digest = hashlib.sha256(raw).hexdigest()
    if digest != frame.get('sha256'):
        return
    try:
        with Image.open(BytesIO(raw)) as opened:
            if opened.format != 'JPEG' or opened.size != (640, 480):
                return
            opened.load()
    except (OSError, ValueError, Image.DecompressionBombError):
        return
    row['frame_content_verified'] = True
    if digest in labels:
        row['reviewed_frame_truth'] = labels[digest]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('jsonl',nargs='+',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--frame-labels',action='append',default=[],type=Path,
                        help='Reviewed per-JPEG labels, JSON array or JSONL; each row has sha256 and vision_truth')
    args=parser.parse_args()
    try:
        labels = truth_labels(args.frame_labels)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    rows=[]
    for path in args.jsonl:
        for n,line in enumerate(path.read_text().splitlines(),1):
            if not line.strip():
                continue
            try:
                obj=json.loads(line)
                if not isinstance(obj,dict):
                    raise ValueError('Record must be an object')
                verify_frame(obj, path.parent, labels)
                rows.append(obj)
            except ValueError as exc:
                parser.error(f'{path}:{n}: {exc}')
    try:
        report=json.dumps(score(rows),ensure_ascii=False,indent=2,allow_nan=False)+'\n'
    except ValueError as exc:
        parser.error(str(exc))
    if args.output:
        args.output.write_text(report)
    else:
        print(report,end='')


if __name__ == '__main__':
    main()
