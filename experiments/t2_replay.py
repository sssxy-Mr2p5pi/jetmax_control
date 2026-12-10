"""Compare two OpenAI-compatible JetMax binders on the two locked, archived RGB pictures."""
from __future__ import annotations

import argparse
import base64
from collections import Counter
from datetime import datetime, timezone
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
from statistics import median
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from PIL import Image
from astrbot_ex.core.decision.backends.openai_json import (
    BindingError, OpenAIJsonBackend, OpenAIJsonConfig, SYSTEM, _grounded,
)
from experiments.provider_options import SILICONFLOW_URL, siliconflow_secret
from experiments.real_matrix import case_list
from experiments.score_trials import same_json
from plugins.control.jetmax_joint import structured
from plugins.control.jetmax_joint.primitive_provider import JointPrimitiveProvider

MODEL = 'Qwen/Qwen3-VL-8B-Instruct'
B2_URL = 'http://127.0.0.1:18000/v1'
ARCHIVE = ROOT / 'experiments/archive/jetmax_system_migration/deployments/20261125T113254Z_jetmax_image_ab/empty-gripper/refs'
HASHES = {'pose1': 'e035603e6243bb7e022341d8e6189148439c2a5d3551be02d11e3e3ffb5a0c44',
          'pose2': 'd01a3d111c9baddaf516bb9e7f1d480a808ccc6d85be1ac08930b3ed87e1aec6'}
# Predeclared pixel labels for these crops. The operator separately confirmed an empty gripper.
LABELS = {'pose1': {'jaw_posture': 'open', 'gap_visible': 'clear', 'object_between_jaws': False},
          'pose2': {'jaw_posture': 'unknown', 'gap_visible': 'cropped_or_occluded', 'object_between_jaws': 'unknown'}}
GROUPS = ('B1', 'B2')
MODES = ('text', 'image')


def load_refs(directory):
    if json.loads((directory / 'lock.json').read_text()) != HASHES:
        raise ValueError('reference manifest differs from the fixed camera-2 pair')
    refs = {}
    for pose, expected in HASHES.items():
        raw = (directory / (pose + '.jpg')).read_bytes()
        meta = json.loads((directory / (pose + '.json')).read_text())
        if sha256(raw).hexdigest() != expected or meta['sha256'] != expected:
            raise ValueError('reference hash mismatch: ' + pose)
        if meta['topic'] != '/camera2/image_raw/compressed' or meta['operator_confirmed_empty'] is not True:
            raise ValueError('wrong camera or unconfirmed object state: ' + pose)
        with Image.open(BytesIO(raw)) as image:
            if (image.format, image.size) != ('JPEG', (640, 480)):
                raise ValueError('wrong reference format: ' + pose)
            image.load()
        refs[pose] = raw
    return refs


def schedule():
    cases = [case for pose in ('1', '2')
             for case in case_list('B1', 'T2', pose=pose, physical_state='empty_open')]
    for group in GROUPS:
        for mode in MODES:
            yield 'warmup', group, mode, cases[0]
    for i, case in enumerate(cases):
        modes = MODES if i % 2 == 0 else MODES[::-1]
        # Reverse the provider order at the other pose for the same instruction.
        groups = GROUPS if (case['repeat'] // 2 + case['pose']) % 2 else GROUPS[::-1]
        for mode in modes:
            for group in groups:
                yield 'formal', group, mode, case


def model_backend(group):
    config = OpenAIJsonConfig(base_url=SILICONFLOW_URL if group == 'B1' else B2_URL,
                              model=MODEL, auth_mode='bearer' if group == 'B1' else 'none',
                              response_format='json_object', mode='shadow', allow_live_http=True)
    return OpenAIJsonBackend(config, secret_provider=(
        (lambda: siliconflow_secret(SILICONFLOW_URL)) if group == 'B1' else None))


def trial(backend, provider, refs, phase, group, mode, case):
    pose = 'pose' + str(case['pose'])
    pair = f"{pose}-{case['repeat']}"
    row = dict(phase=phase, group=group, mode=mode, pose=pose, pair=pair,
               text=case['text'], expected=case['expected_action'], model=backend.config.model,
               request_id=uuid.uuid4().hex, source='archived_reference' if mode == 'image' else 'text',
               request_image_sha256=None, ros_send_attempts=[], received=False, action_correct=False)
    timings = {}
    start = time.monotonic_ns()
    try:
        image = mode == 'image'
        schema = {'type': 'object', 'properties': {'action': {'anyOf': [
            provider.structured_schema(require_vision=image), {'type': 'null'}]}},
            'required': ['action'], 'additionalProperties': False}
        prompt = json.dumps({'instruction': case['text'], 'catalog': provider.catalog},
                            ensure_ascii=False, allow_nan=False)
        content = [{'type': 'text', 'text': prompt}]
        if image:
            jpeg = refs[pose]
            payload = base64.b64encode(jpeg).decode('ascii')
            content.append({'type': 'image_url', 'image_url': {'url': 'data:image/jpeg;base64,' + payload}})
            row['prepared_image_sha256'] = sha256(base64.b64decode(payload, validate=True)).hexdigest()
            row['jpeg_bytes'] = len(jpeg)
        row['prepared_ms'] = (time.monotonic_ns() - start) / 1e6
        # Replay supplies archived bytes explicitly. The live-camera path still checks freshness.
        reply = backend._request([{'role': 'system', 'content': SYSTEM},
                                  {'role': 'user', 'content': content}], schema, timings)
        row.update(received=True, raw_reply=reply)
        if not isinstance(reply, dict) or set(reply) != {'action'}:
            raise ValueError('invalid_action_envelope')
        action = reply['action']
        if action is None:
            raise ValueError('no_action')
        if not image and isinstance(action, dict) and 'vision_check' in action:
            raise ValueError('vision_without_image')
        structured.validate_action(provider.catalog, action, image)
        if not _grounded(case['text'], action):
            raise ValueError('ungrounded_parameters')
        row['bound'] = {k: action[k] for k in ('joint', 'action_id', 'params')}
        row['action_correct'] = same_json(row['bound'], case['expected_action'])
        if image:
            row['vision'] = action['vision_check']
            row['vision_matches'] = {k: same_json(row['vision'][k], v) for k, v in LABELS[pose].items()}
    except (BindingError, ValueError) as exc:
        row['error'] = getattr(exc, 'code', str(exc))
    finally:
        row['elapsed_ms'] = (time.monotonic_ns() - start) / 1e6
        row['timings'] = timings
        if timings.get('request_sent_ns'):
            row['request_image_sha256'] = row.get('prepared_image_sha256')
    return row


def infrastructure_errors(rows):
    errors = []
    for row in rows:
        code = row.get('error', '')
        if code.startswith('http_') or code in ('transport_failure', 'tls_failure', 'deadline_exceeded',
                                                'missing_or_invalid_secret', 'network_disabled', 'unexpected_model_response'):
            errors.append((row['group'], row['mode'], code))
    return errors


def distribution(values):
    v = sorted(values)
    if not v:
        return {'n': 0}
    return dict(n=len(v), min_ms=round(v[0], 2), p50_ms=round(median(v), 2),
                p95_ms=round(v[math.ceil(.95 * len(v)) - 1], 2), max_ms=round(v[-1], 2))


def summarize(rows):
    formal = [r for r in rows if r['phase'] == 'formal']
    summary = dict(planned=40, recorded=len(formal), results={}, b2_minus_b1_ms={},
                   image_minus_text_ms={}, visual={}, warmups=[], errors=[],
                   ros_goal_count=sum(len(r['ros_send_attempts']) for r in rows))
    received = {}
    for r in rows:
        if r['phase'] == 'warmup':
            summary['warmups'].append({k: r.get(k) for k in ('group','mode','received','elapsed_ms','error')})
        elif r['received']:
            received[r['pair'], r['group'], r['mode']] = r['elapsed_ms']
        if 'error' in r or not r['action_correct']:
            summary['errors'].append({k: r.get(k) for k in ('phase','group','pose','mode','pair','request_id','error')})
    pairs = sorted({r['pair'] for r in formal})
    for group in GROUPS:
        for mode in MODES:
            sub = [r for r in formal if r['group'] == group and r['mode'] == mode]
            summary['results'][group + '_' + mode] = dict(attempted=len(sub), received=sum(r['received'] for r in sub),
                action_correct=sum(r['action_correct'] for r in sub),
                latency=distribution(r['elapsed_ms'] for r in sub if r['received']))
        diffs = [received[p, group, 'image'] - received[p, group, 'text'] for p in pairs
                 if (p, group, 'image') in received and (p, group, 'text') in received]
        summary['image_minus_text_ms'][group] = distribution(diffs)
        for pose in HASHES:
            sub = [r for r in formal if r['group'] == group and r['mode'] == 'image' and r['pose'] == pose]
            summary['visual'][group + '_' + pose] = dict(expected=LABELS[pose], attempted=len(sub),
                fully_matched=sum(bool(r.get('vision_matches')) and all(r['vision_matches'].values()) for r in sub),
                predictions={key:dict(Counter(json.dumps(r['vision'][key]) for r in sub if 'vision' in r))
                             for key in LABELS[pose]})
    for mode in MODES:
        diffs = [received[p, 'B2', mode] - received[p, 'B1', mode] for p in pairs
                 if (p, 'B2', mode) in received and (p, 'B1', mode) in received]
        summary['b2_minus_b1_ms'][mode] = distribution(diffs)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--refs', type=Path, default=ARCHIVE)
    parser.add_argument('--run', action='store_true', help='make the four warmups and forty formal requests')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    refs = load_refs(args.refs)
    provider = JointPrimitiveProvider(None, {})
    jobs = list(schedule())
    if not args.run:
        print(json.dumps({'model': MODEL, 'refs': HASHES, 'formal': len(jobs)-4, 'warmups': 4,
                          'response_format': 'json_object', 'ros_goals': 0}, indent=2))
        return
    if not args.output:
        parser.error('--run requires a new --output directory')
    if not siliconflow_secret(SILICONFLOW_URL):
        parser.error('B1 credential unavailable')
    args.output.mkdir(mode=0o700, parents=True, exist_ok=False)
    manifest = dict(model=MODEL, started_utc=datetime.now(timezone.utc).isoformat(), refs=HASHES,
                    visual_labels=LABELS, annotations='predeclared pixel review; operator confirmed physically empty',
                    format='json_object', deadline_ms=20000, urls={'B1':SILICONFLOW_URL,'B2':B2_URL})
    (args.output / 'manifest.json').write_text(json.dumps(manifest, indent=2))
    backends = {group:model_backend(group) for group in GROUPS}
    rows = []
    try:
        with (args.output / 'trials.jsonl').open('x') as out:
            for phase, group, mode, case in jobs:
                if phase == 'formal' and len(rows) == 4:
                    faults = infrastructure_errors(rows)
                    if faults:
                        raise SystemExit(f'warmup infrastructure failure: {faults}')
                r = trial(backends[group], provider, refs, phase, group, mode, case)
                rows.append(r)
                out.write(json.dumps(r, ensure_ascii=False, allow_nan=False) + '\n')
                out.flush()
                print(phase, group, mode, r['pair'], 'action=' + str(r['action_correct']),
                      round(r['elapsed_ms']), 'ms', r.get('error',''), flush=True)
    finally:
        for backend in backends.values():
            backend.close()
        (args.output / 'summary.json').write_text(json.dumps(summarize(rows), indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
