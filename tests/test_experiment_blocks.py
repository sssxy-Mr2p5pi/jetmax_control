import io
import json
from pathlib import Path
import tempfile
import time
import unittest
from types import SimpleNamespace

from experiments import real_matrix as run


class MatrixTest(unittest.TestCase):
    def test_counts_order_and_pair_identity(self):
        for group in run.GROUPS:
            for stage in ('T1', 'T3'):
                rows = run.case_list(group, stage)
                self.assertEqual([x['expected_action']['params']['target_deg'] for x in rows], [45, 75]*10)
            vision = [c for pose in ('1', '2') for state in run.PHYSICAL
                      for c in run.case_list(group, 'T2', pose=pose, physical_state=state)]
            self.assertEqual(len({r['case_id'] for r in vision}), 30)
            self.assertTrue(all(1 <= r['repeat'] <= 5 for r in vision))

    def test_reviewed_continuation_skips_every_issued_goal(self):
        cases = run.case_list('A', 'T3')
        rows = []
        for index, case in enumerate(cases[:14]):
            target = case['expected_action']['params']['target_deg']
            goal = f'goal-{index}'
            rows.append(dict(case=case, group='A', driver_backend='real', driver_session='old',
                verified_model='model', configuration_sha256='hash', actual_action=case['expected_action'],
                passed=index != 13, pipeline={'phase': 'completed' if index != 13 else 'unknown'},
                ros_send_attempts=[dict(goal_id=goal, target_deg=target)],
                state_confirmation=dict(joint='gripper', backend='real', session_id='old', goal_id=goal,
                                        command_written=True, target_deg=target, last_written_deg=target)))
        def remaining(prefix):
            trace = '\n'.join(json.dumps(row) for row in prefix).encode()
            return run.remaining_after_review(cases, trace, 'A', 'model', 'hash')
        self.assertEqual(remaining(rows), cases[14:])
        for patch in ({'ros_send_attempts': []}, {'case': cases[12]}, {'state_confirmation': {}},
                      {'configuration_sha256': 'other'}, {'passed': True}):
            with self.assertRaises(ValueError):
                remaining([*rows[:-1], {**rows[-1], **patch}])

    def test_target_bounds_and_fresh_measurement(self):
        sample = dict(session_id='s1', phase='idle', feedback_valid=True, backend='real',
                      state_confirmed_ns=time.monotonic_ns(), position_raw=675)
        self.assertEqual(run.measured_base_target(sample, 's1', [635, 675]), 663)
        for key, value in [('phase', 'moving'), ('session_id', 'old'), ('state_confirmed_ns', 1),
                           ('feedback_valid', False), ('position_raw', 634), ('backend', 'fake')]:
            with self.assertRaises(ValueError):
                run.measured_base_target(dict(sample, **{key: value}), 's1', [635, 675])

    def test_b1_five_fresh_rgb_frames_one_request_each_no_motion(self):
        from PIL import Image
        stream = io.BytesIO()
        Image.new('RGB', (640, 480)).save(stream, 'JPEG')
        jpeg = stream.getvalue()
        class Provider:
            seq = 0
            def structured_context(self, *, require_image=False):
                if not require_image:
                    return [], {'available': False}, None
                self.seq += 1
                info = dict(source_epoch='rgb', observation_id=str(self.seq), source='raw_camera',
                            sha256=run.sha256(jpeg).hexdigest(), source_stamp_ns=time.time_ns(),
                            received_monotonic_ns=time.monotonic_ns())
                return [dict(observation_id=str(self.seq), source_epoch='rgb')], info, jpeg
        truth = dict(jaw_posture='unknown', gap_visible='clear', object_between_jaws=True)
        class Backend:
            calls = 0

            def transport_statistics(self):
                return {'request_attempts': self.calls}

            def bind_primitive(self, text, obs, image, frame, *, provider):
                self.calls += 1
                answer = run.expected(45 if '45' in text else 75)
                if frame:
                    answer['vision_check'] = truth
                return dict(answer, model='fixture', image_sent=frame is not None,
                            image_observation_id=image.get('observation_id'),
                            request_image_sha256=run.sha256(frame).hexdigest() if frame else None,
                            timings={'request_response_ms': 2})
        cases = run.case_list('B1', 'T2', pose='2', physical_state='block_between')
        stack = SimpleNamespace(sends=[], session_id='session', backend_kind='fake', provider=Provider())
        with tempfile.TemporaryDirectory() as out:
            root = Path(out)
            backend = Backend()
            run.run_vision(stack, cases, {'image': backend}, truth, root, None, provider_kind='fixture')
            rows = [json.loads(line) for line in (root/'trials.jsonl').read_text().splitlines()]
            self.assertTrue(all(row['passed'] for row in rows))
            self.assertEqual(backend.calls, 5)
            self.assertEqual([row['input_mode'] for row in rows], ['image'] * 5)
            self.assertTrue(all(row['model_calls'] == 1 and row['upper_calls'] == 0 for row in rows))
            self.assertFalse(any('pair_id' in row for row in rows))
            self.assertTrue(all(row['driver_backend'] == 'fake' and row['provider'] == 'fixture' for row in rows))
            self.assertEqual(len({row['frame']['observation_id'] for row in rows if row.get('frame')}), 5)
            self.assertEqual(len(list((root/'frames').iterdir())), 5)
            self.assertTrue(all(row['ros_send_attempts'] == [] for row in rows))

    def test_b1_t2_counts_failures_before_and_after_transport_without_retry(self):
        from unittest.mock import Mock, patch
        from hashlib import sha256

        case = run.case_list('B1', 'T2', pose='1', physical_state='empty_closed')[0]
        frame = b'fixture'
        identity = {'source_epoch': 'epoch', 'observation_id': 'frame'}
        meta = {**identity, 'sha256': sha256(frame).hexdigest()}
        stack = SimpleNamespace(sends=[], session_id='fake', backend_kind='fake', provider=Mock())
        backend = Mock()
        backend.transport_statistics.side_effect = [
            {'request_attempts': n} for n in (0, 0, 0, 1)]
        backend.bind_primitive.side_effect = TimeoutError('model response timeout')
        with tempfile.TemporaryDirectory() as out, patch.object(run, 'fresh_context',
                side_effect=[TimeoutError('camera timeout'), ([identity], meta, frame)]):
            path = Path(out)
            run.run_vision(stack, [case, case], {'image': backend}, {}, path, None, provider_kind='fixture')
            rows = [json.loads(line) for line in (path/'trials.jsonl').read_text().splitlines()]
        self.assertEqual(backend.bind_primitive.call_count, 1)
        self.assertEqual([row['model_calls'] for row in rows], [0, 1])
        self.assertTrue(all(not row['passed'] and row['ros_send_attempts'] == [] for row in rows))

    def test_fake_gate_cannot_use_one_pass_or_duplicate_records(self):
        with tempfile.TemporaryDirectory() as out:
            root = Path(out)
            (root/'summary.json').write_text(json.dumps({'passed': 60, 'failed': 0}))
            row = {'group': 'A', 'case': {'case_id': 'fake-01'}}
            (root/'trials.jsonl').write_text((json.dumps(row)+'\n')*60)
            with self.assertRaises(ValueError):
                run.check_fake_gate(root, 'A')

    def test_no_truth_from_command_or_target(self):
        with self.assertRaises(ValueError):
            run.truth_record('{"jaw_posture":"open"}')
        with self.assertRaises(ValueError):
            run.truth_record('{"jaw_posture":"open","gap_visible":"clear","object_between_jaws":1}')

    def test_unconfirmed_motion_retains_evidence_and_never_replays(self):
        from dataclasses import dataclass
        @dataclass
        class Health:
            sqlite_busy_errors: int = 0
        class Stack:
            session_id = 'session'
            sends = []
            calls = 0
            server = SimpleNamespace(action_ledger=SimpleNamespace(health=Health()))
            def __init__(self):
                self.decision_backend = SimpleNamespace(transport_statistics=lambda: {'request_attempts': self.calls})
            def submit(self, text, **kwargs):
                self.calls += 1
                self.sends.append({'goal_id': 'unresolved'})
                self.server.action_ledger.health = Health(1)
                error = TimeoutError()
                error.trial_trace = {'pipeline': {'phase': 'running'}, 'ros_send_attempts': list(self.sends)}
                raise error
        stack = Stack()
        with tempfile.TemporaryDirectory() as out:
            with self.assertRaises(RuntimeError):
                run.run_motion(stack, run.case_list('B1','T3'), Path(out), None,
                               verified_model='model', configuration_sha256='fingerprint')
            row, = (Path(out)/'trials.jsonl').read_text().splitlines()
            row = json.loads(row)
            self.assertEqual(stack.calls, 1)
            self.assertEqual(row['model_calls'], 1)
            self.assertEqual(row['sqlite_blocked'], 1)
            self.assertEqual(row['ros_send_attempts'], [{'goal_id': 'unresolved'}])
            self.assertFalse(row['passed'])

    def test_unconfirmed_ingress_receipt_stops_despite_completed_status(self):
        from dataclasses import dataclass
        from unittest.mock import Mock

        @dataclass
        class Health:
            sqlite_busy_errors: int = 0

        stack = SimpleNamespace(sends=[], session_id='s', decision_backend=object(),
                                server=SimpleNamespace(action_ledger=SimpleNamespace(health=Health())))
        cases = run.case_list('B1', 'T1')
        stack.submit = Mock(return_value=dict(pipeline={'phase':'completed'}, ros_send_attempts=[{'goal_id':'g'}],
                            receipt={'status':'delivery_unknown'}, actual_action=cases[0]['expected_action'],
                            timings={}, state_confirmation={'goal_id':'g'}))
        with tempfile.TemporaryDirectory() as out:
            with self.assertRaisesRegex(RuntimeError, 'unconfirmed'):
                run.run_motion(stack,cases,Path(out),None,verified_model='m',configuration_sha256='f')
            self.assertEqual(stack.submit.call_count,1)
            self.assertFalse(json.loads((Path(out)/'trials.jsonl').read_text())['passed'])
