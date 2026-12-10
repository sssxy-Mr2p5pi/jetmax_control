import asyncio
from copy import deepcopy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, patch

from experiments import fake_matrix as fake
from experiments import real_matrix as real


class FakeEvidenceTest(unittest.TestCase):
    def test_unresolved_receipt_with_positive_snapshot_still_stops(self):
        self.assertTrue(fake.unresolved(dict(receipt={'status': 'delivery_unknown'},
                         pipeline={'phase': 'completed'}, ros_send_attempts=[])))

    def passing_rows(self, provider):
        rows = []
        for case in fake.cases():
            action = case['expected_action']
            goal = case['case_id']
            sent = dict(goal_id=goal, ros_submit_ns=10)
            state = dict(goal_id=goal, session_id='driver', joint=case['joint'], backend='fake',
                         state_confirmed_ns=20, command_written=True)
            if action:
                params = action['params']
                if case['joint'] == 'gripper':
                    target = params.get('target_deg', 60)
                    sent.update(target_deg=target)
                    state.update(target_deg=target, last_written_deg=target)
                else:
                    target = params.get('target_raw', 550)
                    sent.update(target_raw=target, duration_ms=params['duration_ms'])
                    state.update(target_raw=target, position_raw=target, tolerance_raw=2, feedback_valid=True)
            rows.append(dict(case={k:v for k,v in case.items() if k != 'fixture_action'}, passed=True,
                 group='B1', provider=provider, driver_backend='fake', driver_session='driver', actual_action=action,
                 observed_model='model', configuration_sha256='hash', ros_send_attempts=[sent] if action else [],
                 pipeline={'phase':'completed' if action else 'rejected'}, state_confirmation=state if action else None))
        return rows

    def write_run(self, root, provider, rows):
        meta = dict(provider_mode=provider, configuration_sha256='hash', model='model', n=20, passed=20)
        summary = dict(provider=provider, groups=['B1'], groups_verified={'B1':meta}, total=len(rows))
        (root/'summary.json').write_text(json.dumps(summary))
        (root/'trials.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))

    def test_selected_fixture_checks_the_canonical_cases_goal_and_session(self):
        with tempfile.TemporaryDirectory() as out:
            root = Path(out)
            rows = self.passing_rows('fixture')
            self.write_run(root,'fixture',rows)
            real.check_fake_gate(root,'B1')
            with self.assertRaises(ValueError):
                real.check_fake_gate(root,'A')
            for change in ({'case': rows[1]['case']}, {'pipeline': {'phase':'unknown'}},
                           {'state_confirmation':dict(rows[0]['state_confirmation'],session_id='old')},
                           {'ros_send_attempts':rows[0]['ros_send_attempts'] * 2}):
                self.write_run(root,'fixture',[{**rows[0],**change}, *rows[1:]])
                with self.assertRaises(ValueError):
                    real.check_fake_gate(root,'B1')

    def test_live_gate_demands_current_model_and_an_independent_case_sequence(self):
        with tempfile.TemporaryDirectory() as out:
            root = Path(out)
            rows = self.passing_rows('live')
            def check(items):
                self.write_run(root,'live',items)
                real.check_live_gate(root,'B1','model','hash')
            check(rows)
            for change in ({'observed_model':'old'}, {'configuration_sha256':'old'},
                           {'provider':'fixture'}, {'driver_backend':'real'}, {'state_confirmation':None},
                           {'case':dict(rows[0]['case'],text='replacement')}, {'case':rows[1]['case']}):
                with self.subTest(change=change), self.assertRaises(ValueError):
                    check([{**rows[0],**change}, *rows[1:]])
            duplicate = deepcopy(rows)
            goal = rows[0]['ros_send_attempts'][0]['goal_id']
            duplicate[1]['ros_send_attempts'][0]['goal_id'] = goal
            duplicate[1]['state_confirmation']['goal_id'] = goal
            with self.assertRaises(ValueError):
                check(duplicate)
            for index, fields in [(0,dict(feedback_valid=False)), (0,dict(position_raw=999)),
                                  (0,dict(state_confirmed_ns=1)), (0,dict(joint='arm_elbow')),
                                  (7,dict(last_written_deg=45))]:
                altered = deepcopy(rows)
                altered[index]['state_confirmation'].update(fields)
                with self.subTest(fields=fields), self.assertRaises(ValueError):
                    check(altered)


class RuntimeEvidenceTest(unittest.TestCase):
    def setUp(self):
        try:
            import control_trial
        except ImportError as exc:
            self.skipTest('requires sourced ROS and EX: ' + exc.name)
        self.trial = control_trial

    def test_upper_rpc_failure_is_timed_and_secret_safe(self):
        from plugins.astrbot.astrbot_plugin_jetmax_tools import upper_tools
        trial = object.__new__(self.trial.TrialStack)
        trial.group, trial.backend_kind, trial.session_id = 'A', 'fake', 'driver'
        trial.sends, trial.stop_requests = [], []
        trial.loop = asyncio.new_event_loop()
        self.addCleanup(trial.loop.close)
        trial.control = object()
        trial.server = Mock()
        trial.server.decision_service.primitives.status.return_value = {'batch_id': None}
        async def request(control, route, event, text, call):
            return await call(text, [], None)
        with patch.object(upper_tools, 'run_tool_call', request):
            row = trial.submit_upper('instruction', AsyncMock(side_effect=ValueError('secret for test')))
        self.assertEqual(row['receipt']['status'], 'upper_failed')
        self.assertEqual(row['upper']['upper_calls'], 1)
        self.assertGreaterEqual(row['upper']['upper_rpc_ms'], 0)
        self.assertNotIn('secret for test', json.dumps(row))
        self.assertTrue(fake.unresolved(row))

    def test_timeout_records_partial_summary_and_aborts_next_case(self):
        from contextlib import ExitStack
        with tempfile.TemporaryDirectory() as out, ExitStack() as patches:
            root = Path(out)
            (root/'experiments/runs').mkdir(parents=True)
            config = SimpleNamespace(deadline_ms=20000, model='offline', base_url='http://localhost/v1',
                                     auth_mode='none', response_format='json_object', require_image=False)
            backend = SimpleNamespace(config=config, _request=Mock())
            stack = Mock()
            stack.session_id, stack.sends, stack.stop_requests = 'driver', [], []
            captured = dict(request_id='req', receipt={'status':'received'}, pipeline={'phase':'running'},
                            actual_action=None, ros_send_attempts=[{'goal_id':'observed'}],
                            state_confirmation=None, timings={'entered_ns':1,'finished_ns':2})
            error = TimeoutError('secret for test')
            error.trial_trace = captured
            stack.submit.side_effect = error
            ctor = patches.enter_context(patch.object(self.trial,'TrialStack'))
            ctor.return_value.__enter__.return_value = stack
            patches.enter_context(patch.object(self.trial,'ROOT',root))
            patches.enter_context(patch.object(self.trial,'model_backend_from_environment',return_value=backend))
            process = patches.enter_context(patch.object(fake.subprocess,'Popen'))
            process.return_value.poll.side_effect = [None,0]
            patches.enter_context(patch('sys.argv',['test','--provider','live','--group','B1','--case-limit','2']))
            patches.enter_context(patch.dict(fake.os.environ))
            self.assertEqual(fake.main(), 1)
            self.assertEqual(stack.submit.call_count,1)
            self.assertEqual(stack.submit.call_args.kwargs['timeout_s'],32)
            run, = (root/'experiments/runs').iterdir()
            summary = json.loads((run/'summary.json').read_text())
            trace = (run/'trials.jsonl').read_text()
            self.assertNotIn('secret for test',trace)
            row = json.loads(trace)
            self.assertEqual(row['ros_send_attempts'],[{'goal_id':'observed'}])
            self.assertEqual((summary['total'],summary['failed'],summary['expected_total'],summary['complete']), (1,1,2,False))
