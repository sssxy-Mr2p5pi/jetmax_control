import copy
import unittest
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from experiments.score_trials import decorate, score, vision_report, truth_labels, verify_frame


def sample(i=0, group='A', stage='T1'):
    target = (45,75)[i % 2]
    start = 100000000 * (i+1)
    aid = 'jetmax_joint.gripper.set_angle.v1'
    action = {'joint':'gripper','action_id':aid,'params':{'mode':'absolute','target_deg':target}}
    goal = 'goal-' + str(i)
    row = dict(group=group, case=dict(case_id=str(i),stage=stage,expected_action=action),
               driver_backend='real', provider_kind='live',
               actual_action=copy.deepcopy(action), model_calls=0 if group=='A' else 1,
               driver_session='session', ros_send_attempts=[dict(goal_id=goal,ros_submit_ns=start+12500000)],
               state_confirmation=dict(state_confirmed_ns=start+20000000, goal_id=goal,session_id='session',
                                       last_written_deg=target,command_written=True,
                                       write_started_ns=start+15000000, write_finished_ns=start+15500000),
               pipeline=dict(phase='completed',instruction_received_ns=start, steps=[{'commands':[{'details':{
                   'ros_goal_id':goal, 'state_confirmed_ns':start+26000000,
                   'observation':{'goal_id':goal,'session_id':'session'}}}]}]),
               timings=dict(request_sent_ns=start+1000000,response_complete_ns=start+10000000,
                            connection_reused=bool(i),connect_tls_ms=0 if i else 1.8))
    return row


class ScorerTest(unittest.TestCase):

    def test_complete_and_incomplete_t1(self):
        rows=[sample(i) for i in range(20)]
        report=score(rows)['evidence']['real_live']['A']['T1']
        self.assertTrue(report['alternating_45_75'])
        self.assertEqual(report['pwm_write']['max_ms'], .5)
        self.assertEqual(report['postcommand_state'],'pass')
        self.assertEqual(report['validation_ledger_ms']['p50_ms'],12.5)
        self.assertEqual(report['end_to_end_ms']['status'],'pass')
        rows.pop()
        report=score(rows)['evidence']['real_live']['A']['T1']
        self.assertEqual(report['postcommand_state'],'unmeasured')
        self.assertEqual(report['end_to_end_ms']['status'],'unmeasured')

    def test_observer_and_ex_confirmation_keep_their_own_evidence(self):
        row = sample()
        item = decorate(row)
        self.assertEqual(item['ros_state_ms'], 7.5)
        self.assertEqual(item['ex_to_driver_state_ms'], 20)
        self.assertEqual(item['end_to_end_ms'], 26)
        row['pipeline']['phase'] = 'unknown'
        self.assertIsNone(decorate(row)['end_to_end_ms'])
        self.assertEqual(decorate(row)['ex_to_driver_state_ms'], 20)
        row['pipeline']['phase'] = 'completed'
        row['state_confirmation']['session_id'] = 'previous'
        self.assertIsNone(decorate(row)['ros_state_ms'])
        self.assertEqual(decorate(row)['end_to_end_ms'], 26)
        detail = row['pipeline']['steps'][0]['commands'][0]['details']
        detail['observation']['goal_id'] = 'previous'
        self.assertIsNone(decorate(row)['end_to_end_ms'])

    def test_fake_upper_generating_time_and_rpc_time_are_separate(self):
        row = sample(group='A', stage='fake')
        row['upper'] = {'host_model_elapsed_ms': 750, 'upper_rpc_ms': 801, 'upper_generation_ms': 800}
        measured = decorate(row)
        self.assertEqual(measured['upper_llm_ms'], 750)
        self.assertEqual(measured['upper_rpc_ms'], 801)
        del row['upper']['host_model_elapsed_ms']
        self.assertIsNone(decorate(row)['upper_llm_ms'])

    def test_wrong_goal_session_duration_and_binding(self):
        row=sample()
        row['actual_action']['params']['target_deg']=45.0
        self.assertFalse(decorate(row)['action_correct'])
        row['state_confirmation']['goal_id']='other'
        self.assertFalse(decorate(row)['state_ok'])
        row['state_confirmation']['write_finished_ns']=123
        self.assertIsNone(decorate(row)['write_ms'])
        row['ros_send_attempts'] += row['ros_send_attempts']
        self.assertFalse(decorate(row)['state_ok'])

    def test_fixture_never_validates_live_latency_or_missing_transport(self):
        rows=[sample(i,'B2','T3') for i in range(20)]
        rows[2]['timings'].pop('connection_reused')
        rows[0]['timings']['connect_tls_ms']=150
        report=score(rows)['evidence']['real_live']['B2']['T3']
        self.assertEqual(report['cold_connect_tls']['status'],'fail')
        self.assertEqual(report['warm_connections'],'unmeasured')
        self.assertEqual(report['pool_quiescent_after_requests'],'unmeasured')
        for r in rows:
            r['provider_kind']='fixture'
        report=score(rows)['evidence']
        self.assertEqual(report['real_live']['B2']['T3']['count'],0)
        self.assertEqual(report['unverified']['B2']['T3']['count'],20)

    def test_t2_truth_and_image_latency_need_fresh_paired_evidence(self):
        r=sample(stage='T2')
        r.update(passed=True,image_sent=True,image_observation_id='c/1',request_image_sha256='f'*64)
        r['timings'].update(entered_ns=1000000,finished_ns=21000000)
        r['frame']={'source_epoch':'e','observation_id':'c/1','width':640,'height':480,
                    'fresh':True,'sha256':'f'*64}
        gt={'jaw_posture':'open','gap_visible':'clear','object_between_jaws':False}
        r['case'].update(vision_truth=gt,pose='1',physical_state='empty_open',repeat=1,pair_id='c')
        r['actual_action']['vision_check']=gt
        r.update(reviewed_frame_truth=gt,frame_content_verified=True)
        first=decorate(r)
        second=decorate(r)
        report=vision_report([first,second],{'c':[1]})
        self.assertEqual(report['vision']['jaw_posture']['measured'],1)
        self.assertFalse(report['grid_complete'])
        self.assertEqual(report['fresh_unique_frames'],'fail')
        self.assertEqual(report['paired_image_overhead'][0]['extra_ms'],19)
        self.assertEqual(report['paired_n'],1)
        self.assertEqual(report['by_pose']['1']['empty_trials'], 1)
        self.assertEqual(report['by_pose']['1']['false_object_claims'], 0)
        self.assertEqual(report['by_pose']['2']['empty_trials'], 0)
        r['request_image_sha256'] = '0'*64
        unmatched = vision_report([decorate(r)], {'c': [1]})
        self.assertEqual(unmatched['frame_review']['request_digest_mismatch'], 1)
        self.assertEqual(unmatched['paired_n'], 0)
        self.assertEqual(unmatched['vision']['jaw_posture']['measured'], 0)
        del r['request_image_sha256']
        legacy = vision_report([decorate(r)], {'c': [1]})
        self.assertEqual(legacy['fresh_unique_frames'], 'unmeasured')
        self.assertEqual(legacy['frame_review']['missing_request_digest'], 1)

    def test_b1_t2_counts_historical_text_calls(self):
        images = [sample(i, 'B1', 'T2') for i in range(30)]
        def counts(rows):
            return score(rows)['evidence']['real_live']['B1']['T2']['model_requests']
        self.assertEqual(counts(images), {'image_trials': 30, 'additional_text_trials': 0,
                         'attempts': 30, 'one_per_image_without_text': 'pass'})
        controls = [sample(i, 'B1', 'T2_control') for i in range(30)]
        self.assertEqual(counts(images + controls), {'image_trials': 30, 'additional_text_trials': 30,
                         'attempts': 60, 'one_per_image_without_text': 'fail'})
        controls[0].pop('model_calls')
        self.assertIsNone(counts(images + controls)['attempts'])

    def test_frame_review_uses_archived_bytes_and_rejects_conflicting_labels(self):
        labels={'jaw_posture':'open','gap_visible':'clear','object_between_jaws':False}
        with TemporaryDirectory() as tmp:
            directory=Path(tmp)
            from PIL import Image
            Image.new('RGB', (640,480)).save(directory/'frame.jpg')
            jpeg=(directory/'frame.jpg').read_bytes()
            digest=hashlib.sha256(jpeg).hexdigest()
            row={'frame':{'sha256':digest,'path':'frame.jpg'}}
            source=directory/'labels.jsonl'
            truth={'sha256':digest,'vision_truth':labels}
            source.write_text(json.dumps(truth))
            indexed=truth_labels([source])
            verify_frame(row,directory,indexed)
            self.assertEqual(row['reviewed_frame_truth'],labels)
            (directory/'frame.jpg').write_bytes(b'different')
            verify_frame(row,directory,indexed)
            self.assertFalse(row['frame_content_verified'])
            self.assertNotIn('reviewed_frame_truth',row)
            # A matching checksum alone is insufficient to prove this is a usable source JPEG.
            for fmt, size in [('PNG', (640,480)), ('JPEG', (1,1))]:
                Image.new('RGB',size).save(directory/'frame.jpg',format=fmt)
                row['frame']['sha256']=hashlib.sha256((directory/'frame.jpg').read_bytes()).hexdigest()
                verify_frame(row,directory,indexed)
                self.assertFalse(row['frame_content_verified'])
            source.write_text(json.dumps([truth,{**truth,'vision_truth':{**labels,'jaw_posture':'closed'}}]))
            with self.assertRaisesRegex(ValueError,'conflict'):
                truth_labels([source])

    def test_zero_goal_rejections_and_signed_arm_window(self):
        r=sample(stage='fake')
        r['case']['expected_action']=None
        r['pipeline']['phase']='rejected'
        self.assertFalse(decorate(r)['action_correct'])
        r['ros_send_attempts']=[]
        self.assertTrue(decorate(r)['action_correct'])
        r=sample(stage='T4')
        r['case'].update(operator_window_raw=[635,675],operator_window_confirmed=True,initial_raw=649)
        r['case']['expected_action']={'joint':'arm_base','action_id':'id','params':{'mode':'absolute','target_raw':661}}
        r['actual_action']=r['case']['expected_action']
        r['state_confirmation'].update(position_raw=660,feedback_valid=True,tolerance_raw=5)
        report=score([r])['evidence']['real_live']['A']['T4']
        self.assertEqual(report['postcommand_state'],'pass')
        self.assertEqual(report['operator_windows'],'pass')
        r['state_confirmation']['session_id']='previous'
        self.assertEqual(score([r])['evidence']['real_live']['A']['T4']['postcommand_state'],'fail')
