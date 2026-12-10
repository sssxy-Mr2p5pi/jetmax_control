import base64
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import unittest

from astrbot_ex.core.decision.backends.openai_json import OpenAIJsonBackend, OpenAIJsonConfig
from experiments import t2_replay as replay


class CapturingHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *_):
        pass

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        self.server.requests.append(body)
        content = body['messages'][1]['content']
        instruction = json.loads(content[0]['text'])['instruction']
        target = 45 if '45' in instruction else 75
        action = dict(joint='gripper', action_id='jetmax_joint.gripper.set_angle.v1',
                      params=dict(mode='absolute', target_deg=target))
        if len(content) > 1:
            image = base64.b64decode(content[1]['image_url']['url'].split(',', 1)[1], validate=True)
            pose = next(p for p, digest in replay.HASHES.items() if digest == sha256(image).hexdigest())
            action['vision_check'] = replay.LABELS[pose]
        result = {'model': body['model'], 'choices': [{'finish_reason': 'stop',
                  'message': {'role': 'assistant', 'content': json.dumps({'action': action})}}]}
        data = json.dumps(result).encode()
        self.send_response(200)
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


class ArchivedT2Test(unittest.TestCase):
    def test_warmup_transport_failure_is_distinct_from_model_quality(self):
        self.assertEqual(replay.infrastructure_errors([{'group':'B2','mode':'image','error':'http_500'}]),
                         [('B2','image','http_500')])
        self.assertEqual(replay.infrastructure_errors([{'error':'no_action'}, {'action_correct':False}]), [])

    def test_matched_wire_payload_and_counts(self):
        server = ThreadingHTTPServer(('127.0.0.1', 0), CapturingHandler)
        server.requests = []
        thread = threading.Thread(target=server.serve_forever, kwargs={'poll_interval': .01}, daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(thread.join, 2)
        self.addCleanup(server.shutdown)
        provider = replay.JointPrimitiveProvider(None, {})
        refs = replay.load_refs(replay.ARCHIVE)
        backends = {}
        for group in replay.GROUPS:
            config = OpenAIJsonConfig(base_url=f'http://127.0.0.1:{server.server_port}/v1', model=replay.MODEL,
                                      allow_live_http=True, mode='shadow', response_format='json_object')
            backends[group] = OpenAIJsonBackend(config)
            self.addCleanup(backends[group].close)
        rows, paired = [], {}
        for phase, group, mode, case in replay.schedule():
            row = replay.trial(backends[group], provider, refs, phase, group, mode, case)
            body = server.requests[-1]
            self.assertTrue(row['received'] and row['action_correct'])
            self.assertEqual(row['ros_send_attempts'], [])
            self.assertEqual(body['response_format'], {'type': 'json_object'})
            key = (phase, row['pair'], mode)
            if key in paired:
                self.assertEqual(body, paired[key])
            paired[key] = body
            self.assertEqual(row['request_image_sha256'], replay.HASHES[row['pose']] if mode == 'image' else None)
            self.assertEqual(len(body['messages'][1]['content']), 2 if mode == 'image' else 1)
            rows.append(row)
        scores = replay.summarize(rows)
        self.assertEqual((len(server.requests),scores['recorded'],len(scores['warmups']),scores['ros_goal_count']),
                         (44,40,4,0))
        self.assertTrue(all(s['action_correct'] == 10 for s in scores['results'].values()))
        self.assertTrue(all(s['fully_matched'] == 5 for s in scores['visual'].values()))
        self.assertFalse(scores['errors'])
        for mode in replay.MODES:
            selected = [r for r in rows if r['phase'] == 'formal' and r['mode'] == mode]
            self.assertEqual(sum(r['group'] == 'B1' for r in selected[::2]), 5)
        for group in replay.GROUPS:
            selected = [r for r in rows if r['phase'] == 'formal' and r['group'] == group]
            self.assertEqual(sum(r['mode'] == 'text' for r in selected[::2]), 5)
        # Paired timing excludes a lost response without replacing it with a zero.
        next(r for r in rows if r['phase'] == 'formal' and r['mode'] == 'image' and r['group'] == 'B2')['received'] = False
        self.assertEqual(replay.summarize(rows)['b2_minus_b1_ms']['image']['n'], 9)


if __name__ == '__main__':
    unittest.main()
