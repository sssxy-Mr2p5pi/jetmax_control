"""Audit the B1 T2 runner using a localhost HTTP fixture and a localhost ROS fake driver."""
import argparse
import base64
from contextlib import ExitStack
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from sensor_msgs.msg import CompressedImage
from rclpy.qos import qos_profile_sensor_data
from astrbot_ex.core.decision.backends.openai_json import OpenAIJsonBackend, OpenAIJsonConfig
from experiments import real_matrix as runner
from experiments.control_trial import TrialStack, until
from experiments.score_trials import score, verify_frame

class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        parts = body['messages'][-1]['content']
        prompt = json.loads(parts[0]['text'])
        assert set(prompt) == {'instruction', 'catalog'}
        assert [part['type'] for part in parts] == ['text', 'image_url']
        assert body['response_format']['type'] == 'json_schema'
        assert body['response_format']['json_schema']['strict'] is True
        image = base64.b64decode(parts[1]['image_url']['url'].split(',', 1)[1], validate=True)
        digest = sha256(image).hexdigest()
        self.server.posts.append({'path': self.path, 'jpeg_sha256': digest, 'instruction': prompt['instruction']})
        action = runner.expected(45 if '45' in prompt['instruction'] else 75)
        action['vision_check'] = self.server.labels[digest]
        raw = json.dumps({'model': body['model'], 'choices': [{'finish_reason': 'stop',
                            'message': {'role': 'assistant', 'content': json.dumps({'action': action})}}]}).encode()
        self.send_response(200)
        self.send_header('Content-Length', str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def log_message(self, *_):
        pass

def emit_cases(stack, pub, cases, camera, state, source, expected, camera_topic):
    for case in cases:
        filename = f"{camera}-{state}-{case['repeat']}.jpg"
        data = (source / filename).read_bytes()
        digest = sha256(data).hexdigest()
        expected.append(digest)
        packet = CompressedImage(format='jpeg', data=data)
        packet.header.frame_id = 'replay_mujoco_' + camera
        def delivered():
            packet.header.stamp = stack.observer.node.get_clock().now().to_msg()
            pub.publish(packet)
            time.sleep(.012)
            _, meta, _ = stack.provider.structured_context(require_image=True)
            return meta.get('sha256') == digest
        until(delivered, 5, 'replay RGB was not received on ' + camera_topic)
        yield case

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '203' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('this replay requires loopback ROS on domain 203')
    args.output.mkdir(parents=True, exist_ok=False)
    source_rows = [json.loads(line) for line in (args.source/'trials.jsonl').read_text().splitlines()]
    labels = json.loads((args.source.parent/'sim-labels.json').read_text())['labels']
    indexed = {r['image_sha256']: labels[r['scene']] for r in source_rows}
    all_rows, expected = [], []
    with ExitStack() as resources:
        log = resources.enter_context((args.output/'fake-driver.log').open('w'))
        proc = subprocess.Popen(['ros2','run','jetmax_joint_nodes','joint_nodes','--backend','fake','--enable-control'],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def stop():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=10)
        resources.callback(stop)
        server = resources.enter_context(ThreadingHTTPServer(('127.0.0.1', 0), Handler))
        server.posts, server.labels = [], indexed
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        resources.callback(thread.join, 3)
        resources.callback(server.shutdown)
        config = OpenAIJsonConfig(base_url=f'http://127.0.0.1:{server.server_port}/v1', auth_mode='none',
                    model='local-t2-fixture', response_format='json_schema', mode='execute',
                    allow_live_http=True, require_image=True)
        backend = OpenAIJsonBackend(config)
        resources.callback(backend.close)
        topic = '/jetmax_sim/t2_replay/compressed'
        stack = resources.enter_context(TrialStack(args.output/'runtime', decision_backend=backend,
                    group='B1',backend_kind='fake',limits={'gripper':[45,75]},
                    worldstate_bindings={'camera':{'enabled':True,'topic':topic}}, load='unknown'))
        pub = stack.observer.node.create_publisher(CompressedImage, topic, qos_profile_sensor_data)
        until(lambda: pub.get_subscription_count() > 0, 8, 'missing EX camera subscription')
        for pose, camera in [('1','front'), ('2','oblique')]:
            for state in runner.PHYSICAL:
                root = args.output / f'{camera}-{state}'
                root.mkdir()
                cases = runner.case_list('B1', 'T2', pose=pose, physical_state=state)
                iterator = emit_cases(stack, pub, cases, camera, state, args.source, expected, topic)
                runner.run_vision(stack, iterator, {'image': backend}, labels[state], root, None, provider_kind='fixture')
                for line in (root/'trials.jsonl').read_text().splitlines():
                    row = json.loads(line)
                    verify_frame(row, root, {})
                    all_rows.append(row)
        out = score(all_rows)['evidence']['fake_fixture']['B1']['T2']
        checks = {'cases': len(all_rows), 'received_posts': len(server.posts), 'ros_goals': len(stack.sends),
                  'all_requests_match_ordered_jpegs': [p['jpeg_sha256'] for p in server.posts] == expected,
                  'unique_jpegs': len(set(expected)), 'local_binding_passes': sum(r['passed'] for r in all_rows),
                  'upper_calls': sum(r['upper_calls'] for r in all_rows), 'backend': stack.backend_kind,
                  'ros_domain': 203, 'frames': 'replayed archived MuJoCo JPEGs, with local replay timestamps',
                  'score': out}
        (args.output/'posts.json').write_text(json.dumps(server.posts, indent=2, ensure_ascii=False))
        (args.output/'summary.json').write_text(json.dumps(checks, indent=2, ensure_ascii=False))
        print(json.dumps({k:v for k,v in checks.items() if k != 'score'}, ensure_ascii=False))
        assert checks['cases'] == checks['received_posts'] == checks['unique_jpegs'] == checks['local_binding_passes'] == 30
        assert checks['all_requests_match_ordered_jpegs'] and checks['ros_goals'] == checks['upper_calls'] == 0
        assert out['model_requests']['one_per_image_without_text'] == out['images']['fresh_unique_frames'] == 'pass'

if __name__ == '__main__':
    main()
