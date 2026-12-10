"""Run the packaged /jetmax handler with an in-process AstrBot event, loopback HTTP, and a ROS fake."""
import argparse
import base64
from contextlib import ExitStack
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
from unittest.mock import patch
from zipfile import ZipFile

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from astrbot_ex.core.decision.backends.openai_json import OpenAIJsonConfig, OpenAIJsonBackend
from experiments.control_trial import TrialStack, until
from experiments.real_matrix import expected

class Model(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        parts = body['messages'][-1]['content']
        assert body['response_format']['json_schema']['strict'] is True
        text = json.loads(parts[0]['text'])['instruction']
        target = 45 if '45' in text else 75
        action = expected(target)
        digest = None
        if len(parts) == 2:
            data = base64.b64decode(parts[1]['image_url']['url'].split(',', 1)[1], validate=True)
            digest = sha256(data).hexdigest()
            action['vision_check'] = {'jaw_posture':'closed', 'gap_visible':'clear', 'object_between_jaws':False}
        self.server.posts.append({'instruction':text, 'jpeg_sha256':digest, 'parts':len(parts)})
        raw = json.dumps({'model':body['model'], 'choices':[{'finish_reason':'stop','message':{
            'role':'assistant', 'content':json.dumps({'action':action})}}]}).encode()
        self.send_response(200)
        self.send_header('Content-Length', str(len(raw))); self.end_headers(); self.wfile.write(raw)
    def log_message(self, *_):
        pass

def chat_host(kit, out, stack):
    # Only the AstrBot API decorators and event transport are represented locally.
    api = ModuleType('astrbot.api')
    event = ModuleType('astrbot.api.event')
    event.AstrMessageEvent = object
    passthrough = lambda *a, **k: (lambda fn: fn)
    event.filter = SimpleNamespace(permission_type=passthrough, command=passthrough,
                                    PermissionType=SimpleNamespace(ADMIN='admin'))
    api.star = SimpleNamespace(Star=object, register=passthrough)
    api.FunctionTool = api.ToolSet = object
    with ZipFile(kit/'dist/astrbot_plugin_jetmax_tools.zip') as archive:
        archive.extractall(out)
    sys.path.insert(0, str(out))
    with patch.dict(sys.modules, {'astrbot':ModuleType('astrbot'), 'astrbot.api':api, 'astrbot.api.event':event}):
        host = importlib.import_module('astrbot_plugin_jetmax_tools.main').JetMaxTools()
    bridge = SimpleNamespace(upper_ready=True, upper_control_occupied=lambda:False,
        upper_settings=SimpleNamespace(control_route_ref='joint-trial'), _upper=SimpleNamespace(control=stack.control))
    host.context = SimpleNamespace(get_registered_star=lambda _:SimpleNamespace(star_cls=bridge))
    return host

async def issue(host, text, event_id):
    ev = SimpleNamespace(message_str='/jetmax ' + text, unified_msg_origin='chat-fixture',
                         message_obj=SimpleNamespace(message_id=event_id), plain_result=lambda s:s)
    messages = [msg async for msg in host.jetmax(ev)]
    assert len(messages) == 1, messages
    return json.loads(messages[0])

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kit', type=Path); parser.add_argument('jpeg', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    assert os.environ['ROS_DOMAIN_ID'] == '211' and os.environ['ROS_LOCALHOST_ONLY'] == '1'
    args.output.mkdir(parents=True, exist_ok=False)
    jpeg = args.jpeg.read_bytes()
    image_sha = sha256(jpeg).hexdigest()
    results = []
    with ExitStack() as resources:
        tmp = Path(resources.enter_context(tempfile.TemporaryDirectory()))
        log = resources.enter_context((args.output/'driver.log').open('w'))
        proc = subprocess.Popen(['ros2','run','jetmax_joint_nodes','joint_nodes','--backend','fake','--enable-control'],
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def stop():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT); proc.wait(timeout=12)
        resources.callback(stop)
        http = resources.enter_context(ThreadingHTTPServer(('127.0.0.1',0), Model))
        http.posts = []
        worker = threading.Thread(target=http.serve_forever, daemon=True); worker.start()
        resources.callback(worker.join, 3); resources.callback(http.shutdown)
        config = OpenAIJsonConfig(base_url=f'http://127.0.0.1:{http.server_port}/v1', model='chat-fixture',
                                  response_format='json_schema', mode='execute', allow_live_http=True, require_image=False)
        backend = OpenAIJsonBackend(config)
        resources.callback(backend.close)
        topic='/jetmax_sim/chat_wire/compressed'
        stack=resources.enter_context(TrialStack(tmp/'runtime', group='B1', backend_kind='fake',
             decision_backend=backend, limits={'gripper':[45,75]},worldstate_bindings={'camera':{'enabled':True,'topic':topic}}))
        host=chat_host(args.kit, tmp/'host', stack)
        pub=stack.observer.node.create_publisher(CompressedImage, topic, qos_profile_sensor_data)
        until(lambda:pub.get_subscription_count() > 0, 8, 'no EX camera subscription')
        def publish():
            msg=CompressedImage(format='jpeg',data=jpeg)
            msg.header.frame_id='sim_replay'
            msg.header.stamp=stack.observer.node.get_clock().now().to_msg()
            pub.publish(msg)
        def deliver(text, event):
            sent, stopped, calls = len(stack.sends), len(stack.stop_requests), len(http.posts)
            start=time.monotonic_ns()
            receipt=stack.loop.run_until_complete(issue(host, text, event))
            row=stack._collect(receipt['batch_id'],receipt['request_id'],start,receipt,sent,stopped,12)
            outcome={'text':text,'event':event,'receipt':receipt,'phase':row['pipeline']['phase'],
                     'reason':row['pipeline'].get('reason'),'actual_action':row.get('actual_action'),
                     'state_confirmation':row.get('state_confirmation'), 'goal_count':len(stack.sends)-sent,
                     'posts':http.posts[calls:]}
            results.append(outcome)
            return outcome
        a=deliver('将夹爪移动到45度。','one')
        assert a['phase']=='completed' and a['goal_count']==1 and a['state_confirmation']['last_written_deg']==45
        assert a['posts']==[{'instruction':a['text'],'jpeg_sha256':None,'parts':1}]
        stop_camera=threading.Event()
        def replay():
            while not stop_camera.is_set():
                publish()
                stop_camera.wait(.05)
        thread=threading.Thread(target=replay,daemon=True);thread.start()
        try:
            until(lambda:stack.provider.structured_context(require_image=True)[1].get('sha256')==image_sha,5,'frame absent')
            b=deliver('看图 将夹爪移动到75度。','two')
        finally:
            stop_camera.set();thread.join(2)
        assert b['phase']=='completed' and b['goal_count']==1 and b['state_confirmation']['last_written_deg']==75
        assert b['posts']==[{'instruction':b['text'],'jpeg_sha256':image_sha,'parts':2}]
        retry=stack.loop.run_until_complete(issue(host, b['text'], 'two'))
        assert retry['duplicate'] and not retry['sent'] and retry['batch_id']==b['receipt']['batch_id']
        until(lambda:stack.provider.structured_context(require_image=True)[2] is None,4,'replay frame failed to expire')
        missing=deliver(b['text'],'three')
        assert missing['phase'] not in ('completed','bound') and not missing['posts'] and missing['goal_count']==0
        assert len(stack.sends)==2 and len(http.posts)==2
        evidence={'host':'packaged handler, simulated AstrBot SDK event/decorators; real A.E.B protocol and EX',
            'source':'archived MuJoCo RGB with local replay time', 'image_sha256':image_sha,
            'domain':211,'driver':'fake','model':'loopback HTTP','model_posts':len(http.posts),
            'ros_goals':len(stack.sends),'upper_model_api_available':False,'duplicate_receipt':retry,'trials':results}
        (args.output/'result.json').write_text(json.dumps(evidence, ensure_ascii=False,indent=2, allow_nan=False))
        print([(r['phase'],len(r['posts']),r['goal_count']) for r in results],flush=True)

if __name__=='__main__': main()
