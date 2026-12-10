"""Run the two T2 inference paths with loopback model fixtures and a synthetic ROS camera."""
import asyncio
import base64
from contextlib import ExitStack
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time

from PIL import Image, ImageDraw
from rclpy.context import Context
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from astrbot_ex.core.decision.backends.openai_json import OpenAIJsonConfig, OpenAIJsonBackend
from astrbot_ex.core.decision.backends.structured import StructuredBackend
from control_trial import TrialStack
from real_matrix import case_list, expected, run_vision
from score_trials import score, verify_frame
from plugins.astrbot.astrbot_plugin_jetmax_tools import trial_channel
from plugins.astrbot.astrbot_plugin_jetmax_tools.upper_tools import NAMES

TRUTH = dict(jaw_posture='open', gap_visible='clear', object_between_jaws=False)

def capture_reply(text, image, seen):
    if image is None:
        digest = None
    else:
        prefix, b64 = image.split(',', 1)
        assert prefix == 'data:image/jpeg;base64'
        data = base64.b64decode(b64, validate=True)
        with Image.open(BytesIO(data)) as frame:
            frame.load()
            assert frame.format == 'JPEG' and frame.size == (640, 480)
        digest = sha256(data).hexdigest()
    seen.append(digest)
    result = expected(45 if '45' in text else 75)
    if image is not None:
        result['vision_check'] = TRUTH
    return result

class HttpFixture(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    def log_message(self, *_):
        pass
    def do_POST(self):
        data = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        content = data['messages'][1]['content']
        text = json.loads(content[0]['text'])['instruction']
        image = content[1]['image_url']['url'] if len(content)==2 else None
        action = capture_reply(text, image, self.server.seen)
        reply = dict(model=data['model'], choices=[dict(finish_reason='stop',
            message=dict(role='assistant',content=json.dumps(dict(action=action))))])
        body = json.dumps(reply).encode()
        self.send_response(200)
        self.send_header('Content-Type','application/json')
        self.send_header('Content-Length',str(len(body)))
        self.end_headers()
        self.wfile.write(body)

def camera(stack):
    ctx = Context()
    ctx.init(args=[], domain_id=201)
    stack.callback(ctx.try_shutdown)
    node=Node('synthetic_jaw_camera', context=ctx)
    stack.callback(node.destroy_node)
    topic='/jetmax_test/synthetic_rgb/compressed'
    writer=node.create_publisher(CompressedImage, topic, 1)
    stop=threading.Event()
    def publish():
        i=0
        while not stop.wait(.04):
            img=Image.new('RGB',(640,480),'#50575e')
            draw=ImageDraw.Draw(img)
            draw.rectangle((210,210,235,300),fill='white')
            draw.rectangle((340,210,365,300),fill='white')
            draw.text((10,10),str(i),fill='white')
            buffer=BytesIO()
            img.save(buffer,'JPEG')
            msg=CompressedImage()
            msg.header.frame_id='synthetic_gripper'
            msg.header.stamp=node.get_clock().now().to_msg()
            msg.format='rgb8; jpeg compressed bgr8'
            msg.data=buffer.getvalue()
            writer.publish(msg)
            i+=1
    thread=threading.Thread(target=publish)
    thread.start()
    stack.callback(thread.join)
    stack.callback(stop.set)
    return topic

def models(stack, out):
    server=ThreadingHTTPServer(('127.0.0.1',0),HttpFixture)
    server.seen=[]
    thread=threading.Thread(target=server.serve_forever)
    thread.start()
    stack.callback(server.server_close)
    stack.callback(thread.join)
    stack.callback(server.shutdown)
    sockdir=stack.enter_context(tempfile.TemporaryDirectory())
    path=Path(sockdir)/'model.sock'
    os.environ['JETMAX_TRIAL_SOCKET']=str(path)
    upper_seen=[]
    async def answer(text, tools, image):
        return ['jetmax_gripper'],[capture_reply(text,image,upper_seen)],'offline-upper'
    loop=asyncio.new_event_loop()
    worker=threading.Thread(target=loop.run_forever)
    worker.start()
    stack.callback(loop.close)
    stack.callback(worker.join)
    stack.callback(loop.call_soon_threadsafe,loop.stop)
    session=asyncio.run_coroutine_threadsafe(trial_channel.InferenceSession.start(path,NAMES,answer),loop).result(3)
    stack.callback(lambda: asyncio.run_coroutine_threadsafe(session.close(),loop).result(3))
    return (upper_seen,server.seen), f'http://127.0.0.1:{server.server_port}/v1'

def main():
    out=Path(sys.argv[1]).resolve()
    assert os.environ['ROS_DOMAIN_ID']=='201' and os.environ['ROS_LOCALHOST_ONLY']=='1'
    out.mkdir()
    with ExitStack() as stack:
        topic=camera(stack)
        seen, url=models(stack,out)
        log=stack.enter_context((out/'driver.log').open('w'))
        proc=subprocess.Popen(['ros2','run','jetmax_joint_nodes','joint_nodes','--backend','fake','--enable-control'],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        def stop():
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                proc.wait(10)
        stack.callback(stop)
        all_rows=[]
        for group, peer in zip(('A','B1'),seen):
            folder=out/group
            folder.mkdir()
            with ExitStack() as block:
                if group=='A':
                    backends={'text':StructuredBackend(),'image':StructuredBackend()}
                else:
                    backends={}
                    for mode in ('text','image'):
                        config=OpenAIJsonConfig(base_url=url,model='offline-b1',mode='execute',
                            require_image=mode=='image',allow_live_http=True,auth_mode='none',response_format='json_object')
                        model=OpenAIJsonBackend(config)
                        block.callback(model.close)
                        backends[mode]=model
                trial=block.enter_context(TrialStack(folder/'stack',group=group,decision_backend=backends['text'],
                      backend_kind='fake',limits={'gripper':[45,75]},
                      worldstate_bindings={'camera':{'enabled':True,'topic':topic}}))
                cases=case_list(group,'T2',pose='1',physical_state='empty_open')
                run_vision(trial,cases,backends,None,folder,trial_channel.generate,
                           provider_kind='fixture',expected_upper_model='offline-upper')
                rows=[json.loads(s) for s in (folder/'trials.jsonl').read_text().splitlines()]
                assert len(peer)==len(rows)==10 and not trial.sends
                for row, wire in zip(rows,peer):
                    if row.get('passed') is not True: raise AssertionError((group,row.get('input_mode'),row.get('error_type'),row.get('error_code')))
                    assert row['driver_backend']=='fake' and row['provider']=='fixture'
                    assert row['request_image_sha256']==wire
                    if row['input_mode']=='image':
                        assert wire is not None and row['frame']['sha256']==wire
                        verify_frame(row,folder,{})
                        assert row['frame_content_verified']
                    else:
                        assert wire is None and not row.get('frame')
                (folder/'receiver_sha256.json').write_text(json.dumps(peer,indent=2)+'\n')
                all_rows+=rows
        report=score(all_rows)['evidence']
        for group in ('A','B1'):
            metrics=report['fake_fixture'][group]['T2']['images']
            assert metrics['paired_n']==5 and metrics['vision']['jaw_posture']['measured']==0
            assert report['real_live'][group]['T2']['count']==0
        summary={'driver':'fake','provider':'loopback fixtures','camera':'synthetic / 640x480',
            'per_group':{'A':{'pairs':5,'matching_image_digests':5},'B1':{'pairs':5,'matching_image_digests':5}},
            'real_model_requests':0,'ros_goal_attempts':0,'field_accuracy_samples':0}
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(json.dumps(summary),flush=True)
if __name__=='__main__':
    main()
