"""Offline check of the transmitted OpenAI schema with a realistic Chat Completions reply."""
import base64
import copy
import hashlib
from io import BytesIO
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time
from types import SimpleNamespace
import unittest

from jsonschema import Draft7Validator
from PIL import Image

from astrbot_ex.core.decision.backends.openai_json import OpenAIJsonBackend, OpenAIJsonConfig
from plugins.control.jetmax_joint.primitive_provider import JointPrimitiveProvider
from plugins.perception.worldstate.store import WorldStateStore


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, *_):
        pass

    def do_POST(self):
        request=json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        self.server.requests.append(request)
        result={'action':self.server.action}
        raw=json.dumps({'id':'chatcmpl-local-fixture','object':'chat.completion','created':1795610000,
                        'model':request['model'],'choices':[{'index':0,'finish_reason':'stop',
                        'message':{'role':'assistant','content':json.dumps(result)}}],
                        'usage':{'prompt_tokens':20,'completion_tokens':15,'total_tokens':35}}).encode()
        self.send_response(200)
        self.send_header('Content-Type','application/json')
        self.send_header('Content-Length',str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)


class StructuredWireTest(unittest.TestCase):
    def test_signed_wire_and_local_bounds_agree(self):
        from plugins.control.jetmax_joint import structured
        for unit, limit in [('raw', 1000), ('deg', 90)]:
            action = {'unit':unit}
            field = 'delta_' + unit
            on_wire = structured.params_schema(action, 'delta', wire=True)['properties'][field]
            local = structured.params_schema(action, 'delta')['properties'][field]
            for value in (-limit-1, -limit, -11, -9, -1, 0, 1, limit, limit+1, .5, True):
                expected = type(value) is int and -limit <= value <= limit
                self.assertEqual(Draft7Validator(on_wire).is_valid(value), expected)
                self.assertEqual(Draft7Validator(local).is_valid(value), expected)

    def test_real_schema_validates_chat_completion_action_text_and_image(self):
        store = WorldStateStore()
        pixels = BytesIO()
        Image.new("RGB", (640, 480), "silver").save(pixels, format="JPEG")
        jpeg = pixels.getvalue()

        def capture():
            sec, nano = divmod(time.time_ns(), 1_000_000_000)
            message = {"format": "bgr8; jpeg compressed bgr8", "data": jpeg,
                       "header": {"frame_id": "rgb_fixture", "stamp": {"sec": sec, "nanosec": nano}}}
            self.assertTrue(store.ingest("camera", {
                "received_monotonic_ns": time.monotonic_ns(), "message": message,
                "source_id": "offline-camera-2", "generation": 1, "binding_generation": 1}))

        def call(method, *, timeout):
            self.assertEqual(method, "raw_frame")
            return store.raw_frame()

        provider = JointPrimitiveProvider(SimpleNamespace(snapshot=lambda names: []),
            {"worldstate": SimpleNamespace(call=call)},
            SimpleNamespace(lock=threading.Lock(), structured_params=lambda binding: binding["params"]))
        server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        server.requests=[]
        thread=threading.Thread(target=server.serve_forever,kwargs={'poll_interval':.01})
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(thread.join,2)
        self.addCleanup(server.shutdown)
        valid={'joint':'gripper','action_id':'jetmax_joint.gripper.set_angle.v1','params':{'mode':'absolute','target_deg':45}}
        for vision in (False,True):
            config=OpenAIJsonConfig(base_url='http://127.0.0.1:%d/v1'%server.server_port,
                                    model='local-fixture',allow_live_http=True,mode='execute',require_image=vision)
            backend=OpenAIJsonBackend(config)
            self.addCleanup(backend.close)
            server.action=copy.deepcopy(valid)
            if vision:
                server.action['vision_check']={'jaw_posture':'open','gap_visible':'clear','object_between_jaws':False}
            capture()
            obs, meta, binary = provider.structured_context(require_image=vision)
            result=backend.bind_primitive('夹爪打开至 45 度',obs,meta,binary,provider=provider)
            self.assertEqual(result['state'],'ready')
            incoming=server.requests[-1]
            response_format=incoming['response_format']
            self.assertEqual(response_format['type'],'json_schema')
            envelope=response_format['json_schema']
            self.assertIs(envelope['strict'],True)
            schema=envelope['schema']
            Draft7Validator.check_schema(schema)
            validator=Draft7Validator(schema)
            validator.validate({'action':server.action})
            validator.validate({'action':None})
            bad=copy.deepcopy(server.action)
            bad['params']['target_deg']=124
            self.assertFalse(validator.is_valid({'action':bad}))
            self.assertFalse(validator.is_valid({'action':server.action,'padding':True}))
            if vision:
                self.assertFalse(validator.is_valid({'action':valid}))
            self.assertEqual(len(incoming['messages'][-1]['content']),2 if vision else 1)
            if vision:
                part = incoming["messages"][1]["content"][1]
                self.assertEqual(part["type"], "image_url")
                label, encoded = part["image_url"]["url"].split(",", 1)
                self.assertEqual(label, "data:image/jpeg;base64")
                decoded = base64.b64decode(encoded, validate=True)
                self.assertEqual(decoded, jpeg)
                self.assertEqual(result["request_image_sha256"], hashlib.sha256(decoded).hexdigest())
                self.assertEqual(result["image_observation_id"], meta["observation_id"])
                with Image.open(BytesIO(decoded)) as received:
                    self.assertEqual((received.format, received.size), ("JPEG", (640, 480)))
                    received.verify()
            def check_objects(node):
                if isinstance(node,list):
                    for child in node:
                        check_objects(child)
                elif isinstance(node,dict):
                    if node.get('type')=='object':
                        self.assertIs(node.get('additionalProperties'),False)
                        self.assertEqual(sorted(node['required']),sorted(node['properties']))
                    for child in node.values():
                        check_objects(child)
            check_objects(schema)
            server.action=None
            capture()
            obs, meta, binary = provider.structured_context(require_image=vision)
            self.assertEqual(backend.bind_primitive('稍微打开一点',obs,meta,binary,provider=provider)['state'],'needs_input')
            self.assertEqual(backend.transport_statistics(), {'opened':1, 'released':0, 'idle':1, 'borrowed':0, 'request_attempts':2})
            backend.close()
            self.assertEqual(backend.transport_statistics(), {'opened':1, 'released':1, 'idle':0, 'borrowed':0, 'request_attempts':2})
        self.assertEqual(len(server.requests),4)
