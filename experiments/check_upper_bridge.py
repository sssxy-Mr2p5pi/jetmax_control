"""Exercise the installed A.E.B protocol over ZeroMQ loopback, without a hardware owner."""
import argparse
import asyncio
import importlib
import json
from pathlib import Path
import socket
import sys
import tempfile
import time
import types

from astrbot_ex.core.connection_manager import ConnectionManager
from astrbot_ex.core.event_bus import EventBus
from astrbot_ex.core.topic_bus import TopicBus
from astrbot_ex.core.step_input import StepInputIngress, StepInputLog

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'plugins/control/jetmax_joint'))
sys.path.insert(0,str(ROOT/'plugins/astrbot/astrbot_plugin_jetmax_tools'))
from upper_tools import submit_instruction
from structured import tool_definitions
from jetmax_primitives import catalog


class Recorder:
    backend_name='openai_json'
    def __init__(self):
        self.batches=[]
    def supports(self):
        return True,''
    def accept(self, batch, **kwargs):
        self.batches.append(batch)
        return {'phase':'injected'}


async def run(upper_path, directory):
    package=types.ModuleType('field_aeb')
    package.__path__=[str(upper_path)]
    sys.modules[package.__name__]=package
    field=importlib.import_module('field_aeb.control_channel')
    wire=importlib.import_module('field_aeb.upper_contracts')
    with socket.socket() as s:
        s.bind(('127.0.0.1',0));port=s.getsockname()[1]
    control=field.ControlChannel(peer_id='jetmax-offline-check',robot_id='jetmax',port=port)
    await control.start()
    manager=ConnectionManager(directory/'connections.json',event_bus=EventBus(),topic_bus=TopicBus())
    recorder=Recorder()
    ingress=StepInputIngress(log=StepInputLog(directory/'receipts.jsonl'),adapter=recorder,
              trusted_context=manager.control_trusted_context,
              catalog_summary=lambda:{'catalog_version':'fixture','primitive_tools':tool_definitions(catalog())})
    try:
        ingress.start()
        manager.set_control_session_provider(lambda:'fixture-session')
        manager.set_step_input_handler(ingress.handle)
        manager.create({'id':'control','name':'Test','type':'zmq_client','enabled':False,
                        'config':{'endpoint':control.endpoint,'identity':control.peer_id,'channel':'control',
                                  'protocol_profile':'astrbotex','upper_robot_id':'jetmax','upper_route_refs':'offline'}})
        manager.start('control')
        deadline=time.monotonic()+8
        while control.peer not in control.online_peers():
            if time.monotonic()>deadline:raise TimeoutError('EX did not connect')
            await asyncio.sleep(.02)
        text = '看图 将夹爪闭合到75度'
        args = (control, 'offline', ['local-session', 'one-message'], text)
        one = await submit_instruction(*args)
        two = await submit_instruction(*args)
        assert one['sent'] and one['status'] in ('received','injected')
        assert two['duplicate'] and not two['sent'] and one['batch_id'] == two['batch_id']
        assert len(recorder.batches) == 1
        batch = recorder.batches[0]
        assert len(batch.segments) == 1 and batch.segments[0].text == text
        assert batch.segments[0].structured_action is None
        parsed = wire.InjectionBatch.parse(batch.to_wire())
        assert parsed.payload_hash() == one['payload_hash']
        return {'transport':'local ZeroMQ ROUTER/DEALER', 'received_batches':1, 'duplicate_submissions':0,
                'payload_hash':one['payload_hash'], 'instruction':text, 'prefilled_action':False,
                'upper_model_calls':0, 'hardware':False, 'status':'passed'}
    finally:
        manager.close()
        ingress.close()
        await control.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--aeb-source',type=Path,default=ROOT/'experiments/private/upper-adapted')
    args=parser.parse_args()
    runs=ROOT/'experiments/runs'
    runs.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=runs) as temp:
        result=asyncio.run(run(args.aeb_source.resolve(),Path(temp)))
    print(json.dumps(result,ensure_ascii=False))
