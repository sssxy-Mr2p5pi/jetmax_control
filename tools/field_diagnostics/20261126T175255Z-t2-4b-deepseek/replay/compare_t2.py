"""Run one JetMax fixed-image Qwen 4B / AstrBot round or the historical slow-case probe."""
import argparse
import asyncio
import base64
from contextlib import contextmanager
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
from plugins.control.jetmax_joint.jetmax_joint import JetMaxJointPlugin
import sys
import time
import uuid

from experiments import t2_replay as replay
from astrbot_ex.core.decision.backends.connection import ConnectionPool
from plugins.astrbot.astrbot_plugin_jetmax_tools import trial_channel, upper_tools

FOUR = 'Qwen/Qwen3-VL-4B-Instruct'
DEEP = 'deepseek-flash'
now = time.monotonic_ns

def shadow_provider():
    # Construct the plugin's real parameter binder with inert transport handles.
    def unused_handle(name):
        return None
    ros = SimpleNamespace(action_client=unused_handle, service_client=unused_handle, subscribe=unused_handle)
    config = {'joint_control': {'enabled': False, 'backend': 'fake', 'limits': {'gripper': [45, 75]}}}
    owner = JetMaxJointPlugin(SimpleNamespace(config=config, ros=ros))
    return replay.JointPrimitiveProvider(None, {}, owner=owner)

def schedule(round_number):
    cases = [case for pose in ('1', '2') for case in
             replay.case_list('B1', 'T2', pose=pose, physical_state='empty_open')]
    routes = ('4B', 'DeepSeek')
    modes = ('text','image')
    for group in routes[::1 if round_number == 1 else -1]:
        for mode in modes[::1 if round_number == 1 else -1]:
            yield 'warmup', group, mode, cases[0]
    for index, case in enumerate(cases):
        forward = (case['repeat'] // 2 + case['pose']) % 2 == 1
        group_order = routes if forward == (round_number == 1) else routes[::-1]
        mode_order = modes if (index % 2 == 0) == (round_number == 1) else modes[::-1]
        for mode in mode_order:
            for group in group_order:
                yield 'formal', group, mode, case

async def ask_astrbot(text, tools, image):
    reader, writer = await asyncio.open_unix_connection(str(trial_channel.socket_path()))
    try:
        await trial_channel.send(writer, dict(text=text,tools=tools,image=image,capture_transport=True))
        return await trial_channel.receive(reader)
    finally:
        writer.close()
        await writer.wait_closed()

def deepseek_trial(provider, refs, phase, mode, case):
    pose = 'pose'+str(case['pose'])
    start = now()
    with_image = mode == 'image'
    expected_hash = replay.HASHES[pose] if with_image else None
    row = dict(phase=phase, group='DeepSeek', mode=mode, pair=f"{pose}-{case['repeat']}",
               pose=pose, text=case['text'], expected=case['expected_action'], model=DEEP,
               request_id=uuid.uuid4().hex, received=False, action_correct=False, tool_correct=False,
               request_image_sha256=None, ros_send_attempts=[], timings={})
    try:
        caps=dict(input_ready=True,ex_session='t2-local-binding',primitive_tools=provider.tool_definitions())
        tools = upper_tools.advertised_tools(caps, with_image=with_image)
        image = None
        if with_image:
            image = 'data:image/jpeg;base64,' + base64.b64encode(refs[pose]).decode('ascii')
            row.update(jpeg_bytes=len(refs[pose]), prepared_image_sha256=expected_hash)
        ready = now()
        row['prepared_ms'] = (ready-start)/1e6
        reply = asyncio.run(asyncio.wait_for(ask_astrbot(case['text'],list(tools.values()),image),
                                             max(0,20-(ready-start)/1e9)))
        row['timings']['rpc_ms'] = (now()-ready)/1e6
        posts = (reply.get('transport') or {}).get('posts',[])
        row['outbound_posts'] = posts
        valid = bool(posts) and all(p['model']==DEEP and p['jpeg_hashes']==
                                    ([expected_hash] if with_image else []) for p in posts)
        row['verified_transport'] = valid
        if valid:
            row['request_image_sha256'] = expected_hash
        if 'error' in reply:
            raise ValueError('deadline_exceeded' if reply['error']=='TimeoutError' else 'AstrBot_'+reply['error'])
        names, args = reply['names'],reply['arguments']
        row.update(received=True, raw_reply={'names':names,'arguments':args}, model_observed=reply['model'],
                   tool_correct=(names==['jetmax_gripper']),upper_model_ms=reply['model_elapsed_ms'])
        if reply['model']!=DEEP:
            raise ValueError('unexpected_model')
        if not valid:
            raise ValueError('image_or_transport_unverified')
        action = upper_tools.select_action(tools,names,args,with_image)
        if not action:
            raise ValueError('no_tool')
        if not upper_tools.explicit_parameters(case['text'],action):
            raise ValueError('ungrounded_parameters')
        bound = provider.bind_structured(action,require_vision=with_image)
        row['bound'] = {k:bound[k] for k in ('joint','action_id','params')}
        row['action_correct'] = replay.same_json(row['bound'],row['expected'])
        if with_image:
            row['vision']=bound['vision_check']
            row['vision_matches']={k:replay.same_json(row['vision'][k],v) for k,v in replay.LABELS[pose].items()}
    except (asyncio.TimeoutError,TimeoutError):
        row['error']='deadline_exceeded'
    except (ValueError,KeyError,TypeError,OSError) as e:
        row['error']=str(e)[:180]
    row['elapsed_ms']=(now()-start)/1e6
    if row['elapsed_ms']>20000 and 'error' not in row:
        row.update(action_correct=False,error='deadline_exceeded')
    return row

class MeasuredConnection:
    def __init__(self, connection, timings):
        self.connection = connection
        self.timings = timings
    def __getattr__(self, name):
        return getattr(self.connection,name)
    def request(self, method, path, body, headers):
        self.timings['body_sha256'] = sha256(body).hexdigest()
        start = now()
        try:
            return self.connection.request(method,path,body,headers)
        finally:
            self.timings['upload_ms'] = (now()-start)/1e6
    def getresponse(self):
        start = now()
        try:
            response = self.connection.getresponse()
        finally:
            self.timings['wait_headers_ms']=(now()-start)/1e6
        self.timings['headers_done_ns']=now()
        return response

class MeasuredPool(ConnectionPool):
    @contextmanager
    def connection(self, base_url, timeout, *, timings=None, allow_tailnet_http=False):
        with super().connection(base_url,timeout,timings=timings,allow_tailnet_http=allow_tailnet_http) as conn:
            yield MeasuredConnection(conn,timings) if timings is not None else conn

def write_row(fp, row):
    fp.write(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n')
    fp.flush()
    print(row.get('phase'),row['group'],row['mode'],row['pair'],round(row['elapsed_ms']),
          row.get('error','ok'), 'action='+str(row['action_correct']),flush=True)

def diagnostics(out, provider, refs):
    case=replay.case_list('B1','T2',pose='2',physical_state='empty_open')[-1]
    for pair in range(1,6):
        for condition in (('fresh','reuse') if pair%2 else ('reuse','fresh')):
            backend=replay.model_backend('B1')
            backend._pool.close()
            backend._pool=MeasuredPool()
            try:
                prime_ms=None
                if condition=='reuse':
                    start=now()
                    with backend._pool.connection(backend.config.base_url,20) as conn:
                        key=replay.siliconflow_secret(replay.SILICONFLOW_URL)
                        conn.request('GET','/v1/models',headers={'Authorization':'Bearer '+key})
                        with conn.getresponse() as response:
                            response.read()
                            if response.status!=200: raise RuntimeError('connection priming HTTP '+str(response.status))
                    prime_ms=(now()-start)/1e6
                before=now()
                row=replay.trial(backend,provider,refs,'network','B1','image',case)
                finished=now()
                t=row['timings']
                if 'response_complete_ns' in t:
                    t['body_read_and_release_ms']=(t['response_complete_ns']-t['headers_done_ns'])/1e6
                    t['response_json_and_binding_ms']=(finished-t['response_complete_ns'])/1e6
                row.update(connection_pair=pair, intended=condition, models_get_ms=prime_ms)
                write_row(out,row)
            finally:
                backend.close()

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--round',choices=(1,2),type=int)
    parser.add_argument('--network',action='store_true')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    provider=shadow_provider()
    refs=replay.load_refs(replay.ARCHIVE)
    if not args.output:
        for r in (1,2):
            jobs=list(schedule(r))
            print('round',r,len(jobs),'warmup',sum(p=='warmup' for p,*_ in jobs))
        return
    if bool(args.round)==args.network:
        parser.error('select one round or network diagnostics')
    if args.network:
        with args.output.open('x') as out: diagnostics(out,provider,refs)
        return
    cfg=replay.OpenAIJsonConfig(base_url=replay.B2_URL,model=FOUR,auth_mode='none',response_format='json_object',
                                mode='shadow',allow_live_http=True)
    backend=replay.OpenAIJsonBackend(cfg)
    try:
        warmups = []
        with args.output.open('x') as out:
            for phase,group,mode,case in schedule(args.round):
                row=(deepseek_trial(provider,refs,phase,mode,case) if group=='DeepSeek' else
                     replay.trial(backend,provider,refs,phase,group,mode,case))
                if group=='4B' and row.get('bound') is not None:
                    begin = now()
                    try:
                        provider.bind_structured(row['raw_reply']['action'],require_vision=mode=='image')
                    except ValueError as exc:
                        row.update(action_correct=False,error=str(exc))
                    row['elapsed_ms'] += (now()-begin)/1e6
                if mode=='image' and row.get('request_image_sha256')==replay.HASHES[row['pose']] and 'vision' not in row:
                    raw = row.get('raw_reply') or {}
                    possibilities = raw.get('arguments') if group=='DeepSeek' else [raw.get('action')]
                    if isinstance(possibilities,list) and len(possibilities)==1 and isinstance(possibilities[0],dict):
                        vision = possibilities[0].get('vision_check')
                        if isinstance(vision,dict):
                            truth = replay.LABELS[row['pose']]
                            row['vision'] = {k:vision[k] for k in truth if k in vision}
                            row['vision_matches'] = {k:replay.same_json(vision.get(k),v) for k,v in truth.items()}
                row['round']=args.round
                write_row(out,row)
                if phase=='warmup':
                    warmups.append(row)
                    if len(warmups)==4:
                        for route in ('4B','DeepSeek'):
                            samples=[r for r in warmups if r['group']==route]
                            if not any(r['received'] for r in samples):
                                raise RuntimeError('no warmup reply on '+route)
                        if any(r['group']=='DeepSeek' and r['received'] and not r.get('outbound_posts') for r in warmups):
                            raise RuntimeError('DeepSeek outbound instrumentation missing')
    finally:
        backend.close()

if __name__=='__main__':
    main()
