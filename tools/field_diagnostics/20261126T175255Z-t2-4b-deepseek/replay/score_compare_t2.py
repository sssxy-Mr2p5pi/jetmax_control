"""Summarize the two T2 rounds, keeping the historical run and network probes distinct."""
from collections import Counter
from pathlib import Path
from statistics import median
import csv
import hashlib
import json
import math
import sys

out=Path(sys.argv[1]).resolve()
baseline=Path(sys.argv[2]).resolve()
def rows(path):
    return [json.loads(l) for l in path.read_text().splitlines() if l]
def save(path,value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
def percentile(v):
    a=sorted(v)
    return {} if not a else dict(n=len(a),min_ms=a[0],p50_ms=median(a),p95_ms=a[math.ceil(len(a)*.95)-1],max_ms=a[-1])
def seconds(ms):
    return '—' if ms is None else f'{ms/1000:.3f}'
def latency(items):
    return percentile(r['elapsed_ms'] for r in items if r['received'])
def number(stats,key):
    return seconds(stats.get(key))
def encode(v):
    return json.dumps(v,ensure_ascii=False,sort_keys=True,separators=(',',':'))
def citation(row):
    return f"{row['group']} {row['mode']} {row['pair']}"
def table(headers,items):
    return ['| '+' | '.join(headers)+' |','|'+'|'.join('---' for _ in headers)+'|',*['| '+' | '.join(map(str,a))+' |' for a in items]]
def filehash(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
hist=rows(baseline/'trials.jsonl')
base=[r for r in hist if r['group']=='B2' and r['phase']=='formal']
original=[r for r in hist if r['group']=='B1' and r['phase']=='formal' and r['mode']=='image']
by_old={(r['pair'],r['mode']):r for r in base}
manifest=json.loads((baseline/'manifest.json').read_text())
labels=manifest['visual_labels']
refs=manifest['refs']
groups=('4B','DeepSeek')
modes=('text','image')
current=[]
for round_id in (1,2):
    raw=rows(out/f'round-{round_id}.jsonl')
    assert len(raw)==44 and sum(r['phase']=='warmup' for r in raw)==4
    for r in raw:
        assert not r['ros_send_attempts'] and r['round']==round_id
        if r['received'] and not r.get('error') and r['mode']=='image':
            assert r['request_image_sha256']==refs[r['pose']]
    formal=[r for r in raw if r['phase']=='formal']
    assert len({(r['group'],r['mode'],r['pair']) for r in formal})==40
    assert all(r['text']==by_old[r['pair'],r['mode']]['text'] and
               r['expected']==by_old[r['pair'],r['mode']]['expected'] for r in formal)
    current+=raw
formal=[r for r in current if r['phase']=='formal']
lookup={(r['round'],r['group'],r['mode'],r['pair']):r for r in formal}
net=rows(out/'siliconflow.jsonl')
assert len(net)==10 and len({r['timings'].get('body_sha256') for r in net})==1
assert sum(r['timings'].get('connection_reused') is True for r in net)==5
assert all(r['request_image_sha256']==refs['pose2'] and r['text']==original[-1]['text'] for r in net)
assert len({r['request_id'] for r in current+net})==98
assert all(not r['ros_send_attempts'] for r in net)
base_link='../'+baseline.name+'/'
report=['# JetMax 4B、8B 与 DeepSeek 直发对照','',
        '两轮共 80 条正式请求，另有 8 条预热、10 条硅基流动连接诊断。Nano 使用同一对归档 JPEG 和相同的夹爪指令，检验到 EX 完成动作参数校验。ROS Goal 为 0。8B 自托管结果取自此前同一台 5090。硅基流动只复测了此前长延迟的图文指令。','',
        '## 动作参数与延迟','']
stats={}
ts=[]
def add_stats(label, items):
    l=latency(items)
    numeric=[r for r in items if r.get('received')]
    val=dict(attempts=len(items),received=len(numeric),correct=sum(bool(r['action_correct']) for r in items),
             timeouts=sum(r.get('error')=='deadline_exceeded' for r in items),latency=l,action_latency=latency([r for r in items if r['action_correct']]))
    stats[label]=val
    ts.append([label,len(items),len(numeric),val['correct'],val['timeouts'],number(l,'p50_ms'),number(l,'p95_ms'),number(val['action_latency'],'p50_ms')])
for mode in modes: add_stats('历史 8B '+mode,[r for r in base if r['mode']==mode])
for n in (1,2):
    for g in groups:
        for m in modes: add_stats(f'第 {n} 轮 {g} {m}',[r for r in formal if (r['round'],r['group'],r['mode'])==(n,g,m)])
report+=table(['来源与输入','条数','收到回复','参数正确','超时','回复 P50 秒','回复 P95 秒','正确动作 P50 秒'],ts)
report+=['','延迟从 Nano 开始准备输入计到 EX 完成校验。P50/P95 使用收到模型回复的样本，时限为 20 秒，超时留在成功率分母。每格 10 条，最近秩 P95 等于最大值。','',
         '## 同题耗时差','']
pairs=sorted({r['pair'] for r in base})
dt={}; dtrows=[]
with (out/'paired.tsv').open('w') as f:
    sheet=csv.writer(f,delimiter='\t')
    sheet.writerow(['round','pair','mode','historical_8b_ms','4b_ms','deepseek_ms','4b_minus_8b_ms','deepseek_minus_4b_ms','4b_id','deepseek_id'])
    for n in (1,2):
        for m in modes:
            dq=[]; dd=[]
            for p in pairs:
                b=by_old[p,m]; q=lookup[n,'4B',m,p]; z=lookup[n,'DeepSeek',m,p]
                v=q['elapsed_ms']-b['elapsed_ms'] if q['received'] and b['received'] else None
                a=z['elapsed_ms']-q['elapsed_ms'] if z['received'] and q['received'] else None
                if v is not None: dq.append(v)
                if a is not None: dd.append(a)
                sheet.writerow([n,p,m,b['elapsed_ms'],q['elapsed_ms'],z['elapsed_ms'],v,a,q['request_id'],z['request_id']])
            for name,values in [('4B 减历史 8B',dq),('DeepSeek 减 4B',dd)]:
                k=f'{n}/{name}/{m}'; dt[k]=percentile(values)
                dtrows.append([n,name,m,len(values),number(dt[k],'p50_ms'),sum(v<0 for v in values)])
report+=table(['轮','路线差值','输入','有效配对','差值中位数（秒）','前一路较快的对数'],dtrows)
report+=['','负数表示前一路耗时较短。4B、DeepSeek 在同一轮交错发送；8B 比较跨批次。题目按两机位各五条重复，只含打开 45°、闭合 75°。','',
         '## 固定图的视觉结果','',
         '机位 1 的预标注是张开、间隙清楚、无物体。机位 2 的预标注是开合未知、间隙裁切或遮挡、物体未知。两图拍摄时夹爪均空载。下表每项为“答对／答错／其中答未知／缺答”；预标注为未知时，答未知计为正确。','']
visual={};vrows=[]
for group,n,data in [('8B',0,base)]+[(g,i,formal) for i in (1,2) for g in groups]:
    for pose,truth in labels.items():
        items=[r for r in data if r['mode']=='image' and r['pose']==pose and (not n or (r['group']==group and r['round']==n))]
        key=f'{n}/{group}/{pose}'; visual[key]={}; vr=[('历史' if not n else str(n)),group,pose]
        for field,expected in truth.items():
            seen=[r['vision'][field] for r in items if field in r.get('vision',{})]
            correct=sum(encode(v)==encode(expected) for v in seen)
            stat=dict(correct=correct,wrong=len(seen)-correct,unknown=sum(v=='unknown' for v in seen),missing=len(items)-len(seen))
            visual[key][field]=stat; vr.append('/'.join(map(str,stat.values())))
        full=sum(all(r.get('vision_matches',{}).get(k) is True for k in truth) for r in items)
        visual[key]['all_correct']=full
        vrows.append(vr+[f'{full}/{len(items)}'])
report+=table(['轮','模型','机位','开合','间隙','物体','三项全对'],vrows)
report+=['','## AstrBot 直发与请求身份','']
trows=[]; direct={}
for n in (1,2):
    for m in modes:
        items=[r for r in formal if (r['round'],r['group'],r['mode'])==(n,'DeepSeek',m)]
        gen=percentile(r['upper_model_ms'] for r in items if 'upper_model_ms' in r)
        checked=sum(r.get('verified_transport') is True for r in items)
        tools=sum(r['tool_correct'] for r in items)
        accurate=sum(r['action_correct'] for r in items)
        direct[f'{n}/{m}']=dict(tool_correct=tools,action_correct=accurate,wire_verified=checked,model_ms=gen)
        trows.append([n,m,tools,accurate,checked,number(gen,'p50_ms'),number(latency(items),'p50_ms')])
report+=table(['轮','输入','工具选对 /10','参数正确 /10','出站核对 /10','AstrBot 模型调用 P50 秒','到 EX 校验 P50 秒'],trows)
report+=['','DeepSeek 从 AstrBot 发布的四个原生工具中选择；Qwen 依 EX 提示词填写 JSON。两组使用相同指令和评分。实验按 DeepSeek HTTP 客户端提交给 api.deepseek.com 的请求体核对图像哈希和模型名；文本要求该请求内图像数为零。Qwen 图像哈希取自 EX 构造的请求。','',
         '## 硅基流动同题十次连接诊断','']
nrows=[]; modes_net={}
for actual in (False,True):
    a=[r for r in net if r['timings']['connection_reused']==actual]
    modes_net[str(actual)]=dict(latency=latency(a),over_10s_success=sum(r['received'] and r['elapsed_ms']>10000 for r in a),
                                timeouts=sum(r.get('error')=='deadline_exceeded' for r in a))
for r in net:
    t=r['timings']
    nrows.append([r['connection_pair'],'复用' if t['connection_reused'] else '新建',seconds(t.get('connect_tls_ms')),seconds(t.get('upload_ms')),seconds(t.get('wait_headers_ms')),seconds(t.get('body_read_and_release_ms')),seconds(t.get('response_json_and_binding_ms')),seconds(r['elapsed_ms']),r.get('error','正确' if r['action_correct'] else '参数有误')])
report+=table(['对','实际连接','建连秒','发送秒','等响应头秒','读回复秒','JSON 与参数校验秒','总秒','结果'],nrows)
slow=max(original,key=lambda r:r['elapsed_ms'])
assert slow['pair']=='pose2-5' and slow['timings']['connection_reused']
kept=[r for r in original if r['request_id']!=slow['request_id']]
report+=['',f"旧样本 {seconds(slow['elapsed_ms'])} 秒，复用连接，从发送到完整回复 {seconds(slow['timings']['request_response_ms'])} 秒。只在附加统计中剔除该 ID，旧硅基流动图文组剩 9 条，P50 {number(latency(kept),'p50_ms')} 秒，最大 {number(latency(kept),'max_ms')} 秒。主统计和两轮新数据均完整保留。",'',
         '新建连接计时含 DNS、TCP 和 TLS。复用前的模型列表 GET 单独记录。发送计时到请求体交给本机套接字为止。等待响应头包含网络、服务排队和非流式生成。','',
         '## 逐条证据','']
errors=[dict(round=r['round'],source=r['group'],mode=r['mode'],pair=r['pair'],id=r['request_id'],text=r['text'],error=r.get('error'),
             expected=r['expected'],expected_vision=labels[r['pose']] if r['mode']=='image' else None,
             vision_matches=r.get('vision_matches'),raw_reply=r.get('raw_reply')) for r in formal if not r['action_correct'] or
             (r['mode']=='image' and not all(r.get('vision_matches',{}).get(k) for k in labels[r['pose']]))]
with (out/'errors.jsonl').open('w') as f:
    for e in errors: f.write(json.dumps(e,ensure_ascii=False)+'\n')
report+=['[第一轮原始回复](round-1.jsonl) · [第二轮原始回复](round-2.jsonl) · [动作或视觉偏差原文](errors.jsonl) · [逐题对照](paired.tsv) · [硅基流动原始计时](siliconflow.jsonl) · [历史 8B](%sREPORT.md)'%base_link]
save(out/'summary.json',dict(routes=stats,paired=dt,visual=visual,deepseek=direct,siliconflow=modes_net,old_exclusion={'id':slow['request_id'],'n':len(kept),'latency':latency(kept)},warmups=8,formal=80,network_probes=10,ros_goals=0))
(out/'REPORT.md').write_text('\n'.join(report)+'\n')

