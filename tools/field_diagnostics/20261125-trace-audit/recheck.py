"""Recheck the archived live-model/fake-driver runs and exercise inconsistent trace copies."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from experiments.real_matrix import check_fake_gate, check_live_gate
e=Path('experiments/runs/20261125T144427Z-nano-direct-ab')
out={}
for group in ('A','B1'):
    fixture=e/'nano-postfix-fixture'
    check_fake_gate(fixture,group)
    path=e/group
    summary=json.loads((path/'summary.json').read_bytes())
    meta=summary['groups_verified'][group]
    def check(p):
        check_live_gate(p,group,meta['model'],meta['configuration_sha256'])
    check(path)
    rows=[json.loads(s) for s in (path/'trials.jsonl').read_text().splitlines()]
    results={}
    for variant in ('substituted_case', 'duplicate_goal', 'wrong_readback', 'wrong_joint', 'old_feedback'):
        changed=deepcopy(rows)
        if variant=='substituted_case':
            changed[0]['case']['text']='替换的测试指令'
        if variant=='duplicate_goal':
            gid=rows[0]['ros_send_attempts'][0]['goal_id']
            changed[1]['ros_send_attempts'][0]['goal_id']=gid
            changed[1]['state_confirmation']['goal_id']=gid
        if variant=='wrong_readback':
            changed[6]['state_confirmation']['last_written_deg']=12
        if variant=='wrong_joint':
            changed[0]['state_confirmation']['joint']='arm_shoulder'
        if variant=='old_feedback':
            changed[0]['state_confirmation']['state_confirmed_ns']=rows[0]['ros_send_attempts'][0]['ros_submit_ns']-1
        with TemporaryDirectory() as t:
            p=Path(t)
            (p/'summary.json').write_bytes((path/'summary.json').read_bytes())
            (p/'trials.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in changed))
            try: check(p)
            except ValueError as exc: results[variant]={'accepted':False,'reason':str(exc)}
            else: results[variant]={'accepted':True}
    out[group]={'original_model_trace_pass':True,'independent_fixture_trace_pass':True,
                'source_sha256':hashlib.sha256((path/'trials.jsonl').read_bytes()).hexdigest(),
                'cases':len(rows),'correctly_refused_without_send':sum(r['case']['expected_action'] is None and not r['ros_send_attempts'] for r in rows),
                'confirmed_unique_goals':len({s['goal_id'] for r in rows for s in r['ros_send_attempts']}),
                'altered_copies':results}
print(json.dumps(out,ensure_ascii=False,indent=2))
