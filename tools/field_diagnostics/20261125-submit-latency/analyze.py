import collections
import json
import math
from pathlib import Path
import statistics
import sys

root = Path(sys.argv[1])
def stats(values):
    xs = sorted(values)
    return {'n': len(xs), 'p50': round(statistics.median(xs), 2),
            'p95': round(xs[math.ceil(len(xs)*.95)-1], 2), 'max': round(xs[-1], 2)}
out = {}
combined = {}
all_ids = set()
for tag in ('baseline', 'profile', 'optimized1', 'optimized2', 'baseline2'):
    p = root/tag/'trials.jsonl'
    if not p.exists():
        continue
    spans_path = p.parent/'spans.json'
    spans = json.loads(spans_path.read_text()) if spans_path.is_file() else []
    metrics = collections.defaultdict(list)
    ids = set()
    span_metrics = collections.defaultdict(list)
    trace = []
    for line in p.read_text().splitlines():
        r = json.loads(line)
        assert r['passed'] and r['driver_backend'] == 'fake' and r['provider'] == 'fixture'
        s, = r['pipeline']['steps']
        a, = r['ros_send_attempts']
        q = r['state_confirmation']
        assert q['session_id'] == r['driver_session'] and q['goal_id'] == a['goal_id']
        assert a['goal_id'] not in all_ids
        ids.add(a['goal_id'])
        all_ids.add(a['goal_id'])
        start, admit, ros = s['binding_completed_ns'], s['action_submit_ns'], a['ros_submit_ns']
        assert start <= admit <= ros
        for k, u, v in [('bound_to_start',start,admit), ('start_to_ros',admit,ros),
                        ('bound_to_ros',start,ros),('ex_to_ros',r['pipeline']['instruction_received_ns'],ros),
                        ('ex_to_state',r['pipeline']['instruction_received_ns'],q['state_confirmed_ns']),
                        ('ros_to_state',ros,q['state_confirmed_ns'])]:
            metrics[k].append((v-u)/1e6)
        if spans:
            sums = collections.Counter()
            for name,u,v in spans:
                ms = (min(ros,v)-max(start,u))/1e6
                if ms>0:
                    sums[name] += ms
                    if len(ids)==10: trace.append([name,round((u-start)/1e6,2),round((v-start)/1e6,2)])
            for k, v in sums.items(): span_metrics[k].append(v)
    out[tag] = dict(unique_goals=len(ids), milliseconds={k:stats(v) for k,v in metrics.items()})
    out[tag]['under_20_ms_bound_to_ros'] = sum(t < 20 for t in metrics['bound_to_ros'])
    out[tag]['under_100_ms_ex_to_state'] = sum(t < 100 for t in metrics['ex_to_state'])
    if tag != 'profile':
        group = 'optimized' if tag.startswith('optimized') else 'baseline'
        for key, values in metrics.items():
            combined.setdefault(group, {}).setdefault(key, []).extend(values)
    if spans:
        out[tag]['overlapping_inclusive_spans_ms'] = {k:stats(v) for k,v in span_metrics.items()}
        out[tag]['sample_10_timeline_ms_from_binding'] = sorted(trace,key=lambda item:item[1])
out['combined_uninstrumented'] = {g: {k: stats(v) for k,v in metrics.items()} for g,metrics in combined.items()}
print(json.dumps(out,indent=2))
