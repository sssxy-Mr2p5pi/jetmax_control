"""Install this round's plugins through EX's authenticated local manager API."""
import json
from pathlib import Path
import time
import urllib.request
import uuid

ROOT = Path('/home/jetmax/astrex/worldstate_acceptance/20261104')
BASE = 'http://127.0.0.1:8765'

def api(path, payload=None, *, binary=None, content_type=None):
    token = Path('/home/jetmax/astrex/data/secrets/admin.token').read_text().strip()
    headers = {'Authorization':'Bearer '+token}
    body = None
    if payload is not None:
        body = json.dumps(payload).encode(); headers['Content-Type'] = 'application/json'
    if binary is not None:
        body = binary; headers['Content-Type'] = content_type
    request = urllib.request.Request(BASE+path, data=body, headers=headers)
    with urllib.request.urlopen(request, timeout=45) as response: result = json.load(response)
    if result.get('ok') is False: raise RuntimeError(path+': '+str(result.get('error')))
    return result

def upload(filename):
    boundary = 'worldstate-'+uuid.uuid4().hex
    body = ('--'+boundary+'\r\nContent-Disposition: form-data; name="file"; filename="'+filename+'"\r\nContent-Type: application/zip\r\n\r\n').encode()
    body += (ROOT/filename).read_bytes() + ('\r\n--'+boundary+'--\r\n').encode()
    return api('/api/plugins/upload', binary=body, content_type='multipart/form-data; boundary='+boundary)

def main():
    if not (ROOT/'prepared.json').exists(): raise SystemExit('Host preparation not complete; no installation.')
    plugins=api('/api/plugins')['plugins']
    ids={p['id'] for p in plugins}
    if ids.intersection({'worldstate','worldstate_probe'}):
        raise SystemExit('One of the new plugin IDs already exists; inspect before overwriting.')
    records=[]
    for filename in ('world_state_plugin.zip','worldstate_probe.zip'):
        result=upload(filename);records.append(result)
        print('installed',result['plugin']['id'])
    result=api('/api/plugins/worldstate/enable', {})
    records.append(result);print('worldstate enabled, publication still off')
    result=api('/api/plugins/worldstate/config', {'acceptance_recording':True})
    records.append(result)
    result=api('/api/plugins/worldstate/pubsub', {'publish_enabled':True,
        'enabled_topics':['worldstate.snapshot','worldstate.health']})
    records.append(result); print('worldstate publication explicitly enabled')
    records.append(api('/api/plugins/worldstate_probe/pubsub', {'subscriptions':[
        {'plugin_id':'worldstate','topic':t} for t in ('worldstate.snapshot','worldstate.health')]}))
    records.append(api('/api/plugins/worldstate_probe/enable', {}))
    status=api('/api/status')
    if status.get('runtime_state') == 'idle': records.append(api('/api/runtime/start', {}))
    status=api('/api/status')
    if status.get('runtime_state') != 'running': raise RuntimeError('runtime not running')
    publishers=api('/api/pubsub/publishers')
    (ROOT/'deployment.json').write_text(json.dumps({'operations':records,'publishers':publishers,
        'runtime_state':status['runtime_state'],'time':time.time()},ensure_ascii=False,indent=2))
    print('runtime running; waiting for actual source messages')

if __name__ == '__main__': main()
