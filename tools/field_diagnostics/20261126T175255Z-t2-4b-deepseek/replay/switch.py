"""Switch the single, loopback-only JetMax vLLM service between its verified models."""
from pathlib import Path
import hashlib
import http.client
import json
import os
import signal
import subprocess
import sys
import time

root=Path('/root/autodl-tmp/jetmax-t2')
directory=root/'four'
target=sys.argv[1]
assert target in ('4B','8B')
source='8B' if target=='4B' else '4B'
def model(size):
    return 'Qwen/Qwen3-VL-'+size+'-Instruct'
def dir_for(size):
    return (directory if size=='4B' else root)/'model'
def result(path):
    c=http.client.HTTPConnection('127.0.0.1',8000,timeout=5)
    try:
        c.request('GET',path)
        with c.getresponse() as resp:
            if resp.status!=200: raise RuntimeError(str(resp.status))
            return resp.read()
    finally:
        c.close()
def current():
    return [r['id'] for r in json.loads(result('/v1/models'))['data']]
def metrics():
    names=('num_requests_running','num_requests_waiting','mm_cache_queries_total','mm_cache_hits_total','prefix_cache_queries_total','prefix_cache_hits_total','generation_tokens_total')
    return {s.split('{')[0].split(':')[1]:float(s.rsplit(' ',1)[-1])
            for s in result('/metrics').decode().splitlines() if s.startswith(tuple('vllm:'+n+'{' for n in names))}
def start(size,log_name):
    script=directory/'serve-4b.sh' if size=='4B' else root/'serve.sh'
    with (directory/log_name).open('a') as log:
        process=subprocess.Popen(['bash',str(script)],cwd=root,stdin=subprocess.DEVNULL,
                                 stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    for _ in range(240):
        if process.poll() is not None: raise RuntimeError('vLLM startup failed '+log_name)
        try:
            if current()==[model(size)]: return process.pid
        except (OSError,RuntimeError,http.client.HTTPException): pass
        time.sleep(1)
    raise RuntimeError('model endpoint not ready '+log_name)

if target=='4B':
    manifest=json.loads((directory/'model-manifest.json').read_text())
    assert 'MODEL_VERIFIED' in (directory/'download.log').read_text()
    checked=[]
    for item in manifest:
        p=directory/'model'/item['Path']
        with p.open('rb') as f: h=hashlib.file_digest(f,'sha256').hexdigest()
        assert p.stat().st_size==item['Size'] and h==item['Sha256'],p.name
        checked.append({'file':p.name,'bytes':p.stat().st_size,'sha256':h})
    (directory/'verified-files.json').write_text(json.dumps(checked,indent=2))
    old=(root/'serve.sh').read_text()
    assert old.count('"$PWD/model"')==1 and old.count(model('8B'))==1
    (directory/'serve-4b.sh').write_text(old.replace('"$PWD/model"','"$PWD/four/model"').replace(model('8B'),model('4B')))
assert current()==[model(source)],'unexpected active model'
for _ in range(90):
    stats=metrics()
    if stats['num_requests_running']==stats['num_requests_waiting']==0: break
    time.sleep(2)
else: raise RuntimeError('previous model still serving requests')
(directory/('before-stop-'+source+'.json')).write_text(json.dumps(stats,indent=2))
expected=[str(root/'env/bin/python'),str(root/'env/bin/vllm'),'serve',str(dir_for(source)),'--served-model-name',model(source)]
ids=[]
for proc in Path('/proc').iterdir():
    if proc.name.isdecimal():
        try: args=(proc/'cmdline').read_bytes().decode(errors='replace').split(chr(0))
        except OSError: continue
        if args[:len(expected)]==expected: ids.append(int(proc.name))
assert len(ids)==1,ids
pid=ids[0]
os.kill(pid,signal.SIGTERM)
for _ in range(120):
    f=Path('/proc',str(pid),'stat')
    if not f.exists() or f.read_text().rsplit(')',1)[1].split()[0]=='Z': break
    time.sleep(.5)
else: raise RuntimeError('previous service did not exit')
newpid=start(target,'serve-'+target+'.log')
print(json.dumps(dict(previous=model(source),stopped_pid=pid,active=current(),pid=newpid,stats=metrics())),flush=True)

